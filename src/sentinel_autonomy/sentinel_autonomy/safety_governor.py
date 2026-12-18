"""Safety governor: last line of defence between the planner and the wheels.

  subscribes  cmd_vel (geometry_msgs/Twist)   - requested velocity (Nav2/teleop)
              scan    (sensor_msgs/LaserScan) - lidar
  publishes   cmd_vel_safe (Twist)            - what the wheels actually receive
              safety/stop  (std_msgs/Bool)    - true while translation is blocked
              safety/front_distance (std_msgs/Float32)

Fail-safe behaviour: if the lidar or the command stream goes stale, the robot
is commanded to stop. The node publishes at a fixed rate so the base never
keeps executing an outdated command.
"""
from __future__ import annotations

import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32

from sentinel_autonomy.safety_logic import govern, SafetyConfig, sector_min_range


class SafetyGovernor(Node):

    def __init__(self) -> None:
        super().__init__('safety_governor')
        self.declare_parameter('stop_distance', 0.35)
        self.declare_parameter('slow_distance', 0.80)
        self.declare_parameter('min_slow_factor', 0.25)
        self.declare_parameter('sector_half_angle_deg', 30.0)
        self.declare_parameter('scan_timeout', 0.5)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('rate', 20.0)

        self._cfg = SafetyConfig(
            stop_distance=self.get_parameter('stop_distance').value,
            slow_distance=self.get_parameter('slow_distance').value,
            min_slow_factor=self.get_parameter('min_slow_factor').value,
            sector_half_angle=math.radians(self.get_parameter('sector_half_angle_deg').value),
        )
        self._scan_timeout = float(self.get_parameter('scan_timeout').value)
        self._cmd_timeout = float(self.get_parameter('cmd_timeout').value)

        self._front = math.inf
        self._rear = math.inf
        self._scan_stamp: float | None = None
        self._cmd = Twist()
        self._cmd_stamp: float | None = None
        self._stop_active = False

        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self._cmd_pub = self.create_publisher(Twist, 'cmd_vel_safe', 10)
        self._stop_pub = self.create_publisher(Bool, 'safety/stop', 10)
        self._dist_pub = self.create_publisher(Float32, 'safety/front_distance', 10)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._on_timer)

        self.get_logger().info(
            f'Safety governor ready: stop < {self._cfg.stop_distance:.2f} m, '
            f'slow < {self._cfg.slow_distance:.2f} m')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_scan(self, msg: LaserScan) -> None:
        args = (msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max)
        half = self._cfg.sector_half_angle
        self._front = sector_min_range(*args, center=0.0, half_width=half)
        self._rear = sector_min_range(*args, center=math.pi, half_width=half)
        self._scan_stamp = self._now()

    def _on_cmd(self, msg: Twist) -> None:
        self._cmd = msg
        self._cmd_stamp = self._now()

    def _on_timer(self) -> None:
        now = self._now()
        out = Twist()

        scan_ok = self._scan_stamp is not None and now - self._scan_stamp <= self._scan_timeout
        cmd_ok = self._cmd_stamp is not None and now - self._cmd_stamp <= self._cmd_timeout

        if not scan_ok:
            stop = True
            self.get_logger().warn('No fresh lidar data - holding robot still',
                                   throttle_duration_sec=5.0)
        elif not cmd_ok:
            stop = self._front <= self._cfg.stop_distance
        else:
            result = govern(self._cmd.linear.x, self._cmd.angular.z,
                            self._front, self._rear, self._cfg)
            out.linear.x = result.linear
            out.angular.z = result.angular
            stop = result.stop_active

        self._cmd_pub.publish(out)

        if stop != self._stop_active:
            if stop:
                self.get_logger().warn(f'STOP zone: obstacle at {self._front:.2f} m')
            else:
                self.get_logger().info('Path clear - translation re-enabled')
            self._stop_active = stop
        self._stop_pub.publish(Bool(data=stop))
        if math.isfinite(self._front):
            self._dist_pub.publish(Float32(data=float(self._front)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafetyGovernor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # leave the robot stopped
        node._cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
