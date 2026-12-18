"""Mission recorder: turns a patrol into measurable KPIs.

Writes one CSV row per waypoint attempt (result, duration, distance) and a
JSON summary on shutdown (success rate, total distance, average speed...).
Reports go to ~/.ros/sentinel_reports/ by default.
"""
from __future__ import annotations

import csv
from datetime import datetime
import json
import math
import os

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sentinel_interfaces.msg import MissionStatus


class MissionRecorder(Node):

    def __init__(self) -> None:
        super().__init__('mission_recorder')
        self.declare_parameter('output_dir', '~/.ros/sentinel_reports')
        self.declare_parameter('odom_topic', 'odometry/filtered')

        out_dir = os.path.expanduser(self.get_parameter('output_dir').value)
        os.makedirs(out_dir, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self._csv_path = os.path.join(out_dir, f'mission_{stamp}.csv')
        self._json_path = os.path.join(out_dir, f'mission_{stamp}_summary.json')
        self._csv_file = open(self._csv_path, 'w', newline='', encoding='utf-8')
        self._csv = csv.writer(self._csv_file)
        self._csv.writerow(['sim_time_s', 'waypoint', 'result', 'leg_duration_s',
                            'leg_distance_m', 'total_distance_m'])

        self._total_distance = 0.0
        self._leg_distance = 0.0
        self._last_xy: tuple[float, float] | None = None
        self._leg_start: float | None = None
        self._mission_start: float | None = None
        self._succeeded = 0
        self._failed = 0
        self._loops = 0
        self._navigating_to = ''
        self._safety_events = 0
        self._safety_active = False

        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self._on_odom, 20)
        self.create_subscription(MissionStatus, 'patrol/status', self._on_status, 10)
        self.get_logger().info(f'Recording mission to {self._csv_path}')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self._last_xy is not None:
            step = math.dist(xy, self._last_xy)
            if step < 1.0:              # ignore teleports / resets
                self._total_distance += step
                self._leg_distance += step
        self._last_xy = xy

    def _on_status(self, msg: MissionStatus) -> None:
        now = self._now()
        if msg.state == MissionStatus.STATE_NAVIGATING:
            if self._mission_start is None:
                self._mission_start = now
            if self._leg_start is None:
                self._leg_start = now
                self._leg_distance = 0.0
            self._navigating_to = msg.current_waypoint

        if msg.safety_stop_active and not self._safety_active:
            self._safety_events += 1
        self._safety_active = msg.safety_stop_active

        if msg.goals_succeeded > self._succeeded:
            self._log_leg(now, 'succeeded')
        if msg.goals_failed > self._failed:
            self._log_leg(now, 'failed')
        self._succeeded = msg.goals_succeeded
        self._failed = msg.goals_failed
        self._loops = msg.loops_completed

    def _log_leg(self, now: float, result: str) -> None:
        duration = now - self._leg_start if self._leg_start is not None else 0.0
        self._csv.writerow([f'{now:.2f}', self._navigating_to, result, f'{duration:.2f}',
                            f'{self._leg_distance:.2f}', f'{self._total_distance:.2f}'])
        self._csv_file.flush()
        self.get_logger().info(
            f'{self._navigating_to}: {result} in {duration:.1f} s, {self._leg_distance:.2f} m')
        self._leg_start = None
        self._leg_distance = 0.0

    def write_summary(self) -> dict:
        duration = (self._now() - self._mission_start) if self._mission_start else 0.0
        attempts = self._succeeded + self._failed
        summary = {
            'goals_succeeded': self._succeeded,
            'goals_failed': self._failed,
            'success_rate': round(self._succeeded / attempts, 3) if attempts else None,
            'loops_completed': self._loops,
            'total_distance_m': round(self._total_distance, 2),
            'mission_duration_s': round(duration, 1),
            'average_speed_mps': round(self._total_distance / duration, 3) if duration else None,
            'safety_stop_events': self._safety_events,
            'csv_log': self._csv_path,
        }
        with open(self._json_path, 'w', encoding='utf-8') as f:
            json.dump(summary, f, indent=2)
        self._csv_file.close()
        return summary


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        summary = node.write_summary()
        print(f'[mission_recorder] summary: {json.dumps(summary)}')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
