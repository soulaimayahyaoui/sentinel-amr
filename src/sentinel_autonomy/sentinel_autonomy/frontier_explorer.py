"""Autonomous frontier exploration on top of SLAM Toolbox + Nav2.

Loop: read /map -> detect frontiers -> send the best one to Nav2 -> repeat.
Goals that fail or time out are blacklisted. When no reachable frontier is
left, the map is saved through SLAM Toolbox and the robot returns home.
"""
from __future__ import annotations

import math
import os

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from sentinel_autonomy.frontier_logic import (build_frontiers, coarsen_grid, grid_from_msg_data,
                                              GridInfo, select_frontier)


class FrontierExplorer(Node):

    def __init__(self) -> None:
        super().__init__('frontier_explorer')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('coarsen_factor', 4)
        self.declare_parameter('min_frontier_size', 3)
        self.declare_parameter('free_threshold', 25)
        self.declare_parameter('size_weight', 1.0)
        self.declare_parameter('distance_weight', 1.0)
        self.declare_parameter('min_goal_distance', 0.5)
        self.declare_parameter('blacklist_radius', 0.6)
        self.declare_parameter('goal_timeout', 60.0)
        self.declare_parameter('planning_period', 2.0)
        self.declare_parameter('empty_checks_to_finish', 5)
        self.declare_parameter('save_map', True)
        self.declare_parameter('map_save_path', '~/sentinel_maps/warehouse_explored')
        self.declare_parameter('return_home', True)

        p = self.get_parameter
        self._global_frame = p('global_frame').value
        self._robot_frame = p('robot_frame').value
        self._goal_timeout = float(p('goal_timeout').value)

        self._map: OccupancyGrid | None = None
        self._blacklist: list[tuple[float, float]] = []
        self._home: tuple[float, float] | None = None
        self._goal_xy: tuple[float, float] | None = None
        self._goal_handle = None
        self._goal_sent_at: float | None = None
        self._goal_seq = 0
        self._empty_checks = 0
        self._goals_reached = 0
        self._finished = False
        self._started_at: float | None = None

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', self._on_map, map_qos)
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_timer(float(p('planning_period').value), self._on_timer)
        self.get_logger().info('Frontier explorer ready, waiting for map and Nav2...')

    # ------------------------------------------------------------- utilities
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _robot_xy(self) -> tuple[float, float] | None:
        try:
            tf = self._tf_buffer.lookup_transform(
                self._global_frame, self._robot_frame, Time(), timeout=Duration(seconds=0.1))
        except TransformException:
            return None
        return (tf.transform.translation.x, tf.transform.translation.y)

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = msg

    # ------------------------------------------------------------ main loop
    def _on_timer(self) -> None:
        if self._finished or self._map is None or not self._client.server_is_ready():
            return
        robot = self._robot_xy()
        if robot is None:
            return
        if self._home is None:
            self._home = robot
            self._started_at = self._now()
            self.get_logger().info(f'Exploration started at ({robot[0]:.2f}, {robot[1]:.2f})')

        if self._goal_xy is not None:
            if self._goal_sent_at is not None and self._now() - self._goal_sent_at > self._goal_timeout:
                self.get_logger().warn('Frontier goal timed out - blacklisting it')
                self._abandon_goal()
            return

        m = self._map
        info = GridInfo(m.info.resolution, m.info.origin.position.x, m.info.origin.position.y,
                        m.info.width, m.info.height)
        grid = grid_from_msg_data(m.data, m.info.width, m.info.height)
        p = self.get_parameter
        grid, info = coarsen_grid(grid, info, int(p('coarsen_factor').value),
                                  free_threshold=int(p('free_threshold').value))
        frontiers = build_frontiers(grid, info, int(p('min_frontier_size').value),
                                    int(p('free_threshold').value))
        target = select_frontier(
            frontiers, robot, self._blacklist,
            blacklist_radius=float(p('blacklist_radius').value),
            min_distance=float(p('min_goal_distance').value),
            size_weight=float(p('size_weight').value),
            distance_weight=float(p('distance_weight').value),
            info=info)

        if target is None:
            self._empty_checks += 1
            self.get_logger().info(
                f'No reachable frontier ({len(frontiers)} found, {len(self._blacklist)} '
                f'blacklisted) - check {self._empty_checks}/'
                f'{int(p("empty_checks_to_finish").value)}')
            if self._empty_checks >= int(p('empty_checks_to_finish').value):
                self._finish()
            return
        self._empty_checks = 0
        self.get_logger().info(
            f'{len(frontiers)} frontiers - heading to ({target.goal[0]:.2f}, {target.goal[1]:.2f}), '
            f'length {target.length_m:.1f} m, score {target.score:.2f}')
        self._send_goal(target.goal, robot)

    # ------------------------------------------------------------ Nav2 goals
    def _send_goal(self, xy: tuple[float, float], robot: tuple[float, float] | None) -> None:
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = self._global_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = xy
        # face the direction of travel
        yaw = math.atan2(xy[1] - robot[1], xy[0] - robot[0]) if robot else 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        goal.pose = pose

        self._goal_seq += 1
        seq = self._goal_seq
        self._goal_xy = xy
        self._goal_sent_at = self._now()
        future = self._client.send_goal_async(goal)
        future.add_done_callback(lambda f, s=seq: self._on_goal_response(f, s))

    def _on_goal_response(self, future, seq: int) -> None:
        handle = future.result()
        if seq != self._goal_seq:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.get_logger().warn('Frontier goal rejected')
            self._blacklist_current()
            return
        self._goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f, s=seq: self._on_result(f, s))

    def _on_result(self, future, seq: int) -> None:
        if seq != self._goal_seq:
            return
        status = future.result().status
        self._goal_handle = None
        if self._finished:
            self.get_logger().info('Back home - exploration finished.')
            self._goal_xy = None
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._goals_reached += 1
            self._goal_xy = None
            self._goal_sent_at = None
        else:
            self.get_logger().warn(f'Frontier goal failed (status {status}) - blacklisting it')
            self._blacklist_current()

    def _blacklist_current(self) -> None:
        if self._goal_xy is not None:
            self._blacklist.append(self._goal_xy)
        self._goal_xy = None
        self._goal_sent_at = None

    def _abandon_goal(self) -> None:
        self._goal_seq += 1
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None
        self._blacklist_current()

    # -------------------------------------------------------------- finishing
    def _finish(self) -> None:
        self._finished = True
        duration = self._now() - (self._started_at or self._now())
        self.get_logger().info(
            f'Exploration complete: {self._goals_reached} frontiers reached, '
            f'{len(self._blacklist)} blacklisted, {duration:.0f} s')
        if self.get_parameter('save_map').value:
            self._save_map()
        if self.get_parameter('return_home').value and self._home is not None:
            self.get_logger().info('Returning home')
            self._send_goal(self._home, self._robot_xy())

    def _save_map(self) -> None:
        try:
            from slam_toolbox.srv import SaveMap
        except ImportError:
            self.get_logger().error('slam_toolbox interfaces not found - map not saved')
            return
        path = os.path.expanduser(self.get_parameter('map_save_path').value)
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        client = self.create_client(SaveMap, 'slam_toolbox/save_map')
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('slam_toolbox/save_map unavailable - map not saved')
            return
        request = SaveMap.Request()
        request.name.data = path
        client.call_async(request).add_done_callback(
            lambda _f: self.get_logger().info(f'Map saved to {path}.pgm/.yaml'))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
