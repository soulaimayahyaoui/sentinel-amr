"""Patrol manager: drives the robot through a list of waypoints using Nav2.

Interfaces
  action client  navigate_to_pose      (nav2_msgs/NavigateToPose)
  service        patrol/command        (sentinel_interfaces/PatrolCommand)
  publisher      patrol/status         (sentinel_interfaces/MissionStatus)
  subscriber     safety/stop           (std_msgs/Bool, informational)

All decisions are delegated to PatrolStateMachine; this node is a thin,
non-blocking adapter between ROS events and that state machine.
"""
from __future__ import annotations

import os

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sentinel_interfaces.msg import MissionStatus
from sentinel_interfaces.srv import PatrolCommand
from std_msgs.msg import Bool
import yaml

from sentinel_autonomy.patrol_logic import (Action, InvalidTransition, parse_waypoints,
                                            PatrolState, PatrolStateMachine, Waypoint)

STATE_TO_MSG = {
    PatrolState.IDLE: MissionStatus.STATE_IDLE,
    PatrolState.NAVIGATING: MissionStatus.STATE_NAVIGATING,
    PatrolState.DWELLING: MissionStatus.STATE_DWELLING,
    PatrolState.PAUSED: MissionStatus.STATE_PAUSED,
    PatrolState.COMPLETED: MissionStatus.STATE_COMPLETED,
    PatrolState.FAILED: MissionStatus.STATE_FAILED,
}


class PatrolManager(Node):

    def __init__(self) -> None:
        super().__init__('patrol_manager')

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('loop', True)
        self.declare_parameter('max_loops', 0)
        self.declare_parameter('dwell_time', 2.0)
        self.declare_parameter('max_retries', 2)
        self.declare_parameter('goal_timeout', 90.0)
        self.declare_parameter('autostart', True)

        path = os.path.expanduser(self.get_parameter('waypoints_file').value)
        if not path or not os.path.isfile(path):
            raise RuntimeError(f"Parameter 'waypoints_file' is not a valid file: '{path}'")
        with open(path, 'r', encoding='utf-8') as f:
            config = yaml.safe_load(f) or {}
        self._frame_id = config.get('frame_id', 'map')
        waypoints = parse_waypoints(config.get('waypoints', []))

        self._sm = PatrolStateMachine(
            waypoints,
            loop=self.get_parameter('loop').value,
            max_loops=self.get_parameter('max_loops').value,
            dwell_time=self.get_parameter('dwell_time').value,
            max_retries=self.get_parameter('max_retries').value,
        )
        self._goal_timeout = float(self.get_parameter('goal_timeout').value)
        self._autostart_pending = bool(self.get_parameter('autostart').value)

        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._status_pub = self.create_publisher(MissionStatus, 'patrol/status', 10)
        self.create_service(PatrolCommand, 'patrol/command', self._on_command)
        self.create_subscription(Bool, 'safety/stop', self._on_safety, 10)
        self.create_timer(0.1, self._on_tick)
        self.create_timer(0.5, self._publish_status)

        # Goal bookkeeping: every goal gets a sequence number so late
        # callbacks from cancelled/superseded goals are ignored.
        self._goal_seq = 0
        self._goal_handle = None
        self._goal_sent_at: float | None = None
        self._send_pending = False
        self._distance_remaining = 0.0
        self._safety_stop = False
        self._last_state = self._sm.state

        names = ', '.join(w.name for w in waypoints)
        self.get_logger().info(f'Loaded {len(waypoints)} waypoints: {names}')

    # ------------------------------------------------------------- utilities
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _execute(self, action: Action) -> None:
        if action == Action.SEND_GOAL:
            self._send_goal(self._sm.current_waypoint)
        elif action == Action.CANCEL_GOAL:
            self._cancel_goal()

    def _make_pose(self, wp: Waypoint) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = self._frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = wp.x
        pose.pose.position.y = wp.y
        qx, qy, qz, qw = wp.quaternion()
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    # ------------------------------------------------------------ Nav2 goals
    def _send_goal(self, wp: Waypoint) -> None:
        if not self._client.server_is_ready():
            # retried from _on_tick once Nav2 is up
            self._send_pending = True
            self.get_logger().warn('navigate_to_pose server not ready, will retry',
                                   throttle_duration_sec=5.0)
            return
        self._send_pending = False
        self._goal_seq += 1
        seq = self._goal_seq
        goal = NavigateToPose.Goal()
        goal.pose = self._make_pose(wp)
        retry = f' (retry {self._sm.retries})' if self._sm.retries else ''
        self.get_logger().info(f'-> {wp.name} ({wp.x:.2f}, {wp.y:.2f}){retry}')
        future = self._client.send_goal_async(
            goal, feedback_callback=lambda fb, s=seq: self._on_feedback(fb, s))
        future.add_done_callback(lambda f, s=seq: self._on_goal_response(f, s))
        self._goal_sent_at = self._now()

    def _cancel_goal(self) -> None:
        self._goal_seq += 1          # invalidate callbacks of the current goal
        self._send_pending = False
        self._goal_sent_at = None
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None

    def _on_goal_response(self, future, seq: int) -> None:
        handle = future.result()
        if seq != self._goal_seq:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.get_logger().warn('Goal rejected by Nav2')
            self._goal_sent_at = None
            self._execute(self._sm.goal_failed())
            return
        self._goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f, s=seq: self._on_result(f, s))

    def _on_feedback(self, feedback_msg, seq: int) -> None:
        if seq == self._goal_seq:
            self._distance_remaining = float(feedback_msg.feedback.distance_remaining)

    def _on_result(self, future, seq: int) -> None:
        if seq != self._goal_seq:
            return
        self._goal_handle = None
        self._goal_sent_at = None
        status = future.result().status
        wp = self._sm.current_waypoint
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'Reached {wp.name}')
            self._execute(self._sm.goal_succeeded(self._now()))
        else:
            self.get_logger().warn(f'Failed to reach {wp.name} (status {status})')
            self._execute(self._sm.goal_failed())

    # ---------------------------------------------------------------- timers
    def _on_tick(self) -> None:
        if self._autostart_pending and self._client.server_is_ready():
            self._autostart_pending = False
            self.get_logger().info('Nav2 is ready - starting patrol')
            self._execute(self._sm.start())

        if self._send_pending and self._sm.state == PatrolState.NAVIGATING:
            self._send_goal(self._sm.current_waypoint)

        if (self._sm.state == PatrolState.NAVIGATING and self._goal_sent_at is not None
                and self._now() - self._goal_sent_at > self._goal_timeout):
            self.get_logger().warn(f'Goal timed out after {self._goal_timeout:.0f}s')
            self._cancel_goal()
            self._execute(self._sm.goal_failed())

        self._execute(self._sm.tick(self._now()))

        if self._sm.state != self._last_state:
            self.get_logger().info(f'State: {self._last_state.name} -> {self._sm.state.name}')
            self._last_state = self._sm.state

    def _publish_status(self) -> None:
        sm = self._sm
        msg = MissionStatus()
        msg.stamp = self.get_clock().now().to_msg()
        msg.state = STATE_TO_MSG[sm.state]
        msg.state_name = sm.state.name
        msg.current_waypoint = sm.current_waypoint.name
        msg.waypoint_index = sm.index
        msg.waypoint_count = len(sm.waypoints)
        msg.loops_completed = sm.loops_completed
        msg.goals_succeeded = sm.goals_succeeded
        msg.goals_failed = sm.goals_failed
        msg.retries_current_goal = sm.retries
        msg.distance_remaining = self._distance_remaining \
            if sm.state == PatrolState.NAVIGATING else 0.0
        msg.safety_stop_active = self._safety_stop
        msg.target_pose = self._make_pose(sm.current_waypoint).pose
        self._status_pub.publish(msg)

    # ------------------------------------------------------------- callbacks
    def _on_safety(self, msg: Bool) -> None:
        if msg.data and not self._safety_stop:
            self.get_logger().warn('Safety governor is blocking translation')
        self._safety_stop = bool(msg.data)

    def _on_command(self, request, response):
        handlers = {
            PatrolCommand.Request.START: ('start', self._sm.start),
            PatrolCommand.Request.PAUSE: ('pause', self._sm.pause),
            PatrolCommand.Request.RESUME: ('resume', lambda: self._sm.resume(self._now())),
            PatrolCommand.Request.STOP: ('stop', self._sm.stop),
        }
        if request.command not in handlers:
            response.success = False
            response.message = f'Unknown command {request.command}'
            return response
        name, handler = handlers[request.command]
        try:
            action = handler()
        except InvalidTransition as exc:
            response.success = False
            response.message = str(exc)
            return response
        self._autostart_pending = False
        self._execute(action)
        response.success = True
        response.message = f'{name}: now {self._sm.state.name}'
        self.get_logger().info(f'Operator command -> {response.message}')
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PatrolManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
