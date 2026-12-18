"""Pure-Python patrol state machine (no ROS dependency, fully unit-tested).

The ROS node (patrol_manager.py) only translates ROS events into calls on
this class and executes the returned Action. Keeping the decision logic
here makes it testable in milliseconds without a simulator.

    IDLE --start--> NAVIGATING --goal ok--> DWELLING --dwell over--> NAVIGATING ...
                       |  ^                     |
          goal failed  |  | retry               | last waypoint & no loop
                       v  |                     v
                  (skip after max_retries)  COMPLETED
    NAVIGATING/DWELLING --pause--> PAUSED --resume--> NAVIGATING
    every waypoint failed in a row -> FAILED
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Iterable


class PatrolState(Enum):
    IDLE = 0
    NAVIGATING = 1
    DWELLING = 2
    PAUSED = 3
    COMPLETED = 4
    FAILED = 5


class Action(Enum):
    NONE = 0
    SEND_GOAL = 1
    CANCEL_GOAL = 2


class InvalidTransition(RuntimeError):
    """Raised when an operator command is not allowed in the current state."""


@dataclass(frozen=True)
class Waypoint:
    name: str
    x: float
    y: float
    yaw: float = 0.0

    def quaternion(self) -> tuple[float, float, float, float]:
        """(x, y, z, w) quaternion for a planar yaw."""
        return (0.0, 0.0, math.sin(self.yaw / 2.0), math.cos(self.yaw / 2.0))


def parse_waypoints(raw: Iterable[dict]) -> list[Waypoint]:
    """Build waypoints from the YAML list, validating every entry."""
    waypoints = []
    for i, item in enumerate(raw):
        try:
            waypoints.append(Waypoint(
                name=str(item.get('name', f'wp_{i}')),
                x=float(item['x']),
                y=float(item['y']),
                yaw=float(item.get('yaw', 0.0)),
            ))
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f'Invalid waypoint #{i}: {item!r}') from exc
    if not waypoints:
        raise ValueError('At least one waypoint is required')
    return waypoints


class PatrolStateMachine:

    def __init__(self, waypoints: list[Waypoint], loop: bool = True, max_loops: int = 0,
                 dwell_time: float = 2.0, max_retries: int = 2) -> None:
        if not waypoints:
            raise ValueError('At least one waypoint is required')
        self.waypoints = list(waypoints)
        self.loop = loop
        self.max_loops = max(0, int(max_loops))      # 0 = infinite when loop=True
        self.dwell_time = max(0.0, float(dwell_time))
        self.max_retries = max(0, int(max_retries))
        self._reset()
        self.state = PatrolState.IDLE

    # ------------------------------------------------------------------ state
    def _reset(self) -> None:
        self.index = 0
        self.loops_completed = 0
        self.goals_succeeded = 0
        self.goals_failed = 0
        self.retries = 0
        self.consecutive_failures = 0
        self._dwell_until: float | None = None
        self._paused_from: PatrolState | None = None

    @property
    def current_waypoint(self) -> Waypoint:
        return self.waypoints[self.index]

    @property
    def is_active(self) -> bool:
        return self.state in (PatrolState.NAVIGATING, PatrolState.DWELLING, PatrolState.PAUSED)

    # ------------------------------------------------------ operator commands
    def start(self) -> Action:
        if self.is_active:
            raise InvalidTransition(f'Patrol already running ({self.state.name})')
        self._reset()
        self.state = PatrolState.NAVIGATING
        return Action.SEND_GOAL

    def pause(self) -> Action:
        if self.state not in (PatrolState.NAVIGATING, PatrolState.DWELLING):
            raise InvalidTransition(f'Cannot pause from {self.state.name}')
        self._paused_from = self.state
        self.state = PatrolState.PAUSED
        return Action.CANCEL_GOAL if self._paused_from == PatrolState.NAVIGATING else Action.NONE

    def resume(self, now: float) -> Action:
        if self.state != PatrolState.PAUSED:
            raise InvalidTransition(f'Cannot resume from {self.state.name}')
        previous, self._paused_from = self._paused_from, None
        if previous == PatrolState.DWELLING:
            # restart the dwell timer rather than skipping it
            self.state = PatrolState.DWELLING
            self._dwell_until = now + self.dwell_time
            return Action.NONE
        self.state = PatrolState.NAVIGATING
        return Action.SEND_GOAL

    def stop(self) -> Action:
        if not self.is_active:
            raise InvalidTransition(f'Nothing to stop ({self.state.name})')
        was_navigating = self.state == PatrolState.NAVIGATING
        self.state = PatrolState.IDLE
        self._paused_from = None
        return Action.CANCEL_GOAL if was_navigating else Action.NONE

    # --------------------------------------------------------- Nav2 feedback
    def goal_succeeded(self, now: float) -> Action:
        if self.state != PatrolState.NAVIGATING:
            return Action.NONE
        self.goals_succeeded += 1
        self.retries = 0
        self.consecutive_failures = 0
        self.state = PatrolState.DWELLING
        self._dwell_until = now + self.dwell_time
        return Action.NONE

    def goal_failed(self) -> Action:
        if self.state != PatrolState.NAVIGATING:
            return Action.NONE
        if self.retries < self.max_retries:
            self.retries += 1
            return Action.SEND_GOAL
        # give up on this waypoint and move on
        self.goals_failed += 1
        self.consecutive_failures += 1
        self.retries = 0
        if self.consecutive_failures >= len(self.waypoints):
            self.state = PatrolState.FAILED
            return Action.NONE
        return self._advance()

    def tick(self, now: float) -> Action:
        if self.state == PatrolState.DWELLING and self._dwell_until is not None \
                and now >= self._dwell_until:
            self._dwell_until = None
            return self._advance()
        return Action.NONE

    # --------------------------------------------------------------- helpers
    def _advance(self) -> Action:
        self.index += 1
        if self.index >= len(self.waypoints):
            self.loops_completed += 1
            keep_going = self.loop and (self.max_loops == 0 or self.loops_completed < self.max_loops)
            if not keep_going:
                self.index = len(self.waypoints) - 1
                self.state = PatrolState.COMPLETED
                return Action.NONE
            self.index = 0
        self.state = PatrolState.NAVIGATING
        return Action.SEND_GOAL
