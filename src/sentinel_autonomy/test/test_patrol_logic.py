import math

import pytest

from sentinel_autonomy.patrol_logic import (Action, InvalidTransition, parse_waypoints,
                                            PatrolState, PatrolStateMachine, Waypoint)

WPS = [Waypoint('a', 0, 0), Waypoint('b', 1, 0), Waypoint('c', 2, 0)]


def make(**kw):
    defaults = dict(loop=False, dwell_time=1.0, max_retries=1)
    defaults.update(kw)
    return PatrolStateMachine(WPS, **defaults)


def reach(sm, now):
    """Succeed the current goal and finish the dwell."""
    assert sm.goal_succeeded(now) == Action.NONE
    return sm.tick(now + sm.dwell_time)


def test_start_sends_first_goal():
    sm = make()
    assert sm.start() == Action.SEND_GOAL
    assert sm.state == PatrolState.NAVIGATING
    assert sm.current_waypoint.name == 'a'


def test_dwell_then_next_waypoint():
    sm = make()
    sm.start()
    sm.goal_succeeded(now=10.0)
    assert sm.state == PatrolState.DWELLING
    assert sm.tick(10.5) == Action.NONE          # still dwelling
    assert sm.tick(11.0) == Action.SEND_GOAL
    assert sm.current_waypoint.name == 'b'


def test_completes_without_loop():
    sm = make()
    sm.start()
    for i in range(3):
        reach(sm, float(i * 10))
    assert sm.state == PatrolState.COMPLETED
    assert sm.goals_succeeded == 3
    assert sm.loops_completed == 1


def test_loop_with_max_loops():
    sm = make(loop=True, max_loops=2)
    sm.start()
    for i in range(6):
        reach(sm, float(i * 10))
    assert sm.state == PatrolState.COMPLETED
    assert sm.loops_completed == 2
    assert sm.goals_succeeded == 6


def test_infinite_loop_wraps_to_first_waypoint():
    sm = make(loop=True, max_loops=0)
    sm.start()
    for i in range(3):
        reach(sm, float(i * 10))
    assert sm.state == PatrolState.NAVIGATING
    assert sm.index == 0


def test_retry_then_skip():
    sm = make(max_retries=1)
    sm.start()
    assert sm.goal_failed() == Action.SEND_GOAL      # retry
    assert sm.current_waypoint.name == 'a'
    assert sm.goal_failed() == Action.SEND_GOAL      # give up, go to next
    assert sm.current_waypoint.name == 'b'
    assert sm.goals_failed == 1


def test_all_waypoints_failing_ends_in_failed():
    sm = make(max_retries=0, loop=True)
    sm.start()
    for _ in range(len(WPS)):
        sm.goal_failed()
    assert sm.state == PatrolState.FAILED


def test_success_resets_consecutive_failures():
    sm = make(max_retries=0, loop=True)
    sm.start()
    sm.goal_failed()
    sm.goal_failed()
    reach(sm, 0.0)
    assert sm.consecutive_failures == 0
    assert sm.state == PatrolState.NAVIGATING


def test_pause_resume_while_navigating():
    sm = make()
    sm.start()
    assert sm.pause() == Action.CANCEL_GOAL
    assert sm.state == PatrolState.PAUSED
    assert sm.goal_failed() == Action.NONE            # cancel result is ignored
    assert sm.resume(now=5.0) == Action.SEND_GOAL
    assert sm.current_waypoint.name == 'a'


def test_pause_resume_while_dwelling_restarts_timer():
    sm = make()
    sm.start()
    sm.goal_succeeded(0.0)
    assert sm.pause() == Action.NONE
    assert sm.resume(now=100.0) == Action.NONE
    assert sm.state == PatrolState.DWELLING
    assert sm.tick(100.5) == Action.NONE
    assert sm.tick(101.0) == Action.SEND_GOAL


def test_invalid_transitions_raise():
    sm = make()
    with pytest.raises(InvalidTransition):
        sm.pause()
    with pytest.raises(InvalidTransition):
        sm.resume(0.0)
    with pytest.raises(InvalidTransition):
        sm.stop()
    sm.start()
    with pytest.raises(InvalidTransition):
        sm.start()


def test_stop_and_restart_resets_counters():
    sm = make()
    sm.start()
    reach(sm, 0.0)
    assert sm.stop() == Action.CANCEL_GOAL
    assert sm.state == PatrolState.IDLE
    sm.start()
    assert sm.goals_succeeded == 0 and sm.index == 0


def test_parse_waypoints():
    wps = parse_waypoints([{'name': 'x', 'x': 1, 'y': '2', 'yaw': math.pi}, {'x': 0, 'y': 0}])
    assert wps[0] == Waypoint('x', 1.0, 2.0, math.pi)
    assert wps[1].name == 'wp_1'
    with pytest.raises(ValueError):
        parse_waypoints([{'x': 1}])
    with pytest.raises(ValueError):
        parse_waypoints([])


def test_quaternion_is_unit_and_matches_yaw():
    q = Waypoint('q', 0, 0, math.pi / 2).quaternion()
    assert math.isclose(sum(c * c for c in q), 1.0)
    assert math.isclose(2 * math.atan2(q[2], q[3]), math.pi / 2)
