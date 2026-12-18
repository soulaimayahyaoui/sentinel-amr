import math

import pytest

from sentinel_autonomy.safety_logic import govern, SafetyConfig, sector_min_range, speed_factor

CFG = SafetyConfig(stop_distance=0.35, slow_distance=0.8, min_slow_factor=0.25,
                   sector_half_angle=math.radians(30))


def scan_with(obstacles, n=360):
    """Full 360 deg scan (angle_min=-pi) with given {angle_deg: range}."""
    ranges = [10.0] * n
    inc = 2 * math.pi / n
    for deg, r in obstacles.items():
        idx = int(round((math.radians(deg) + math.pi) / inc)) % n
        ranges[idx] = r
    return ranges, -math.pi, inc


def test_sector_min_front_and_rear():
    ranges, amin, inc = scan_with({0: 0.5, 180: 0.3, 90: 0.1})
    front = sector_min_range(ranges, amin, inc, 0.12, 12.0, 0.0, CFG.sector_half_angle)
    rear = sector_min_range(ranges, amin, inc, 0.12, 12.0, math.pi, CFG.sector_half_angle)
    assert front == pytest.approx(0.5)      # obstacle at 90 deg is outside the sector
    assert rear == pytest.approx(0.3)       # rear sector wraps around +/- pi


def test_sector_ignores_invalid_readings():
    ranges, amin, inc = scan_with({0: float('nan'), 5: 0.05, 10: float('inf')})
    d = sector_min_range(ranges, amin, inc, 0.12, 12.0, 0.0, CFG.sector_half_angle)
    assert d == pytest.approx(10.0)


def test_speed_factor_zones():
    assert speed_factor(0.2, CFG) == 0.0
    assert speed_factor(0.35, CFG) == 0.0
    assert speed_factor(2.0, CFG) == 1.0
    mid = speed_factor((0.35 + 0.8) / 2, CFG)
    assert 0.25 < mid < 1.0
    assert speed_factor(0.3501, CFG) == pytest.approx(0.25, abs=1e-3)


def test_forward_blocked_but_rotation_allowed():
    out = govern(0.5, 0.8, front_distance=0.2, rear_distance=5.0, cfg=CFG)
    assert out.linear == 0.0 and out.angular == 0.8 and out.stop_active


def test_reverse_uses_rear_sector():
    out = govern(-0.2, 0.0, front_distance=0.1, rear_distance=5.0, cfg=CFG)
    assert out.linear == pytest.approx(-0.2) and not out.stop_active


def test_slow_zone_scales_speed():
    out = govern(0.4, 0.0, front_distance=0.6, rear_distance=5.0, cfg=CFG)
    assert 0.0 < out.linear < 0.4 and not out.stop_active


def test_clear_path_passthrough():
    out = govern(0.4, -0.3, front_distance=3.0, rear_distance=3.0, cfg=CFG)
    assert (out.linear, out.angular, out.stop_active) == (0.4, -0.3, False)


def test_invalid_config_rejected():
    with pytest.raises(ValueError):
        SafetyConfig(stop_distance=1.0, slow_distance=0.5)
