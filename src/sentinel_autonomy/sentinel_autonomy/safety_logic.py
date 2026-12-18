"""Pure-Python velocity governor logic (no ROS dependency).

The governor sits between Nav2 (or teleop) and the wheels:

    /cmd_vel  -->  safety_governor  -->  /cmd_vel_safe  -->  diff-drive

Zones are measured from the lidar centre inside a sector that follows the
direction of travel (front when driving forward, rear when reversing):

    distance <= stop_distance  : translation blocked (rotation still allowed,
                                 so the planner can turn away and recover)
    distance <  slow_distance  : translation scaled down linearly
    otherwise                  : command passed through unchanged
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class SafetyConfig:
    stop_distance: float = 0.35
    slow_distance: float = 0.80
    min_slow_factor: float = 0.25
    sector_half_angle: float = math.radians(30.0)

    def __post_init__(self) -> None:
        if not 0.0 < self.stop_distance < self.slow_distance:
            raise ValueError('Require 0 < stop_distance < slow_distance')
        if not 0.0 < self.min_slow_factor <= 1.0:
            raise ValueError('min_slow_factor must be in (0, 1]')


@dataclass(frozen=True)
class GovernorOutput:
    linear: float
    angular: float
    stop_active: bool
    speed_factor: float
    checked_distance: float


def _angle_diff(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


def sector_min_range(ranges: Sequence[float], angle_min: float, angle_increment: float,
                     range_min: float, range_max: float,
                     center: float, half_width: float) -> float:
    """Smallest valid range whose beam lies within +/- half_width of center."""
    best = math.inf
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        angle = angle_min + i * angle_increment
        if abs(_angle_diff(angle, center)) <= half_width and r < best:
            best = r
    return best


def speed_factor(distance: float, cfg: SafetyConfig) -> float:
    if distance <= cfg.stop_distance:
        return 0.0
    if distance >= cfg.slow_distance:
        return 1.0
    ratio = (distance - cfg.stop_distance) / (cfg.slow_distance - cfg.stop_distance)
    return cfg.min_slow_factor + (1.0 - cfg.min_slow_factor) * ratio


def govern(linear: float, angular: float, front_distance: float, rear_distance: float,
           cfg: SafetyConfig) -> GovernorOutput:
    """Return the safe command for a requested (linear, angular) velocity."""
    if linear > 0.0:
        distance = front_distance
    elif linear < 0.0:
        distance = rear_distance
    else:
        # pure rotation is always allowed; report front clearance for monitoring
        return GovernorOutput(0.0, angular, front_distance <= cfg.stop_distance,
                              1.0, front_distance)

    factor = speed_factor(distance, cfg)
    return GovernorOutput(linear * factor, angular, factor == 0.0, factor, distance)
