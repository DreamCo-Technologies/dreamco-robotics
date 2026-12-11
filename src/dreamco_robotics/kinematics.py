"""Pure differential-drive kinematics; no hardware or actuator integration."""
from __future__ import annotations
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class WheelCommand:
    left_mps: float
    right_mps: float


def _finite_number(value: float, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


def differential_drive(linear_mps: float, angular_rps: float, wheel_base_m: float) -> WheelCommand:
    linear = _finite_number(linear_mps, "linear velocity")
    angular = _finite_number(angular_rps, "angular velocity")
    wheel_base = _finite_number(wheel_base_m, "wheel base")
    if wheel_base <= 0.0:
        raise ValueError("wheel base must be positive")
    half_turn_speed = angular * wheel_base / 2.0
    left = linear - half_turn_speed
    right = linear + half_turn_speed
    if not math.isfinite(left) or not math.isfinite(right):
        raise ValueError("computed wheel velocity is outside the supported range")
    return WheelCommand(left, right)


def within_speed_limit(command: WheelCommand, limit_mps: float) -> bool:
    try:
        limit = _finite_number(limit_mps, "speed limit")
        left = _finite_number(command.left_mps, "left wheel velocity")
        right = _finite_number(command.right_mps, "right wheel velocity")
    except (ValueError, AttributeError):
        return False
    return limit >= 0.0 and max(abs(left), abs(right)) <= limit


def clamp_wheel_command(command: WheelCommand, limit_mps: float) -> WheelCommand:
    limit = _finite_number(limit_mps, "speed limit")
    left = _finite_number(command.left_mps, "left wheel velocity")
    right = _finite_number(command.right_mps, "right wheel velocity")
    if limit < 0.0:
        raise ValueError("speed limit must not be negative")
    peak = max(abs(left), abs(right))
    if peak <= limit or peak == 0.0:
        return WheelCommand(left, right)
    scale = limit / peak
    return WheelCommand(left * scale, right * scale)
