from dataclasses import dataclass
from math import isfinite
@dataclass(frozen=True)
class WheelCommand:
    left_mps: float
    right_mps: float
def differential_drive(linear_mps, angular_rps, wheel_base_m):
    if not all(isfinite(v) for v in (linear_mps,angular_rps,wheel_base_m)) or wheel_base_m<=0: raise ValueError("finite velocities and positive wheel base required")
    half=angular_rps*wheel_base_m/2
    return WheelCommand(linear_mps-half,linear_mps+half)
def within_speed_limit(command,limit_mps):
    return isfinite(limit_mps) and limit_mps>=0 and max(abs(command.left_mps),abs(command.right_mps))<=limit_mps
