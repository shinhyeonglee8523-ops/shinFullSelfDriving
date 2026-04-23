"""Classical low-level controllers for the driver.

- `PurePursuitController` : geometric lateral controller. Given a world-frame
  ego pose and a trajectory, picks a lookahead point and returns a normalized
  steer command in [-1, 1] using the bicycle model.

- `LongitudinalPID` : discrete PID over speed error. Returns a bipolar
  normalized acceleration in [-1, 1], which the driver splits into
  (throttle, brake) at the ActionCmd boundary.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import List, Optional, Sequence, Tuple


@dataclass
class PurePursuitController:
    wheelbase_m: float = 2.7
    min_lookahead_m: float = 3.0
    lookahead_gain: float = 0.8
    max_steer_rad: float = math.radians(70.0)

    def steer(
        self,
        *,
        ego_x_m: float,
        ego_y_m: float,
        ego_heading_rad: float,
        ego_speed_mps: float,
        trajectory_xy: Sequence[Tuple[float, float]],
    ) -> Tuple[float, dict]:
        if not trajectory_xy:
            return 0.0, {"reason": "empty_trajectory"}

        lookahead_m = max(self.min_lookahead_m, self.lookahead_gain * max(0.0, ego_speed_mps))
        target = _find_lookahead_point(trajectory_xy, ego_x_m, ego_y_m, lookahead_m)
        dx = target[0] - ego_x_m
        dy = target[1] - ego_y_m
        cos_h = math.cos(ego_heading_rad)
        sin_h = math.sin(ego_heading_rad)
        x_body = cos_h * dx + sin_h * dy
        y_body = -sin_h * dx + cos_h * dy
        l2 = max(1e-3, x_body * x_body + y_body * y_body)

        steer_rad = math.atan2(2.0 * self.wheelbase_m * y_body, l2)
        steer_rad = max(-self.max_steer_rad, min(self.max_steer_rad, steer_rad))
        steer_norm = steer_rad / self.max_steer_rad

        diag = {
            "lookahead_m": float(lookahead_m),
            "target_xy": [float(target[0]), float(target[1])],
            "steer_rad": float(steer_rad),
            "steer_norm": float(steer_norm),
        }
        return float(steer_norm), diag


def _find_lookahead_point(
    trajectory_xy: Sequence[Tuple[float, float]],
    ego_x: float,
    ego_y: float,
    lookahead_m: float,
) -> Tuple[float, float]:
    for x, y in trajectory_xy:
        if math.hypot(x - ego_x, y - ego_y) >= lookahead_m:
            return float(x), float(y)
    return float(trajectory_xy[-1][0]), float(trajectory_xy[-1][1])


@dataclass
class LongitudinalPID:
    kp: float = 0.4
    ki: float = 0.05
    kd: float = 0.02
    integral_clamp: float = 5.0
    deadband_mps: float = 0.1
    _integral: float = field(default=0.0, init=False, repr=False)
    _last_error: Optional[float] = field(default=None, init=False, repr=False)

    def reset(self) -> None:
        self._integral = 0.0
        self._last_error = None

    def step(self, *, current_speed_mps: float, target_speed_mps: float, dt_s: float) -> Tuple[float, float, dict]:
        dt = max(1e-3, float(dt_s))
        error = float(target_speed_mps) - float(current_speed_mps)

        if abs(error) < self.deadband_mps:
            derivative = 0.0
        else:
            derivative = 0.0 if self._last_error is None else (error - self._last_error) / dt

        self._integral += error * dt
        if self._integral > self.integral_clamp:
            self._integral = self.integral_clamp
        elif self._integral < -self.integral_clamp:
            self._integral = -self.integral_clamp

        u = self.kp * error + self.ki * self._integral + self.kd * derivative
        u = max(-1.0, min(1.0, u))
        self._last_error = error

        throttle = max(0.0, u)
        brake = max(0.0, -u)
        diag = {
            "speed_error_mps": float(error),
            "integral": float(self._integral),
            "u": float(u),
            "throttle": float(throttle),
            "brake": float(brake),
        }
        return throttle, brake, diag
