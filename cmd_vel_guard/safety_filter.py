# SPDX-FileCopyrightText: 2026 Yusuke Kimura
# SPDX-License-Identifier: MIT

from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class GuardConfig:
    """Configuration limits for velocity safety filtering."""

    max_linear_vel: float = 0.5
    max_lateral_vel: float = 0.0
    max_angular_vel: float = 1.5
    max_linear_accel: float = 1.0
    max_lateral_accel: float = 1.0
    max_angular_accel: float = 3.0
    watchdog_timeout: float = 0.5

    def __post_init__(self) -> None:
        for field_name in (
            'max_linear_vel',
            'max_lateral_vel',
            'max_angular_vel',
            'max_linear_accel',
            'max_lateral_accel',
            'max_angular_accel',
            'watchdog_timeout',
        ):
            value = getattr(self, field_name)
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f'{field_name} must be a finite non-negative number')


@dataclass(frozen=True)
class GuardOutput:
    """Filtered velocity output and safety status."""

    linear_x: float
    angular_z: float
    status: str
    linear_y: float = 0.0


def _clamp(value: float, limit: float) -> tuple[float, bool]:
    if value > limit:
        return limit, True
    if value < -limit:
        return -limit, True
    return value, False


def _move_toward(current: float, target: float, max_delta: float) -> tuple[float, bool]:
    diff = target - current
    if abs(diff) <= max_delta:
        return target, False
    step = max_delta if diff > 0.0 else -max_delta
    return current + step, True


class VelocityGuardFilter:
    """Velocity clamp, slew-rate limiter, watchdog stop, and emergency stop filter."""

    def __init__(self, config: Optional[GuardConfig] = None) -> None:
        self._config = config if config is not None else GuardConfig()
        self._current_linear = 0.0
        self._current_lateral = 0.0
        self._current_angular = 0.0
        self._target_linear = 0.0
        self._target_lateral = 0.0
        self._target_angular = 0.0
        self._last_cmd_time: Optional[float] = None
        self._last_cmd_limited = False
        self._estop_active = False

    @property
    def estop_active(self) -> bool:
        return self._estop_active

    def set_command(
        self,
        linear_x: float,
        angular_z: float,
        now: float,
        linear_y: float = 0.0,
    ) -> bool:
        """Accept a new raw velocity command and return True if non-finite input was sanitized."""
        sanitized = False
        if not math.isfinite(linear_x):
            linear_x = 0.0
            sanitized = True
        if not math.isfinite(linear_y):
            linear_y = 0.0
            sanitized = True
        if not math.isfinite(angular_z):
            angular_z = 0.0
            sanitized = True

        clamped_lin, lin_clamped = _clamp(linear_x, self._config.max_linear_vel)
        clamped_lat, lat_clamped = _clamp(linear_y, self._config.max_lateral_vel)
        clamped_ang, ang_clamped = _clamp(angular_z, self._config.max_angular_vel)

        if self._estop_active:
            return sanitized

        self._target_linear = clamped_lin
        self._target_lateral = clamped_lat
        self._target_angular = clamped_ang
        self._last_cmd_time = now
        self._last_cmd_limited = sanitized or lin_clamped or lat_clamped or ang_clamped
        return sanitized

    def set_estop(self, active: bool) -> None:
        """Enable or release emergency stop safely."""
        self._estop_active = bool(active)
        self._current_linear = 0.0
        self._current_lateral = 0.0
        self._current_angular = 0.0
        self._target_linear = 0.0
        self._target_lateral = 0.0
        self._target_angular = 0.0
        self._last_cmd_limited = False
        if not self._estop_active:
            self._last_cmd_time = None

    def reset(self) -> bool:
        """Reset velocities and timeout state to IDLE. Returns False if E-stop is active."""
        if self._estop_active:
            return False
        self._current_linear = 0.0
        self._current_lateral = 0.0
        self._current_angular = 0.0
        self._target_linear = 0.0
        self._target_lateral = 0.0
        self._target_angular = 0.0
        self._last_cmd_time = None
        self._last_cmd_limited = False
        return True

    def step(self, now: float, dt: float) -> GuardOutput:
        """Advance the filter by dt seconds and return safe velocity and status."""
        if self._estop_active:
            self._current_linear = 0.0
            self._current_lateral = 0.0
            self._current_angular = 0.0
            return GuardOutput(0.0, 0.0, 'ESTOP', 0.0)

        if self._last_cmd_time is None:
            self._current_linear = 0.0
            self._current_lateral = 0.0
            self._current_angular = 0.0
            return GuardOutput(0.0, 0.0, 'IDLE', 0.0)

        if (
            self._config.watchdog_timeout > 0.0
            and (now - self._last_cmd_time) > self._config.watchdog_timeout
        ):
            self._current_linear = 0.0
            self._current_lateral = 0.0
            self._current_angular = 0.0
            self._target_linear = 0.0
            self._target_lateral = 0.0
            self._target_angular = 0.0
            return GuardOutput(0.0, 0.0, 'TIMEOUT', 0.0)

        safe_dt = max(dt, 0.0)
        lin_delta = self._config.max_linear_accel * safe_dt
        lat_delta = self._config.max_lateral_accel * safe_dt
        ang_delta = self._config.max_angular_accel * safe_dt

        next_lin, lin_ramped = _move_toward(
            self._current_linear, self._target_linear, lin_delta
        )
        next_lat, lat_ramped = _move_toward(
            self._current_lateral, self._target_lateral, lat_delta
        )
        next_ang, ang_ramped = _move_toward(
            self._current_angular, self._target_angular, ang_delta
        )

        self._current_linear = next_lin
        self._current_lateral = next_lat
        self._current_angular = next_ang

        is_limited = (
            self._last_cmd_limited or lin_ramped or lat_ramped or ang_ramped
        )
        status = 'LIMITED' if is_limited else 'PASS'
        return GuardOutput(
            self._current_linear,
            self._current_angular,
            status,
            self._current_lateral,
        )
