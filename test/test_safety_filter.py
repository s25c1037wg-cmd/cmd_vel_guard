# SPDX-FileCopyrightText: 2026 Yusuke Kimura
# SPDX-License-Identifier: MIT

import math
import pytest

from cmd_vel_guard.safety_filter import GuardConfig, VelocityGuardFilter


def test_idle_before_first_command() -> None:
    guard = VelocityGuardFilter()
    output = guard.step(now=1.0, dt=0.05)

    assert output.linear_x == pytest.approx(0.0)
    assert output.angular_z == pytest.approx(0.0)
    assert output.status == 'IDLE'


def test_acceleration_ramping_and_pass() -> None:
    config = GuardConfig(
        max_linear_vel=0.5,
        max_angular_vel=1.5,
        max_linear_accel=1.0,
        max_angular_accel=2.0,
        watchdog_timeout=1.0,
    )
    guard = VelocityGuardFilter(config)
    guard.set_command(0.3, -0.4, now=0.0)

    step1 = guard.step(now=0.1, dt=0.1)
    assert step1.linear_x == pytest.approx(0.1)
    assert step1.angular_z == pytest.approx(-0.2)
    assert step1.status == 'LIMITED'

    step2 = guard.step(now=0.2, dt=0.1)
    assert step2.linear_x == pytest.approx(0.2)
    assert step2.angular_z == pytest.approx(-0.4)
    assert step2.status == 'LIMITED'

    step3 = guard.step(now=0.3, dt=0.1)
    assert step3.linear_x == pytest.approx(0.3)
    assert step3.angular_z == pytest.approx(-0.4)
    assert step3.status == 'PASS'


def test_velocity_clamping_positive_and_negative() -> None:
    config = GuardConfig(
        max_linear_vel=0.4,
        max_angular_vel=1.2,
        max_linear_accel=10.0,
        max_angular_accel=30.0,
        watchdog_timeout=1.0,
    )
    guard = VelocityGuardFilter(config)

    guard.set_command(1.8, 3.0, now=0.0)
    out_pos = guard.step(now=0.1, dt=0.1)
    assert out_pos.linear_x == pytest.approx(0.4)
    assert out_pos.angular_z == pytest.approx(1.2)
    assert out_pos.status == 'LIMITED'

    guard.set_command(-2.5, -4.0, now=0.2)
    out_neg = guard.step(now=0.3, dt=0.1)
    assert out_neg.linear_x == pytest.approx(-0.4)
    assert out_neg.angular_z == pytest.approx(-1.2)
    assert out_neg.status == 'LIMITED'


def test_non_finite_values_are_sanitized() -> None:
    guard = VelocityGuardFilter()
    guard.set_command(math.nan, math.inf, now=0.0)
    output = guard.step(now=0.05, dt=0.05)

    assert output.linear_x == pytest.approx(0.0)
    assert output.angular_z == pytest.approx(0.0)
    assert output.status == 'LIMITED'


def test_watchdog_timeout_and_recovery() -> None:
    config = GuardConfig(
        max_linear_vel=0.5,
        max_linear_accel=10.0,
        watchdog_timeout=0.3,
    )
    guard = VelocityGuardFilter(config)
    guard.set_command(0.3, 0.0, now=1.0)

    active = guard.step(now=1.1, dt=0.1)
    assert active.linear_x == pytest.approx(0.3)
    assert active.status == 'PASS'

    timed_out = guard.step(now=1.4, dt=0.3)
    assert timed_out.linear_x == pytest.approx(0.0)
    assert timed_out.angular_z == pytest.approx(0.0)
    assert timed_out.status == 'TIMEOUT'

    guard.set_command(0.2, 0.0, now=1.5)
    recovered = guard.step(now=1.55, dt=0.05)
    assert recovered.linear_x == pytest.approx(0.2)
    assert recovered.status == 'PASS'


def test_estop_stops_immediately_and_releases_safely() -> None:
    config = GuardConfig(max_linear_vel=0.5, max_linear_accel=10.0, watchdog_timeout=1.0)
    guard = VelocityGuardFilter(config)
    guard.set_command(0.4, 0.5, now=0.0)
    guard.step(now=0.1, dt=0.1)

    guard.set_estop(True)
    assert guard.estop_active is True

    guard.set_command(0.5, 1.0, now=0.2)
    stopped = guard.step(now=0.25, dt=0.05)
    assert stopped.linear_x == pytest.approx(0.0)
    assert stopped.angular_z == pytest.approx(0.0)
    assert stopped.status == 'ESTOP'

    guard.set_estop(False)
    assert guard.estop_active is False

    released = guard.step(now=0.3, dt=0.05)
    assert released.linear_x == pytest.approx(0.0)
    assert released.angular_z == pytest.approx(0.0)
    assert released.status == 'IDLE'


def test_invalid_config_raises_value_error() -> None:
    with pytest.raises(ValueError):
        GuardConfig(max_linear_vel=-0.1)
    with pytest.raises(ValueError):
        GuardConfig(watchdog_timeout=math.nan)


def test_deceleration_and_direction_reversal() -> None:
    config = GuardConfig(
        max_linear_vel=0.6,
        max_linear_accel=2.0,
        watchdog_timeout=1.0,
    )
    guard = VelocityGuardFilter(config)
    guard.set_command(0.4, 0.0, now=0.0)
    assert guard.step(now=0.2, dt=0.2).linear_x == pytest.approx(0.4)

    guard.set_command(-0.4, 0.0, now=0.3)
    mid = guard.step(now=0.5, dt=0.2)
    assert mid.linear_x == pytest.approx(0.0)
    assert mid.status == 'LIMITED'

    final = guard.step(now=0.7, dt=0.2)
    assert final.linear_x == pytest.approx(-0.4)
    assert final.status == 'PASS'


def test_watchdog_disabled_when_zero() -> None:
    config = GuardConfig(
        max_linear_vel=0.5,
        max_linear_accel=10.0,
        watchdog_timeout=0.0,
    )
    guard = VelocityGuardFilter(config)
    guard.set_command(0.3, 0.0, now=0.0)
    out = guard.step(now=10.0, dt=0.1)
    assert out.linear_x == pytest.approx(0.3)
    assert out.status == 'PASS'


def test_lateral_velocity_clamped_to_zero_by_default() -> None:
    guard = VelocityGuardFilter()
    guard.set_command(0.2, 0.0, now=0.0, linear_y=0.5)
    out = guard.step(now=0.5, dt=0.5)
    assert out.linear_x == pytest.approx(0.2)
    assert out.linear_y == pytest.approx(0.0)
    assert out.status == 'LIMITED'


def test_lateral_velocity_omnidirectional_ramp_and_clamp() -> None:
    config = GuardConfig(
        max_linear_vel=0.5,
        max_lateral_vel=0.3,
        max_lateral_accel=1.0,
        watchdog_timeout=1.0,
    )
    guard = VelocityGuardFilter(config)
    guard.set_command(0.0, 0.0, now=0.0, linear_y=0.8)

    step1 = guard.step(now=0.2, dt=0.2)
    assert step1.linear_y == pytest.approx(0.2)
    assert step1.status == 'LIMITED'

    step2 = guard.step(now=0.4, dt=0.2)
    assert step2.linear_y == pytest.approx(0.3)
    assert step2.status == 'LIMITED'


def test_reset_returns_to_idle_and_blocks_during_estop() -> None:
    config = GuardConfig(watchdog_timeout=0.2)
    guard = VelocityGuardFilter(config)
    guard.set_command(0.3, 0.0, now=0.0)
    assert guard.step(now=0.5, dt=0.1).status == 'TIMEOUT'

    assert guard.reset() is True
    assert guard.step(now=0.6, dt=0.1).status == 'IDLE'

    guard.set_estop(True)
    assert guard.reset() is False
    assert guard.step(now=0.7, dt=0.1).status == 'ESTOP'
