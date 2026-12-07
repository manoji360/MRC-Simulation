"""OSU drive-interface tests without ROS: fraction conversion, joy_to_drive maths, and a closed loop through both."""

import math
import sys
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SRC / "mrc_osu_autonomy"))
sys.path.insert(0, str(SRC / "mrc_waypoint_demo"))
from mrc_osu_autonomy.osu_interface import (  # noqa: E402
    MAX_ANGULAR_VEL, MAX_LINEAR_VEL, PERIOD_S, WATCHDOG_S, JoyToDrive, to_fraction,
)
from mrc_waypoint_demo.controller import WaypointController, parse_waypoints, wrap_angle  # noqa: E402


def test_constants_match_osu_joy_to_drive():
    """Values from Rover_2026_2027 rover2_control/joy_to_drive.py."""
    assert (MAX_LINEAR_VEL, MAX_ANGULAR_VEL, WATCHDOG_S, PERIOD_S) == (3.7, 4.0, 2.0, 0.03)


def test_to_fraction_scales_and_keeps_signs():
    """m/s and rad/s become fractions of the top speed; reverse and right turns stay negative."""
    assert to_fraction(1.85, 2.0) == pytest.approx((0.5, 0.5))
    assert to_fraction(-1.0, -1.0) == pytest.approx((-1.0 / 3.7, -0.25))
    assert to_fraction(0.0, 0.0) == (0.0, 0.0)


def test_to_fraction_clamps_to_full_speed():
    """Requests faster than the rover can go become +/-1."""
    assert to_fraction(10.0, -10.0) == (1.0, -1.0)


def test_to_fraction_honours_joy_to_drive_scalars():
    """With linear_vel_scalar 0.5, top speed is 1.85 m/s, so 1.85 m/s is a full-scale command."""
    assert to_fraction(1.85, 1.0, linear_vel_scalar=0.5, angular_vel_scalar=0.25) == pytest.approx((1.0, 1.0))
    with pytest.raises(ValueError):
        to_fraction(1.0, 0.0, linear_vel_scalar=0.0)


@pytest.mark.parametrize("scalars", [(1.0, 1.0), (0.5, 0.8)])
def test_round_trip_reproduces_requested_speed(scalars):
    """to_fraction followed by joy_to_drive gives back the m/s and rad/s the autonomy asked for."""
    drive = JoyToDrive(*scalars)
    for linear, angular in [(1.0, 0.5), (-0.7, -1.2), (0.0, 0.3)]:
        drive.command(*to_fraction(linear, angular, *scalars), now=0.0)
        assert drive.output(now=0.03) == pytest.approx((linear, angular))


def test_watchdog_zeros_after_two_seconds():
    """joy_to_drive keeps the last command for 2 s, then sends zeros until a new message arrives."""
    drive = JoyToDrive()
    assert drive.output(now=0.0) == (0.0, 0.0)        # nothing received yet
    drive.command(0.5, -0.25, now=10.0)
    assert drive.output(now=11.99) == pytest.approx((1.85, -1.0))
    assert drive.output(now=12.0) == (0.0, 0.0)
    drive.command(0.1, 0.0, now=12.5)
    assert drive.output(now=12.6) == pytest.approx((0.37, 0.0))


def test_closed_loop_through_osu_interface_reaches_waypoints():
    """Controller -> /cmd_vel fraction -> joy_to_drive -> rover with 2 m/s^2, 2 rad/s^2 limits: drives the 5 m square."""
    waypoints = parse_waypoints([5.0, 0.0, 5.0, 5.0, 0.0, 5.0, 0.0, 0.0])
    controller = WaypointController(waypoints)
    drive = JoyToDrive()
    x = y = yaw = v = w = 0.0
    dt, accel = PERIOD_S, 2.0
    for i in range(int(120.0 / dt)):
        now = i * dt
        cmd = controller.step(x, y, yaw)
        if cmd.done:
            break
        f_lin, f_ang = to_fraction(cmd.linear, cmd.angular)
        assert abs(f_lin) <= 1.0 and abs(f_ang) <= 1.0
        drive.command(f_lin, f_ang, now)
        target_v, target_w = drive.output(now)
        v += max(-accel * dt, min(accel * dt, target_v - v))
        w += max(-accel * dt, min(accel * dt, target_w - w))
        yaw = wrap_angle(yaw + w * dt)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
    assert controller.finished
    assert math.hypot(x, y) < controller.tolerance + 0.1
