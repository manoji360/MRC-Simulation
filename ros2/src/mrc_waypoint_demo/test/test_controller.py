"""Controller tests without ROS: drive a simple unicycle model through the waypoints."""

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mrc_waypoint_demo.controller import (  # noqa: E402
    WaypointController, parse_command, parse_waypoints, wrap_angle, yaw_from_quaternion,
)


def simulate(controller, x=0.0, y=0.0, yaw=0.0, dt=0.05, seconds=120.0, accel=2.0):
    """Unicycle with the rover's acceleration limit (2 m/s^2, 2 rad/s^2). Returns the path."""
    v = w = 0.0
    path = [(x, y)]
    for _ in range(int(seconds / dt)):
        cmd = controller.step(x, y, yaw)
        if cmd.done:
            break
        v += max(-accel * dt, min(accel * dt, cmd.linear - v))
        w += max(-accel * dt, min(accel * dt, cmd.angular - w))
        yaw = wrap_angle(yaw + w * dt)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        path.append((x, y))
    return path


def test_square_is_driven_and_ends_on_target():
    """The controller drives a 5 m square (with the rover's acceleration limits) and stops on the final waypoint."""
    c = WaypointController(parse_waypoints([5, 0, 5, 5, 0, 5, 0, 0]))
    path = simulate(c)
    assert c.finished and c.reached == [0, 1, 2, 3]
    assert math.dist(path[-1], (0.0, 0.0)) <= c.tolerance


def test_turns_in_place_when_target_is_behind():
    """With the target straight behind, the rover turns on the spot at full turn rate."""
    c = WaypointController([(-5.0, 0.0)])
    cmd = c.step(0.0, 0.0, 0.0)            # facing +X, target straight behind
    assert cmd.linear == 0.0 and abs(cmd.angular) == pytest.approx(c.max_turn)


def test_helpers():
    """yaw_from_quaternion, wrap_angle and parse_waypoints behave correctly."""
    assert yaw_from_quaternion(0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)) == pytest.approx(math.pi / 2)
    assert wrap_angle(3 * math.pi) == pytest.approx(math.pi)
    with pytest.raises(ValueError):
        parse_waypoints([1.0, 2.0, 3.0])


def test_parse_command_accepts_mission_commands():
    """/mission/command text: verbs are case/space tolerant; speed carries m/s."""
    assert parse_command("stop") == ("stop", None)
    assert parse_command("  Pause ") == ("pause", None)
    assert parse_command("resume") == ("resume", None)
    assert parse_command("speed 1.5") == ("speed", 1.5)


@pytest.mark.parametrize("text", ["", "go", "speed", "speed fast", "speed -1", "speed 0", "speed nan", "stop now"])
def test_parse_command_rejects_bad_input(text):
    """Unknown verbs, missing/invalid speeds and stray arguments raise ValueError (the node logs and ignores them)."""
    with pytest.raises(ValueError):
        parse_command(text)


def distance_to_segment(p, a, b):
    """Distance (m) from point p to the segment a-b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


@pytest.mark.parametrize("speed", [1.0, 2.5])
def test_stays_close_to_the_straight_legs(speed):
    """With the drive chain's acceleration limits the rover stays within 0.3 m of each leg (outside the arrival
    radius of the waypoints): it slows down for corners and does not drive until it faces the leg."""
    waypoints = [(5.0, 0.0), (5.0, 5.0), (0.0, 5.0)]
    c = WaypointController(waypoints, max_speed=speed)
    corners = [(0.0, 0.0)] + waypoints
    worst = 0.0
    for x, y in simulate(c):
        near_corner = min(math.hypot(x - cx, y - cy) for cx, cy in corners) < 0.6
        leg = min(distance_to_segment((x, y), corners[i], corners[i + 1]) for i in range(len(waypoints)))
        if not near_corner:
            worst = max(worst, leg)
    assert c.finished
    assert worst < 0.3
