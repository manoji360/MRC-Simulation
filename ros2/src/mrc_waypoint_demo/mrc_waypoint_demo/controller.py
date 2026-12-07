"""Waypoint steering logic, free of ROS so it can be unit-tested anywhere.

The rover is skid-steer: it is commanded with a forward speed (m/s) and a turn rate (rad/s).
Each step:
  1. If the current waypoint is within `tolerance`, move on to the next one.
  2. Turn toward a point `lookahead` metres ahead on the straight line from the previous waypoint (or where the
     route started) to the current one, so the rover is pulled back onto that line instead of just aiming at
     the waypoint: turn rate = k_heading * heading error (clamped).
  3. Drive forward only when roughly facing it: speed = max_speed * cos(error), and 0 when the error is
     bigger than `turn_in_place_deg` (turn on the spot first). Slow down within `slowdown_radius` of
     the last waypoint so the rover stops on it instead of overshooting.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


def wrap_angle(a: float) -> float:
    """Angle in (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Heading (rotation about +Z, ROS convention: counter-clockwise from +X) of a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


@dataclass
class Command:
    """One steering command for the rover."""
    linear: float = 0.0   # m/s, + = forward
    """Forward speed in m/s (+ = forward)."""
    angular: float = 0.0  # rad/s, + = turn left
    """Turn rate in rad/s (+ = turn left)."""
    done: bool = False
    """True once every waypoint has been reached (the command is then zero)."""


@dataclass
class WaypointController:
    """Steers a skid-steer rover through waypoints (see the module docstring for the rules)."""
    waypoints: list[tuple[float, float]]
    """Waypoints (x, y) in metres, odom frame."""
    max_speed: float = 1.0           # m/s
    """Top forward speed (m/s)."""
    max_turn: float = 1.0            # rad/s
    """Top turn rate (rad/s)."""
    k_heading: float = 2.0           # (rad/s) per rad of heading error
    """Turn rate per radian of heading error ((rad/s)/rad)."""
    tolerance: float = 0.3           # m: a waypoint counts as reached inside this radius
    """A waypoint counts as reached inside this radius (m)."""
    slowdown_radius: float = 1.5     # m: ramp speed down approaching the final waypoint
    """Slow down inside this distance (m) of the final waypoint."""
    turn_in_place_deg: float = 25.0  # turn on the spot when the heading error is larger than this
    """Turn on the spot (no forward speed) when the heading error is larger than this (degrees)."""
    lookahead: float = 1.0           # m: how far ahead on the path line the rover steers (0 = aim at the waypoint)
    """Distance (m) ahead of the rover's projection on the path line that it steers towards; 0 aims at the waypoint."""
    corner_decel: float = 0.8        # m/s^2: braking the rover is planned to need before a corner
    """Deceleration (m/s^2) used to plan the slow-down before a corner or the last waypoint (below the drive chain's real limit)."""
    min_corner_speed: float = 0.25   # m/s: slowest the rover creeps through a corner
    """Speed (m/s) the rover may still carry through a sharp (90 deg or more) corner."""
    index: int = 0
    """Index of the waypoint being driven to."""
    path_start: tuple[float, float] | None = None
    """Start of the current path segment: the previous waypoint, or where the rover was when the route began."""
    reached: list[int] = field(default_factory=list)
    """Indices of the waypoints reached so far."""

    @property
    def finished(self) -> bool:
        """True when every waypoint has been reached."""
        return self.index >= len(self.waypoints)

    def step(self, x: float, y: float, yaw: float) -> Command:
        """Command for the rover at (x, y) facing `yaw` (odom frame, metres / radians)."""
        if self.path_start is None:
            self.path_start = (x, y)
        while not self.finished:
            tx, ty = self.waypoints[self.index]
            if math.hypot(tx - x, ty - y) > self.tolerance:
                break
            self.reached.append(self.index)
            self.path_start = (tx, ty)
            self.index += 1
        if self.finished:
            return Command(done=True)

        tx, ty = self.waypoints[self.index]
        distance = math.hypot(tx - x, ty - y)
        aim_x, aim_y = self._aim_point(x, y, tx, ty)
        error = wrap_angle(math.atan2(aim_y - y, aim_x - x) - yaw)
        angular = max(-self.max_turn, min(self.max_turn, self.k_heading * error))
        if abs(error) > math.radians(self.turn_in_place_deg):
            linear = 0.0
        else:
            linear = self.max_speed * math.cos(error)
            linear = min(linear, self._approach_speed(distance))
        return Command(linear=linear, angular=angular)


    def _corner_speed(self) -> float:
        """Speed to carry through the current waypoint: 0 at the last one, else lower the sharper the next turn."""
        if self.index >= len(self.waypoints) - 1:
            return 0.0
        (ax, ay), (bx, by), (cx, cy) = self.path_start, self.waypoints[self.index], self.waypoints[self.index + 1]
        turn = abs(wrap_angle(math.atan2(cy - by, cx - bx) - math.atan2(by - ay, bx - ax)))
        return max(self.min_corner_speed, self.max_speed * math.cos(min(turn, math.pi / 2))) if self.max_speed > self.min_corner_speed else self.max_speed

    def _approach_speed(self, distance: float) -> float:
        """Fastest speed from which the rover can still brake to the corner speed over `distance` metres."""
        v_corner = self._corner_speed()
        v = math.sqrt(v_corner ** 2 + 2.0 * self.corner_decel * max(0.0, distance - self.tolerance))
        if self.index == len(self.waypoints) - 1:   # last waypoint: also the gentle linear ramp, so it stops on the point
            v = min(v, self.max_speed * distance / self.slowdown_radius)
        return v

    def _aim_point(self, x: float, y: float, tx: float, ty: float) -> tuple[float, float]:
        """Point to steer at: `lookahead` m past the rover's projection on the segment path_start -> (tx, ty), at most the waypoint."""
        sx, sy = self.path_start
        dx, dy = tx - sx, ty - sy
        length = math.hypot(dx, dy)
        if self.lookahead <= 0 or length < 1e-6:
            return tx, ty
        along = ((x - sx) * dx + (y - sy) * dy) / length          # distance of the projection from the segment start
        along = min(length, max(0.0, along) + self.lookahead)
        return sx + dx / length * along, sy + dy / length * along


MISSION_COMMANDS = ("stop", "pause", "resume", "speed")
"""Words accepted on /mission/command ("speed" takes a value in m/s, e.g. "speed 1.5")."""


def parse_command(text: str) -> tuple[str, float | None]:
    """'/mission/command' text -> (verb, value). Raises ValueError for anything not in MISSION_COMMANDS.

    'stop' / 'pause' / 'resume' take no value; 'speed <m/s>' needs a positive number.
    """
    words = text.strip().lower().split()
    if not words or words[0] not in MISSION_COMMANDS:
        raise ValueError(f"unknown mission command {text!r}; expected one of {', '.join(MISSION_COMMANDS)}")
    verb = words[0]
    if verb == "speed":
        if len(words) != 2:
            raise ValueError("speed needs one value in m/s, e.g. 'speed 1.5'")
        value = float(words[1])
        if not math.isfinite(value) or value <= 0:
            raise ValueError("speed must be a positive number of m/s")
        return verb, value
    if len(words) != 1:
        raise ValueError(f"'{verb}' takes no value")
    return verb, None


def parse_waypoints(flat: list[float]) -> list[tuple[float, float]]:
    """[x1, y1, x2, y2, ...] -> [(x1, y1), (x2, y2), ...] (ROS parameters cannot hold nested lists)."""
    if len(flat) % 2 != 0 or not flat:
        raise ValueError("waypoints must be a non-empty flat list of x, y pairs, e.g. [5.0, 0.0, 5.0, 5.0]")
    return [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat), 2)]
