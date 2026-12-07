"""OSU rover drive interface, free of ROS so it can be unit-tested anywhere.

The real rover (OSURoboticsClub/Rover_2026_2027, software/ros_packages/rover2_control) is driven like this:

  /cmd_vel  geometry_msgs/Twist        linear.x, angular.z as a -1..1 FRACTION of top speed
     -> joy_to_drive.py                 every 0.03 s: fraction * MAX_LINEAR_VEL / MAX_ANGULAR_VEL (times the
                                        linear_vel_scalar / angular_vel_scalar parameters); zero after 2 s without input
  /drive_controller/cmd_vel  geometry_msgs/TwistStamped  m/s and rad/s, frame_id rover_base_origin
     -> diff_drive_controller           config/rover_drive.yaml: 30 Hz, 2 m/s^2 and 2 rad/s^2 limits -> ODrives
  /drive_controller/odom  nav_msgs/Odometry  wheel odometry (odom -> rover_base_origin)

`to_fraction` is what an autonomy node does before publishing /cmd_vel; `JoyToDrive` is joy_to_drive's maths.
"""

from __future__ import annotations

from dataclasses import dataclass

MAX_LINEAR_VEL = 3.7
"""joy_to_drive.py MAX_LINEAR_VEL (m/s): /cmd_vel linear.x = 1.0 means this speed."""
MAX_ANGULAR_VEL = 4.0
"""joy_to_drive.py MAX_ANGULAR_VEL (rad/s): /cmd_vel angular.z = 1.0 means this turn rate (+ = left)."""
WATCHDOG_S = 2.0
"""joy_to_drive.py: the command is zeroed when no /cmd_vel arrived for this long (s)."""
PERIOD_S = 0.03
"""joy_to_drive.py timer period (s): it republishes the command at ~33 Hz, input or not."""
BASE_FRAME = "rover_base_origin"
"""frame_id joy_to_drive puts on /drive_controller/cmd_vel (base_frame_id in rover_drive.yaml)."""

CMD_VEL_TOPIC = "/cmd_vel"
"""Fractional drive command topic (ground station, Nav2, autonomy)."""
DRIVE_CONTROLLER_CMD_TOPIC = "/drive_controller/cmd_vel"
"""diff_drive_controller's input (TwistStamped, m/s)."""
DRIVE_CONTROLLER_ODOM_TOPIC = "/drive_controller/odom"
"""diff_drive_controller's wheel odometry."""


def _clamp(value: float, limit: float = 1.0) -> float:
    """`value` limited to [-limit, limit]."""
    return max(-limit, min(limit, value))


def to_fraction(linear_mps: float, angular_radps: float,
                linear_vel_scalar: float = 1.0, angular_vel_scalar: float = 1.0) -> tuple[float, float]:
    """(m/s, rad/s) -> the -1..1 /cmd_vel fractions joy_to_drive turns back into exactly that speed.

    The scalars must match joy_to_drive's `linear_vel_scalar` / `angular_vel_scalar` parameters (default 1.0).
    Requests faster than the rover's top speed are clamped to +/-1.
    """
    if linear_vel_scalar <= 0 or angular_vel_scalar <= 0:
        raise ValueError("linear_vel_scalar and angular_vel_scalar must be > 0")
    return (_clamp(linear_mps / (MAX_LINEAR_VEL * linear_vel_scalar)),
            _clamp(angular_radps / (MAX_ANGULAR_VEL * angular_vel_scalar)))


@dataclass
class JoyToDrive:
    """joy_to_drive.py's /cmd_vel path: store the latest fraction, scale it to m/s, zero it after WATCHDOG_S.

    Like the original, the fraction is not clamped here (the diff_drive_controller limits it to 4 m/s, 4 rad/s).
    """
    linear_vel_scalar: float = 1.0
    """joy_to_drive parameter: 0-1 scalar on MAX_LINEAR_VEL."""
    angular_vel_scalar: float = 1.0
    """joy_to_drive parameter: 0-1 scalar on MAX_ANGULAR_VEL."""
    linear: float = 0.0
    """Latest linear fraction from /cmd_vel."""
    angular: float = 0.0
    """Latest angular fraction from /cmd_vel."""
    last_message_time: float = float("-inf")
    """Time (s) of the latest /cmd_vel."""

    def command(self, linear_fraction: float, angular_fraction: float, now: float) -> None:
        """A /cmd_vel message arrived at time `now` (s)."""
        self.linear, self.angular, self.last_message_time = linear_fraction, angular_fraction, now

    def output(self, now: float) -> tuple[float, float]:
        """(m/s, rad/s) published on /drive_controller/cmd_vel at time `now` (zero once the watchdog expired)."""
        if now >= self.last_message_time + WATCHDOG_S:
            self.linear = self.angular = 0.0
        return (self.linear * MAX_LINEAR_VEL * self.linear_vel_scalar,
                self.angular * MAX_ANGULAR_VEL * self.angular_vel_scalar)
