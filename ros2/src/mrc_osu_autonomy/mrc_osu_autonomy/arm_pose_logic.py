"""OSU drive + arm command logic, free of ROS so it can be unit-tested anywhere.

OSU's rover takes its commands on separate topics (Rover_2026_2027):
  drive  /cmd_vel (Twist, -1..1 fractions) or DriveCommandMessage on command_control/{ground_station,iris}_drive
  arm    set_joint_angles (Float32MultiArray: six joint angles in radians, order ARM_JOINTS)
`CommandSet` treats the two as one logical set: a command for one part never changes the other.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

ARM_JOINTS = ("rover_arm_base_joint", "rover_arm_shoulder_joint", "rover_arm_elbow_pitch_joint",
              "rover_arm_elbow_roll_joint", "rover_arm_wrist_pitch_joint", "rover_arm_wrist_roll_joint")
"""Joint order of OSU's set_joint_angles and /joint_states."""
PRESETS_RAD = {
    "stow": (0.17453, 1.22173, -2.61799, 0.0, -0.17453, 0.0),
    "home": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    "pickup": (0.0, -0.698132, -1.65806, 0.0, -0.785398, 0.0),
    "arm_board": (0.0, -0.34, -1.98968, 0.0, 0.785398, 0.0),
}
"""Named arm poses in radians. stow = retract (rover.srdf 'stow', iris_controller STOWED); home = every joint 0 (iris STRAIGHT);
pickup and arm_board are iris_controller's PICKUP and ARM_BOARD."""
POSES = tuple(PRESETS_RAD)
"""The pose names the handler accepts."""
ALIASES = {"straight": "home", "stowed": "stow", "board": "arm_board"}
"""Other names for the same poses."""
SET_JOINT_ANGLES_TOPIC = "/set_joint_angles"
"""OSU's arm command topic (Float32MultiArray)."""
ARM_JOINT_TARGET_TOPIC = "/arm/joint_target"
"""Topic Unity listens on for validated joint angles (same type as set_joint_angles)."""
NAV2_STATUS_TOPICS = ("/navigate_to_pose/_action/status", "/navigate_through_poses/_action/status",
                      "/follow_waypoints/_action/status")
"""Nav2 action status topics (action_msgs/GoalStatusArray) that show when a navigation goal is running."""
STATUS_EXECUTING = 2
"""action_msgs/GoalStatus.STATUS_EXECUTING."""
DRIVE_WATCHDOG_S = 2.0
"""joy_to_drive zeroes the drive command after this long without input (s)."""


def normalize_pose(name: str) -> str | None:
    """The canonical pose name for a command ("Stow " -> "stow", "straight" -> "home"), or None if it is not a known pose."""
    cleaned = ALIASES.get((name or "").strip().lower(), (name or "").strip().lower())
    return cleaned if cleaned in PRESETS_RAD else None


def validate_joint_angles(data, limits: dict[str, tuple[float, float]] | None = None) -> tuple[float, ...]:
    """`data` as six finite angles (rad). Raises ValueError for the wrong length, NaN/inf, or a value outside `limits`
    (joint name -> (lower, upper) in radians, optional)."""
    angles = tuple(float(a) for a in data)
    if len(angles) != len(ARM_JOINTS):
        raise ValueError(f"set_joint_angles needs {len(ARM_JOINTS)} angles ({', '.join(ARM_JOINTS)}), got {len(angles)}")
    if not all(math.isfinite(a) for a in angles):
        raise ValueError("set_joint_angles contains a NaN or infinite angle")
    for joint, angle in zip(ARM_JOINTS, angles):
        lo, hi = (limits or {}).get(joint, (-math.inf, math.inf))
        if not lo - 1e-6 <= angle <= hi + 1e-6:
            raise ValueError(f"{joint} angle {angle:.3f} rad is outside its limits [{lo:.3f}, {hi:.3f}]")
    return angles


def drive_from_command(controller_present: bool, ignore_drive_control: bool,
                       linear: float, angular: float) -> tuple[float, float] | None:
    """(linear, angular) fractions from an OSU DriveCommandMessage, or None when it must be ignored.

    Like joy_to_drive: a command only counts while a controller is present; ignore_drive_control means "no drive input".
    """
    if ignore_drive_control or not controller_present:
        return None
    return float(linear), float(angular)


@dataclass
class CommandSet:
    """The latest drive and arm commands, each kept independently.

    drive: (linear, angular) fractions, zeroed DRIVE_WATCHDOG_S after the last drive command (like joy_to_drive).
    arm: six joint angles (rad), held until the next arm command (like MoveIt, the arm stays where it was sent).
    """
    drive: tuple[float, float] = (0.0, 0.0)
    """Latest drive command (fractions)."""
    drive_time: float = float("-inf")
    """Time (s) of the latest drive command."""
    arm: tuple[float, ...] | None = None
    """Latest arm target (rad), None before the first arm command."""
    arm_time: float = float("-inf")
    """Time (s) of the latest arm command."""

    def set_drive(self, linear: float, angular: float, now: float) -> None:
        """A drive command arrived; the arm part is not touched."""
        self.drive, self.drive_time = (float(linear), float(angular)), now

    def set_arm(self, angles: tuple[float, ...], now: float) -> None:
        """An arm command arrived; the drive part is not touched."""
        self.arm, self.arm_time = tuple(angles), now

    def drive_output(self, now: float) -> tuple[float, float]:
        """The drive command in force at `now` (zero once the watchdog has expired)."""
        return self.drive if now < self.drive_time + DRIVE_WATCHDOG_S else (0.0, 0.0)


class NavGoalWatcher:
    """Tells when Nav2 starts a new navigation goal, from its action status messages.

    Feed it each GoalStatusArray as a list of (goal_id, status) pairs; `new_goal` is True the first time a goal
    id is seen executing, so the arm is stowed once per goal rather than on every status message.
    """

    def __init__(self) -> None:
        """Start with no goals seen."""
        self.seen: set[bytes] = set()
        """Goal ids already reported as started."""

    def new_goal(self, statuses: list[tuple[bytes, int]]) -> bool:
        """True if any (goal_id, status) is an executing goal not seen before; forgets ids that left the list."""
        ids = {goal_id for goal_id, _ in statuses}
        self.seen &= ids   # drop finished goals so the set stays small
        fresh = {goal_id for goal_id, status in statuses if status == STATUS_EXECUTING} - self.seen
        self.seen |= fresh
        return bool(fresh)
