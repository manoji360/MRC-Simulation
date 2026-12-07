"""OSU command-set tests without ROS: pose names, joint-angle checks, drive/arm independence, Nav2 new-goal detection."""

import math
import sys
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SRC / "mrc_osu_autonomy"))
from mrc_osu_autonomy.arm_pose_logic import (  # noqa: E402
    ARM_JOINTS, DRIVE_WATCHDOG_S, PRESETS_RAD, STATUS_EXECUTING, CommandSet, NavGoalWatcher,
    drive_from_command, normalize_pose, validate_joint_angles,
)

ACCEPTED, SUCCEEDED = 1, 4


def test_normalize_pose_accepts_known_names_and_aliases():
    """Case and spaces are ignored; OSU's names (straight, board) map to ours; unknown names and empty input give None."""
    assert normalize_pose(" Stow ") == "stow"
    assert normalize_pose("HOME") == "home"
    assert normalize_pose("straight") == "home"
    assert normalize_pose("board") == "arm_board"
    assert normalize_pose("fold") is None
    assert normalize_pose("") is None


def test_stow_matches_osu_iris_and_srdf():
    """The stow preset is the retract pose (rover.srdf / iris_controller STOWED): base 10, shoulder 70, elbow -150, wrist -10 deg."""
    degrees = [round(math.degrees(a), 1) for a in PRESETS_RAD["stow"]]
    assert degrees == [10.0, 70.0, -150.0, 0.0, -10.0, 0.0]
    assert len(ARM_JOINTS) == 6 and all(len(p) == 6 for p in PRESETS_RAD.values())


def test_validate_joint_angles_checks_length_and_values():
    """Six finite angles pass; the wrong length or NaN/inf is rejected."""
    assert validate_joint_angles([0, 0.1, 0.2, 0.3, 0.4, 0.5]) == (0.0, 0.1, 0.2, 0.3, 0.4, 0.5)
    for bad in ([0.0] * 5, [0.0] * 7, [0.0, 0.0, math.nan, 0.0, 0.0, 0.0], [math.inf] + [0.0] * 5):
        with pytest.raises(ValueError):
            validate_joint_angles(bad)


def test_validate_joint_angles_honours_limits():
    """A value outside the given joint limits is rejected; inside is fine."""
    limits = {ARM_JOINTS[1]: (-1.0, 1.0)}
    assert validate_joint_angles([0, 0.9, 0, 0, 0, 0], limits)[1] == 0.9
    with pytest.raises(ValueError):
        validate_joint_angles([0, 1.2, 0, 0, 0, 0], limits)


def test_drive_command_counts_only_with_a_controller():
    """Like joy_to_drive: needs controller_present and not ignore_drive_control."""
    assert drive_from_command(True, False, 0.4, -0.2) == (0.4, -0.2)
    assert drive_from_command(False, False, 0.4, -0.2) is None
    assert drive_from_command(True, True, 0.4, -0.2) is None


def test_drive_only_update_leaves_the_arm_alone():
    """A drive command does not change the arm target or its timestamp."""
    c = CommandSet()
    c.set_arm(PRESETS_RAD["stow"], now=1.0)
    c.set_drive(0.5, 0.1, now=2.0)
    assert c.arm == PRESETS_RAD["stow"] and c.arm_time == 1.0
    assert c.drive_output(2.5) == (0.5, 0.1)


def test_arm_only_update_leaves_the_drive_alone():
    """An arm command does not change the drive command or its watchdog."""
    c = CommandSet()
    c.set_drive(0.5, 0.1, now=1.0)
    c.set_arm(PRESETS_RAD["pickup"], now=2.0)
    assert c.drive == (0.5, 0.1) and c.drive_time == 1.0
    assert c.drive_output(2.0) == (0.5, 0.1)


def test_drive_watchdog_zeroes_drive_but_the_arm_holds():
    """After DRIVE_WATCHDOG_S without a drive command the drive output is zero; the arm target stays."""
    c = CommandSet()
    c.set_drive(0.5, 0.1, now=0.0)
    c.set_arm(PRESETS_RAD["stow"], now=0.0)
    assert c.drive_output(DRIVE_WATCHDOG_S - 0.01) == (0.5, 0.1)
    assert c.drive_output(DRIVE_WATCHDOG_S + 0.01) == (0.0, 0.0)
    assert c.arm == PRESETS_RAD["stow"]


def test_watcher_fires_once_per_executing_goal():
    """A goal triggers when it starts executing, not while accepted or on repeated status messages."""
    w = NavGoalWatcher()
    assert not w.new_goal([])
    assert not w.new_goal([(b"a", ACCEPTED)])
    assert w.new_goal([(b"a", STATUS_EXECUTING)])
    assert not w.new_goal([(b"a", STATUS_EXECUTING)])
    assert not w.new_goal([(b"a", SUCCEEDED)])


def test_watcher_fires_again_for_the_next_goal():
    """A second goal after the first finished triggers again, even while the old one is still listed."""
    w = NavGoalWatcher()
    assert w.new_goal([(b"a", STATUS_EXECUTING)])
    assert w.new_goal([(b"a", SUCCEEDED), (b"b", STATUS_EXECUTING)])
    assert not w.new_goal([(b"b", STATUS_EXECUTING)])
