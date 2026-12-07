"""ROS 2 node: OSU's drive and arm commands as one set, for the Unity simulation.

OSU sends drive and arm on separate topics; this node accepts them as the rover does and applies whichever part
arrives, leaving the other untouched (see arm_pose_logic.CommandSet).
Inputs   /set_joint_angles                       std_msgs/Float32MultiArray  six arm angles in rad (OSU order); checked, then
                                                                              sent to Unity as /arm/joint_target (the arm holds it)
         /command_control/ground_station_drive,
         /command_control/iris_drive             rover2_control_interface/DriveCommandMessage  when a controller is present the
                                                                              twist goes out as /cmd_vel (needs rover2_control_interface)
         /arm/command                            std_msgs/String             a pose name: stow, home, pickup, arm_board
         /arm/stow, /arm/home, /arm/pickup, /arm/arm_board  std_srvs/Trigger  for a mission manager, a Nav2 behaviour tree or the shell
         Nav2 goals                              stow_on_nav_goal:=true stows the arm whenever Nav2 starts a navigation goal
Outputs  /arm/joint_target (Float32MultiArray), /cmd_vel (Twist fractions, only from DriveCommandMessage)
The drive path itself (/cmd_vel -> joy_to_drive_sim -> /drive_controller/cmd_vel) is unchanged.
Parameters stow_on_nav_goal (default false).

Simulation only: on the real rover the same poses are MoveIt named targets and set_joint_angles goes to joint_position_control.
"""

from __future__ import annotations

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Trigger

from .arm_pose_logic import (ARM_JOINT_TARGET_TOPIC, NAV2_STATUS_TOPICS, POSES, PRESETS_RAD, SET_JOINT_ANGLES_TOPIC,
                             CommandSet, NavGoalWatcher, drive_from_command, normalize_pose, validate_joint_angles)

try:
    from rover2_control_interface.msg import DriveCommandMessage
except ImportError:   # OSU's message package is not built: the arm part works, DriveCommandMessage is ignored
    DriveCommandMessage = None


class OsuCommandHandler(Node):
    """Applies OSU's arm and drive commands independently and tracks them as one CommandSet."""

    def __init__(self) -> None:
        """Create the publishers, subscriptions, services and (optionally) the Nav2 goal watchers."""
        super().__init__("osu_command_handler")
        stow_on_goal = self.declare_parameter("stow_on_nav_goal", False).value
        self.commands = CommandSet()
        """Latest drive and arm commands."""
        self.target_pub = self.create_publisher(Float32MultiArray, ARM_JOINT_TARGET_TOPIC, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Float32MultiArray, SET_JOINT_ANGLES_TOPIC, self.on_set_joint_angles, 10)
        self.create_subscription(String, "/arm/command", self.on_command, 10)
        for pose in POSES:
            self.create_service(Trigger, f"/arm/{pose}", lambda req, res, p=pose: self.on_service(p, res))
        if DriveCommandMessage is not None:
            for topic in ("/command_control/ground_station_drive", "/command_control/iris_drive"):
                self.create_subscription(DriveCommandMessage, topic, self.on_drive_command, 10)
        else:
            self.get_logger().warn("rover2_control_interface is not installed: DriveCommandMessage inputs are disabled "
                                   "(/cmd_vel and the arm commands still work)")
        self.watchers = {}
        """One NavGoalWatcher per Nav2 status topic."""
        if stow_on_goal:
            for status_topic in NAV2_STATUS_TOPICS:
                self.watchers[status_topic] = NavGoalWatcher()
                self.create_subscription(GoalStatusArray, status_topic,
                                         lambda msg, t=status_topic: self.on_nav_status(t, msg), 10)
        self.get_logger().info(f"osu_command_handler ready (stow_on_nav_goal={stow_on_goal})")

    def now(self) -> float:
        """Current time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def move_arm(self, angles: tuple[float, ...], label: str) -> None:
        """Remember the arm target and send it to Unity; drive is not touched."""
        self.commands.set_arm(angles, self.now())
        self.target_pub.publish(Float32MultiArray(data=[float(a) for a in angles]))
        self.get_logger().info(f"arm -> {label}")

    def on_set_joint_angles(self, msg: Float32MultiArray) -> None:
        """/set_joint_angles: six angles in radians, as OSU's groundstation and iris_controller send them."""
        try:
            angles = validate_joint_angles(msg.data)
        except ValueError as e:
            self.get_logger().warn(f"{SET_JOINT_ANGLES_TOPIC} rejected: {e}")
            return
        self.move_arm(angles, "joint angles " + ", ".join(f"{a:.3f}" for a in angles))

    def on_service(self, pose: str, response: Trigger.Response) -> Trigger.Response:
        """/arm/<pose> services."""
        self.move_arm(PRESETS_RAD[pose], pose)
        response.success, response.message = True, f"arm commanded to {pose}"
        return response

    def on_command(self, msg: String) -> None:
        """/arm/command: a pose name."""
        pose = normalize_pose(msg.data)
        if pose is None:
            self.get_logger().warn(f"/arm/command: unknown pose '{msg.data}' (use {', '.join(POSES)})")
            return
        self.move_arm(PRESETS_RAD[pose], pose)

    def on_drive_command(self, msg) -> None:
        """OSU DriveCommandMessage: forward the twist as /cmd_vel fractions while a controller is present; the arm is not touched."""
        drive = drive_from_command(msg.controller_present, msg.ignore_drive_control,
                                   msg.drive_twist.linear.x, msg.drive_twist.angular.z)
        if drive is None:
            return
        self.commands.set_drive(*drive, self.now())
        twist = Twist()
        twist.linear.x, twist.angular.z = drive
        self.cmd_vel_pub.publish(twist)

    def on_nav_status(self, topic: str, msg: GoalStatusArray) -> None:
        """A Nav2 action status arrived: stow the arm once per new executing goal."""
        statuses = [(bytes(s.goal_info.goal_id.uuid), s.status) for s in msg.status_list]
        if self.watchers[topic].new_goal(statuses):
            self.get_logger().info(f"Nav2 goal started ({topic}): stowing the arm")
            self.move_arm(PRESETS_RAD["stow"], "stow")


def main(args=None) -> None:
    """Run the node until Ctrl+C."""
    rclpy.init(args=args)
    node = OsuCommandHandler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
