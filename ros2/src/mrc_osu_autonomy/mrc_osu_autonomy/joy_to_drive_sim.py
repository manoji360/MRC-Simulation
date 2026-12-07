"""ROS 2 node: simulation stand-in for OSU's rover2_control/joy_to_drive.py (its /cmd_vel path only).

Subscribes  /cmd_vel                   geometry_msgs/Twist         -1..1 fractions (ground station, autonomy)
Publishes   /drive_controller/cmd_vel  geometry_msgs/TwistStamped  m/s and rad/s, frame_id rover_base_origin, every 0.03 s

Same scaling (3.7 m/s, 4 rad/s, times the scalars), rate, 2 s watchdog and frame as the original. The
iris (DriveCommandMessage) and /joy inputs are left out so no OSU message packages are needed.
On the real rover, run OSU's joy_to_drive instead (osu_autonomy.launch.py sim:=false).

Parameters: linear_vel_scalar 1.0, angular_vel_scalar 1.0
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node

from .osu_interface import BASE_FRAME, CMD_VEL_TOPIC, DRIVE_CONTROLLER_CMD_TOPIC, PERIOD_S, JoyToDrive


class JoyToDriveSim(Node):
    """/cmd_vel fractions in, /drive_controller/cmd_vel m/s out (see the module docstring)."""
    def __init__(self) -> None:
        """Read the scalars, create the publisher, the /cmd_vel subscription and the 0.03 s timer."""
        super().__init__("joy_to_drive")
        self.drive = JoyToDrive(
            linear_vel_scalar=self.declare_parameter("linear_vel_scalar", 1.0).value,
            angular_vel_scalar=self.declare_parameter("angular_vel_scalar", 1.0).value)
        self.wheel_pub = self.create_publisher(TwistStamped, DRIVE_CONTROLLER_CMD_TOPIC, 1)
        self.create_subscription(Twist, CMD_VEL_TOPIC, self.on_cmd_vel, 10)
        self.create_timer(PERIOD_S, self.on_timer)
        self.get_logger().info(f"{CMD_VEL_TOPIC} (fraction) -> {DRIVE_CONTROLLER_CMD_TOPIC} (m/s), sim stand-in for joy_to_drive")

    def now(self) -> float:
        """ROS time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd_vel(self, msg: Twist) -> None:
        """Store the fractions and refresh the watchdog."""
        self.drive.command(msg.linear.x, msg.angular.z, self.now())

    def on_timer(self) -> None:
        """Publish the current command in m/s (zero after the watchdog)."""
        linear, angular = self.drive.output(self.now())
        out = TwistStamped()
        out.header.frame_id = BASE_FRAME
        out.header.stamp = self.get_clock().now().to_msg()
        out.twist.linear.x, out.twist.angular.z = float(linear), float(angular)
        self.wheel_pub.publish(out)


def main(args=None) -> None:
    """Run the node until Ctrl+C."""
    rclpy.init(args=args)
    node = JoyToDriveSim()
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
