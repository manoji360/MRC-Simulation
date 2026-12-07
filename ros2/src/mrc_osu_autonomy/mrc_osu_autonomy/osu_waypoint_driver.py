"""ROS 2 node: drive the OSU rover through waypoints using the real rover's drive interface.

Subscribes  odom_topic (default /drive_controller/odom)  nav_msgs/Odometry   diff_drive_controller wheel odometry
                                                                             (/odometry/local = the EKF output Nav2 uses)
Publishes   /cmd_vel               geometry_msgs/Twist   -1..1 fractions, like the ground station; OSU's joy_to_drive
                                                         (or joy_to_drive_sim) turns them into m/s for the drive controller
            /waypoint_demo/status  std_msgs/String       "waiting", "idle", "running 2/4", "paused 2/4", "stopped", "done ..."
            /mission/route         geometry_msgs/PoseArray  active route (for Unity's mission panel)
Missions    /mission/waypoints (PoseArray, odom frame) and /mission/command ("stop", "pause", "resume", "speed <m/s>"),
            e.g. from Unity's mission panel (M key); see mrc_waypoint_demo's waypoint_follower.

The algorithm is mrc_waypoint_demo's WaypointController: turn rate proportional to the heading error, forward
speed max_speed * cos(error) (turn on the spot above turn_in_place_deg), slow down near the last waypoint. Speeds are
worked out in m/s and rad/s, then converted to fractions with to_fraction().

Parameters: those of mrc_waypoint_demo's waypoint_follower (waypoints, max_speed, max_turn, k_heading, tolerance,
slowdown_radius, rate_hz, log_csv, odom_topic) plus linear_vel_scalar / angular_vel_scalar, which must match
joy_to_drive's parameters of the same name (default 1.0).
"""

from __future__ import annotations

from geometry_msgs.msg import Twist
from mrc_waypoint_demo.waypoint_follower import WaypointFollower, main as run_node

from .osu_interface import DRIVE_CONTROLLER_ODOM_TOPIC, MAX_ANGULAR_VEL, MAX_LINEAR_VEL, to_fraction


class OsuWaypointDriver(WaypointFollower):
    """waypoint_follower that publishes OSU-style /cmd_vel fractions and reads the drive controller's odometry."""
    def __init__(self) -> None:
        """Set up the waypoint follower, then read joy_to_drive's scalars and warn about unreachable speeds."""
        super().__init__(node_name="osu_waypoint_driver", default_odom_topic=DRIVE_CONTROLLER_ODOM_TOPIC)
        self.linear_vel_scalar = self.declare_parameter("linear_vel_scalar", 1.0).value
        self.angular_vel_scalar = self.declare_parameter("angular_vel_scalar", 1.0).value
        to_fraction(0.0, 0.0, self.linear_vel_scalar, self.angular_vel_scalar)   # validates the scalars
        top_linear = MAX_LINEAR_VEL * self.linear_vel_scalar
        top_angular = MAX_ANGULAR_VEL * self.angular_vel_scalar
        if self.gains["max_speed"] > top_linear or self.gains["max_turn"] > top_angular:
            self.get_logger().warn(f"max_speed/max_turn exceed the rover's {top_linear:g} m/s / {top_angular:g} rad/s; "
                                   "commands will be clamped to full speed")

    def to_twist(self, linear: float, angular: float) -> Twist:
        """/cmd_vel as the -1..1 fractions OSU's joy_to_drive expects."""
        twist = Twist()
        twist.linear.x, twist.angular.z = to_fraction(linear, angular, self.linear_vel_scalar, self.angular_vel_scalar)
        return twist


def main(args=None) -> None:
    """Run the node until Ctrl+C; a zero /cmd_vel on exit stops the rover."""
    run_node(args, node_class=OsuWaypointDriver)


if __name__ == "__main__":
    main()
