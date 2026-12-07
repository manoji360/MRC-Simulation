"""ROS 2 node: the localisation OSU's Nav2 expects, from the simulator's odometry.

On the rover, robot_localization's EKF turns wheel odometry, IMU and GPS into /odometry/local and the odom -> base TF.
The simulator's odometry is ground truth, so this node passes it through instead.

Subscribes  /drive_controller/odom   nav_msgs/Odometry  from Unity (stamped with Unity's clock, so it is re-stamped here)
Publishes   /odometry/local          nav_msgs/Odometry  frame odom   (Nav2's odom_topic)
            /odometry/global         nav_msgs/Odometry  frame map    (identical pose: map and odom coincide)
            TF  odom -> rover_base_origin (from the odometry), static map -> odom (identity)

Perfect odometry: no wheel slip drift, noise or GPS error (docs/assumed-data.md).
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .osu_interface import BASE_FRAME, DRIVE_CONTROLLER_ODOM_TOPIC


class SimLocalization(Node):
    """Odometry in, /odometry/local, /odometry/global and TF out."""

    def __init__(self) -> None:
        """Create the publishers, the TF broadcasters and the odometry subscription; publish map -> odom."""
        super().__init__("sim_localization")
        topic = self.declare_parameter("odom_topic", DRIVE_CONTROLLER_ODOM_TOPIC).value
        self.local_pub = self.create_publisher(Odometry, "/odometry/local", 10)
        self.global_pub = self.create_publisher(Odometry, "/odometry/global", 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.create_subscription(Odometry, topic, self.on_odom, 10)
        map_to_odom = TransformStamped()
        map_to_odom.header.stamp = self.get_clock().now().to_msg()
        map_to_odom.header.frame_id, map_to_odom.child_frame_id = "map", "odom"
        map_to_odom.transform.rotation.w = 1.0
        self.static_tf.sendTransform(map_to_odom)
        self.get_logger().info(f"{topic} -> /odometry/local, /odometry/global, TF map->odom->{BASE_FRAME}")

    def on_odom(self, msg: Odometry) -> None:
        """Re-stamp with ROS time and publish both odometries and the odom -> base TF."""
        stamp = self.get_clock().now().to_msg()
        msg.header.stamp = stamp
        msg.header.frame_id, msg.child_frame_id = "odom", BASE_FRAME
        self.local_pub.publish(msg)
        global_msg = Odometry()
        global_msg.header.stamp, global_msg.header.frame_id = stamp, "map"
        global_msg.child_frame_id, global_msg.pose, global_msg.twist = BASE_FRAME, msg.pose, msg.twist
        self.global_pub.publish(global_msg)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, "odom", BASE_FRAME
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
        t.transform.rotation = q
        self.tf.sendTransform(t)


def main(args=None) -> None:
    """Run the node until Ctrl+C."""
    rclpy.init(args=args)
    node = SimLocalization()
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
