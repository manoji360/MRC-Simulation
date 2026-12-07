"""ROS 2 node: drive the (simulated) rover through a list of waypoints, and take new missions while running.

Subscribes  /odom                  nav_msgs/Odometry        rover pose, published by Unity (RosRoverBridge)
            /mission/waypoints     geometry_msgs/PoseArray  new route (x, y of each pose, odom frame); replaces the
                                                            current one and starts at once. Empty array = stop.
            /mission/command       std_msgs/String          "stop", "pause", "resume", "speed <m/s>"
Publishes   /cmd_vel               geometry_msgs/Twist      forward speed (m/s) and turn rate (rad/s)
            /waypoint_demo/status  std_msgs/String          "waiting", "idle", "running 2/4", "paused 2/4",
                                                            "stopped", "done ..." (Unity's HUD/test read it)
            /mission/route         geometry_msgs/PoseArray  the active route (empty when none), every second,
                                                            so a UI that connects later can still draw it

/cmd_vel is sent continuously while a route is running or paused (paused = zeros, holding position). After a
route finishes or is stopped, zeros are sent for STOP_HOLD_S, then /cmd_vel goes quiet so other drivers (the
ground station, the keyboard) are not overridden; the rover's watchdog keeps it stopped.

Parameters (ros2 run ... --ros-args -p name:=value):
  waypoints        [5.0, 0.0, 5.0, 5.0, 0.0, 5.0, 0.0, 0.0]   flat x, y list in the odom frame (start = 0, 0)
  autostart true   (drive `waypoints` at start; false = wait idle for a mission)
  max_speed 1.0    max_turn 1.0    k_heading 1.5    tolerance 0.3    slowdown_radius 1.5
  rate_hz 20.0     log_csv ""  (path; empty = no CSV)     odom_topic "/odom"
Subclasses can change the node name, the default odom topic and how a Command becomes a Twist (`to_twist`);
mrc_osu_autonomy's osu_waypoint_driver does this to speak the real OSU rover's interface.
"""

from __future__ import annotations

import csv
import signal
import time

import rclpy
from geometry_msgs.msg import Pose, PoseArray, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from .controller import WaypointController, parse_command, parse_waypoints, yaw_from_quaternion

DEFAULT_SQUARE = [5.0, 0.0, 5.0, 5.0, 0.0, 5.0, 0.0, 0.0]
"""Default route: a 5 m square from the start point, as a flat [x1, y1, x2, y2, ...] list."""
STOP_HOLD_S = 1.0
"""Seconds of zero /cmd_vel after a route ends or is stopped, before going quiet."""
MAX_SPEED_LIMIT = 4.0
"""Upper bound (m/s) for 'speed' commands; the rover's own limit (3.7 m/s) is applied further down the chain."""
WAYPOINTS_TOPIC, COMMAND_TOPIC, ROUTE_TOPIC = "/mission/waypoints", "/mission/command", "/mission/route"
"""Mission interface topics (used by Unity's MissionPanel)."""


class WaypointFollower(Node):
    """ROS 2 node: odometry and missions in, /cmd_vel, status and the active route out (see the module docstring)."""
    def __init__(self, node_name: str = "waypoint_follower", default_odom_topic: str = "/odom") -> None:
        """Read parameters, create publishers, subscriptions and timers; start the parameter route if autostart."""
        super().__init__(node_name)
        p = {name: self.declare_parameter(name, default).value for name, default in [
            ("waypoints", DEFAULT_SQUARE), ("autostart", True), ("max_speed", 1.0), ("max_turn", 1.0),
            ("k_heading", 2.0), ("tolerance", 0.3), ("slowdown_radius", 1.5),
            ("lookahead", 1.0), ("turn_in_place_deg", 25.0), ("corner_decel", 0.8), ("rate_hz", 20.0), ("log_csv", ""),
            ("odom_topic", default_odom_topic),
        ]}
        self.gains = {name: p[name] for name in ("max_speed", "max_turn", "k_heading", "tolerance", "slowdown_radius",
                                                      "lookahead", "turn_in_place_deg", "corner_decel")}
        """Controller settings applied to every new route ('speed' commands change max_speed)."""

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.status_pub = self.create_publisher(String, "/waypoint_demo/status", 10)
        self.route_pub = self.create_publisher(PoseArray, ROUTE_TOPIC, 10)
        self.create_subscription(Odometry, p["odom_topic"], self.on_odom, 10)
        self.create_subscription(PoseArray, WAYPOINTS_TOPIC, self.on_mission_waypoints, 10)
        self.create_subscription(String, COMMAND_TOPIC, self.on_mission_command, 10)
        self.timer = self.create_timer(1.0 / p["rate_hz"], self.on_timer)
        self.create_timer(1.0, self.publish_route)

        self.pose = None            # (x, y, yaw)
        self.odom_count = 0
        self.first_odom = None      # wall time of the first odom message
        self.controller: WaypointController | None = None   # None = no active route
        self.paused = False
        self.idle_status = "idle"   # status text when there is no route: "idle" or "stopped"
        self.hold_zero_until = 0.0  # send zero /cmd_vel until this wall time, then go quiet
        self.start_time = None      # wall time the current route started moving
        self.finished_at = None
        self.done_summary = ""
        self.waypoint_times: list[float] = []
        self.csv_file = open(p["log_csv"], "w", newline="") if p["log_csv"] else None
        self.csv = csv.writer(self.csv_file) if self.csv_file else None
        if self.csv:
            self.csv.writerow(["t", "x", "y", "yaw", "cmd_linear", "cmd_angular", "waypoint"])

        if p["autostart"]:
            self.start_route(parse_waypoints(list(p["waypoints"])), "parameter 'waypoints'")
        self.get_logger().info(f"Waiting for {p['odom_topic']}. Missions: {WAYPOINTS_TOPIC} (PoseArray, odom frame), "
                               f"{COMMAND_TOPIC} (stop / pause / resume / speed <m/s>).")

    # ---------- missions ----------
    def start_route(self, waypoints: list[tuple[float, float]], source: str) -> None:
        """Replace the current route with `waypoints` (odom frame) and start driving it."""
        self.controller = WaypointController(list(waypoints), **self.gains)
        self.paused = False
        self.start_time = self.finished_at = None
        self.done_summary = ""
        self.waypoint_times = []
        pts = ", ".join(f"({x:g}, {y:g})" for x, y in waypoints)
        self.get_logger().info(f"New route from {source}: {pts} at up to {self.gains['max_speed']:g} m/s")
        self.publish_route()

    def stop_route(self, reason: str) -> None:
        """Drop the current route; hold zero for STOP_HOLD_S, then go quiet."""
        if self.controller is not None:
            self.get_logger().info(f"Route stopped ({reason}).")
        self.controller = None
        self.paused = False
        self.idle_status = "stopped"
        self.hold_zero_until = time.monotonic() + STOP_HOLD_S
        self.publish_route()

    def on_mission_waypoints(self, msg: PoseArray) -> None:
        """/mission/waypoints: a new route (empty = stop)."""
        if msg.header.frame_id not in ("", "odom"):
            self.get_logger().warn(f"Mission frame '{msg.header.frame_id}' is not 'odom'; using the points as odom x, y.")
        points = [(p.position.x, p.position.y) for p in msg.poses]
        if points:
            self.start_route(points, WAYPOINTS_TOPIC)
        else:
            self.stop_route(f"empty {WAYPOINTS_TOPIC}")

    def on_mission_command(self, msg: String) -> None:
        """/mission/command: stop, pause, resume or speed <m/s>; bad commands are logged and ignored."""
        try:
            verb, value = parse_command(msg.data)
        except ValueError as e:
            self.get_logger().warn(str(e))
            return
        if verb == "stop":
            self.stop_route(COMMAND_TOPIC)
        elif verb == "pause":
            self.paused = self.controller is not None
        elif verb == "resume":
            self.paused = False
        elif verb == "speed":
            speed = min(value, MAX_SPEED_LIMIT)
            self.gains["max_speed"] = speed
            if self.controller is not None:
                self.controller.max_speed = speed
            self.get_logger().info(f"Max speed set to {speed:g} m/s.")

    def publish_route(self) -> None:
        """Publish the active route (empty PoseArray when there is none) on /mission/route."""
        msg = PoseArray()
        msg.header.frame_id = "odom"
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in (self.controller.waypoints if self.controller is not None else []):
            pose = Pose()
            pose.position.x, pose.position.y = float(x), float(y)
            pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.route_pub.publish(msg)

    # ---------- control loop ----------
    def on_odom(self, msg: Odometry) -> None:
        """Store the latest pose (x, y, yaw) from the odometry."""
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        self.odom_count += 1
        if self.first_odom is None:
            self.first_odom = time.monotonic()
            self.get_logger().info("Receiving odometry.")

    def publish_zero_while_holding(self, now: float) -> None:
        """After a stop or finish: zero /cmd_vel until hold_zero_until, then nothing."""
        if now < self.hold_zero_until:
            self.cmd_pub.publish(self.to_twist(0.0, 0.0))

    def on_timer(self) -> None:
        """Control loop (rate_hz): step the controller, publish /cmd_vel and status, log reached waypoints and the CSV row."""
        if self.pose is None:
            self.status_pub.publish(String(data="waiting"))
            return
        now = time.monotonic()
        c = self.controller
        if c is None:
            self.publish_zero_while_holding(now)
            self.status_pub.publish(String(data=self.idle_status))
            return
        progress = f"{min(c.index + 1, len(c.waypoints))}/{len(c.waypoints)}"
        if self.paused:
            self.cmd_pub.publish(self.to_twist(0.0, 0.0))   # hold position until resumed
            self.status_pub.publish(String(data=f"paused {progress}"))
            return

        self.start_time = self.start_time or now
        before = c.index
        cmd = c.step(*self.pose)
        for i in range(before, c.index):
            self.waypoint_times.append(now - self.start_time)
            wx, wy = c.waypoints[i]
            self.get_logger().info(f"Reached waypoint {i + 1}/{len(c.waypoints)} ({wx:g}, {wy:g}) "
                                   f"at t={now - self.start_time:.1f} s")

        if cmd.done:
            if self.finished_at is None:
                self.finished_at = now
                self.hold_zero_until = now + STOP_HOLD_S
                x, y, _ = self.pose
                gx, gy = c.waypoints[-1]
                rate = self.odom_count / max(now - self.first_odom, 1e-6)
                self.done_summary = (
                    f"done time={now - self.start_time:.1f}s final_error={((x - gx) ** 2 + (y - gy) ** 2) ** 0.5:.3f}m "
                    f"odom_rate={rate:.1f}Hz waypoint_times={[round(t, 1) for t in self.waypoint_times]}")
                self.get_logger().info(self.done_summary)
            self.publish_zero_while_holding(now)
            self.status_pub.publish(String(data=self.done_summary))
            return

        self.cmd_pub.publish(self.to_twist(cmd.linear, cmd.angular))
        if self.csv:
            self.csv.writerow([f"{now - self.start_time:.3f}", f"{self.pose[0]:.4f}", f"{self.pose[1]:.4f}",
                               f"{self.pose[2]:.4f}", f"{cmd.linear:.3f}", f"{cmd.angular:.3f}", c.index])
        self.status_pub.publish(String(data=f"running {progress}"))

    def to_twist(self, linear: float, angular: float) -> Twist:
        """/cmd_vel message for a forward speed (m/s) and turn rate (rad/s); here sent as-is (Unity takes m/s)."""
        twist = Twist()
        twist.linear.x, twist.angular.z = float(linear), float(angular)
        return twist

    def destroy_node(self) -> None:
        """Close the CSV log, then destroy the node."""
        if self.csv_file:
            self.csv_file.close()
        super().destroy_node()


def main(args=None, node_class=WaypointFollower) -> None:
    """Run the node until Ctrl+C; publish a zero /cmd_vel on exit so the rover stops."""
    # rclpy's own SIGINT handler shuts the context down before `finally` runs, so the stop message below
    # could not be sent. Without it, Ctrl+C is a plain KeyboardInterrupt and the context is still valid.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)   # also when started with SIGINT ignored (background job)
    node = node_class()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())  # stop the rover on exit (all-zero is also zero as a fraction)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
