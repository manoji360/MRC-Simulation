"""Start the OSU-interface waypoint driver, plus (in simulation) the Unity endpoint and a joy_to_drive stand-in.

  ros2 launch mrc_osu_autonomy osu_autonomy.launch.py                          # Unity: tick Enable Ros + Ros Osu Interface
  ros2 launch mrc_osu_autonomy osu_autonomy.launch.py waypoints:="[3.0, 0.0, 3.0, 3.0]" max_speed:=0.8
  ros2 launch mrc_osu_autonomy osu_autonomy.launch.py sim:=false odom_topic:=/odometry/local   # real rover stack

sim:=true   ros_tcp_endpoint + joy_to_drive_sim + osu_command_handler + osu_waypoint_driver (Unity plays diff_drive_controller + hardware)
sim:=false  osu_waypoint_driver only; OSU's own joy_to_drive and drive_controller must be running
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Launch arguments plus the endpoint, joy_to_drive_sim (sim only) and osu_waypoint_driver nodes."""
    args = {
        "sim": ("true", "true: Unity simulation (start the TCP endpoint and joy_to_drive_sim); false: real rover"),
        "ros_ip": ("0.0.0.0", "address the Unity TCP endpoint listens on (0.0.0.0 = all)"),
        "ros_port": ("10000", "TCP port Unity connects to (ROS Settings in Unity)"),
        "waypoints": ("[5.0, 0.0, 5.0, 5.0, 0.0, 5.0, 0.0, 0.0]", "flat x, y list in the odom frame (rover start = 0, 0)"),
        "autostart": ("true", "drive `waypoints` at start; false = wait for a mission (Unity mission panel, M key)"),
        "max_speed": ("1.0", "m/s (sent as a fraction of 3.7 m/s)"),
        "max_turn": ("1.0", "rad/s (sent as a fraction of 4 rad/s)"),
        "tolerance": ("0.3", "m"),
        "odom_topic": ("/drive_controller/odom", "odometry to steer by (/odometry/local = EKF)"),
        "linear_vel_scalar": ("1.0", "joy_to_drive linear_vel_scalar (must match on the real rover)"),
        "angular_vel_scalar": ("1.0", "joy_to_drive angular_vel_scalar (must match on the real rover)"),
        "log_csv": ("", "optional CSV path for the driven path"),
        "stow_on_nav_goal": ("false", "stow the arm whenever Nav2 starts a navigation goal (osu_command_handler)"),
    }
    cfg = {name: LaunchConfiguration(name) for name in args}
    sim = IfCondition(cfg["sim"])
    scalars = {"linear_vel_scalar": cfg["linear_vel_scalar"], "angular_vel_scalar": cfg["angular_vel_scalar"]}
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=help_text)
          for name, (default, help_text) in args.items()],
        Node(
            package="ros_tcp_endpoint", executable="default_server_endpoint", name="unity_endpoint",
            emulate_tty=True, condition=sim,
            parameters=[{"ROS_IP": ParameterValue(cfg["ros_ip"], value_type=str), "ROS_TCP_PORT": cfg["ros_port"]}],
        ),
        Node(
            package="mrc_osu_autonomy", executable="joy_to_drive_sim", name="joy_to_drive",
            output="screen", emulate_tty=True, condition=sim, parameters=[scalars],
        ),
        Node(
            package="mrc_osu_autonomy", executable="osu_command_handler", name="osu_command_handler",
            output="screen", emulate_tty=True, condition=sim,   # the arm only exists in the Unity simulation
            parameters=[{"stow_on_nav_goal": ParameterValue(cfg["stow_on_nav_goal"], value_type=bool)}],
        ),
        Node(
            package="mrc_osu_autonomy", executable="osu_waypoint_driver", name="osu_waypoint_driver",
            output="screen", emulate_tty=True,
            # Launch values are parsed as YAML: "[5.0, 0.0]" becomes a float list, "1.0" a float.
            parameters=[{
                "waypoints": cfg["waypoints"],
                "autostart": ParameterValue(cfg["autostart"], value_type=bool),
                "max_speed": cfg["max_speed"],
                "max_turn": cfg["max_turn"],
                "tolerance": cfg["tolerance"],
                "odom_topic": ParameterValue(cfg["odom_topic"], value_type=str),
                "log_csv": ParameterValue(cfg["log_csv"], value_type=str),  # "" must stay a string
                **scalars,
            }],
        ),
    ])
