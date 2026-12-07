"""OSU's Nav2 driving the Unity rover: the simulator side of the real stack.

  make nav2                              # in WSL, with Unity: Enable Ros + Ros Osu Interface (run_ros_demo.ps1 -Osu)
  ros2 launch mrc_osu_autonomy nav2_sim.launch.py stow_on_nav_goal:=true

Starts: Unity TCP endpoint, joy_to_drive_sim with the autonomy scalars OSU's rover2_main_launch uses (0.5 / 0.25), sim_localization
(/odometry/local, TF), osu_command_handler (arm + drive commands) and Nav2 with OSU's tuning (config/nav2_params_sim.yaml).
Send a goal with RViz or `ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose ...` (frame map, x forward, y left of the start).
Needs ros-jazzy-navigation2, ros-jazzy-nav2-bringup (ros2/setup_ros2_bridge.sh). Not run against Nav2 yet.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Launch arguments plus the endpoint, joy_to_drive_sim, sim_localization, osu_command_handler and Nav2."""
    here = get_package_share_directory("mrc_osu_autonomy")
    args = {
        "ros_ip": ("0.0.0.0", "address the Unity TCP endpoint listens on"),
        "ros_port": ("10000", "TCP port Unity connects to"),
        "linear_vel_scalar": ("0.5", "joy_to_drive linear_vel_scalar (OSU autonomy: 0.5)"),
        "angular_vel_scalar": ("0.25", "joy_to_drive angular_vel_scalar (OSU autonomy: 0.25)"),
        "stow_on_nav_goal": ("false", "stow the arm whenever Nav2 starts a navigation goal"),
        "params_file": (os.path.join(here, "config", "nav2_params_sim.yaml"), "Nav2 parameters"),
    }
    cfg = {name: LaunchConfiguration(name) for name in args}
    scalars = {"linear_vel_scalar": cfg["linear_vel_scalar"], "angular_vel_scalar": cfg["angular_vel_scalar"]}
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("nav2_bringup"), "launch", "navigation_launch.py")),
        launch_arguments={"use_sim_time": "false", "autostart": "true", "params_file": cfg["params_file"]}.items(),
    )
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=text) for name, (default, text) in args.items()],
        Node(package="ros_tcp_endpoint", executable="default_server_endpoint", name="unity_endpoint", emulate_tty=True,
             parameters=[{"ROS_IP": ParameterValue(cfg["ros_ip"], value_type=str), "ROS_TCP_PORT": cfg["ros_port"]}]),
        Node(package="mrc_osu_autonomy", executable="joy_to_drive_sim", name="joy_to_drive", output="screen",
             emulate_tty=True, parameters=[scalars]),
        Node(package="mrc_osu_autonomy", executable="sim_localization", name="sim_localization", output="screen", emulate_tty=True),
        Node(package="mrc_osu_autonomy", executable="osu_command_handler", name="osu_command_handler", output="screen",
             emulate_tty=True, parameters=[{"stow_on_nav_goal": ParameterValue(cfg["stow_on_nav_goal"], value_type=bool)}]),
        nav2,
    ])
