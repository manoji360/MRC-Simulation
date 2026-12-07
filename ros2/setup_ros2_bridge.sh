#!/usr/bin/env bash
# Build the ROS 2 side of the Unity <-> ROS 2 test in a workspace (Ubuntu 24.04 / WSL2, ROS 2 Jazzy).
#   bash ros2/setup_ros2_bridge.sh            (workspace: ~/mrc_ros_ws)
#   WS=/path/to/ws bash ros2/setup_ros2_bridge.sh
# Afterwards:  source ~/mrc_ros_ws/install/setup.bash
#              ros2 launch mrc_waypoint_demo waypoint_demo.launch.py     (sim-only m/s interface)
#              ros2 launch mrc_osu_autonomy osu_autonomy.launch.py      (real OSU drive interface)
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${WS:-$HOME/mrc_ros_ws}"
ENDPOINT_URL="https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git"
ENDPOINT_REF="${ENDPOINT_REF:-main-ros2}"   # ROS 2 branch of Unity's TCP endpoint (pairs with ROS-TCP-Connector v0.7.0)

set +u   # ROS setup scripts read unset variables (AMENT_TRACE_SETUP_FILES ...)
source /opt/ros/jazzy/setup.bash
set -u
mkdir -p "$WS/src"

# 1. Unity's TCP endpoint (bridges Unity's ROS-TCP-Connector to ROS 2 topics)
if [[ ! -d "$WS/src/ROS-TCP-Endpoint" ]]; then
  git clone --depth 1 --branch "$ENDPOINT_REF" "$ENDPOINT_URL" "$WS/src/ROS-TCP-Endpoint"
fi

# 2. Our packages, linked (not copied) so edits in the repo are picked up by the next build
ln -sfn "$HERE/src/mrc_waypoint_demo" "$WS/src/mrc_waypoint_demo"
ln -sfn "$HERE/src/mrc_osu_autonomy" "$WS/src/mrc_osu_autonomy"

# 2b. OSU's message packages (DriveCommandMessage for osu_command_handler, Mission action), if their repo is cloned
OSU_PACKAGES="${OSU_PACKAGES:-$HOME/rover_ws/src/Rover_2026_2027/software/ros_packages}"
OSU_BUILD=()
for pkg in rover2_control_interface nav_autonomy_interface; do
  if [[ -d "$OSU_PACKAGES/$pkg" ]]; then
    ln -sfn "$OSU_PACKAGES/$pkg" "$WS/src/$pkg"
    OSU_BUILD+=("$pkg")
  else
    echo "Note: $OSU_PACKAGES/$pkg not found; DriveCommandMessage input stays disabled (set OSU_PACKAGES=<ros_packages dir>)."
  fi
done

# 3. Build
cd "$WS"
colcon build --symlink-install --packages-select ros_tcp_endpoint mrc_waypoint_demo mrc_osu_autonomy "${OSU_BUILD[@]}"
echo
echo "Built. Next:"
echo "  source $WS/install/setup.bash"
echo "  ros2 launch mrc_waypoint_demo waypoint_demo.launch.py   # or: ros2 launch mrc_osu_autonomy osu_autonomy.launch.py"
echo "  Nav2 (needs: sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup):  ros2 launch mrc_osu_autonomy nav2_sim.launch.py"
