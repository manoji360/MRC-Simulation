# ROS 2 side of the Unity rover simulation

A minimal ROS 2 (Jazzy) test that drives the Unity rover from ROS, to check the ROS ↔ Unity loop.

```
 WSL2 / Ubuntu 24.04 (ROS 2 Jazzy)                      Windows (Unity 6.3)
 ┌──────────────────────────────┐   TCP 127.0.0.1:10000  ┌──────────────────────────────┐
 │ waypoint_follower  ── /cmd_vel ──► ros_tcp_endpoint ◄══►│ ROSConnection → RosRoverBridge│
 │   (mrc_waypoint_demo)  ◄── /odom ──                     │   → rover drive chain (real   │
 │   /waypoint_demo/status ──►                             │     accel limits) → physics   │
 └──────────────────────────────┘                         └──────────────────────────────┘
```
WSL2 must use **mirrored networking** (`urdf-pipeline/env/wslconfig.example`), so `127.0.0.1` reaches WSL from Windows.

## The algorithm (`mrc_waypoint_demo`)
`waypoint_follower` reads `/odom` and steers through waypoints (default: a 5 m square from the start point, `[5,0, 5,5, 0,5, 0,0]`):
- turn rate = 1.5 × heading error (max 1 rad/s);
- drive forward at 1 m/s × cos(heading error), turning on the spot if the error is over 60°;
- slow down within 1.5 m of the last waypoint; a waypoint counts as reached within 0.3 m;
- it publishes `/cmd_vel` at 20 Hz (zeros when done: Unity stops the rover if `/cmd_vel` goes quiet for 0.5 s);
- progress goes to `/waypoint_demo/status`; `log_csv:=/path.csv` records the driven path.

The steering logic is in `controller.py` (plain Python, unit-tested without ROS: `python -m pytest ros2/src/mrc_waypoint_demo/test`).

## Run it
```bash
# WSL, once: build Unity's TCP endpoint + this package into ~/mrc_ros_ws
bash ros2/setup_ros2_bridge.sh
# WSL, each time
source ~/mrc_ros_ws/install/setup.bash
ros2 launch mrc_waypoint_demo waypoint_demo.launch.py          # options: waypoints:="[3.0,0.0,3.0,3.0]" max_speed:=0.8 log_csv:=/tmp/path.csv
```
Or use `make demo` from the repo root. It sources the workspace for you (see [Make shortcuts](#make-shortcuts)).

Then either:
- **Watch it:** open `unity/MRC-Rover`, select the `EnvironmentGenerator` in `RoverTestEnvironment`, tick **Enable Ros**, press Play. The HUD shows "ROS driving"; holding a drive key takes over from ROS. Press **F9** to start or stop a video of the run (saved to `unity/MRC-Rover/Recordings/`).
- **Automated (headless):** close Unity, then `powershell -ExecutionPolicy Bypass -File unity\run_ros_demo.ps1`. Results: `unity/MRC-Rover/FeasibilityResults/tuned/ros.json`.

## Make shortcuts
The [Makefile](../Makefile) at the repo root wraps the commands in this guide. Each target sources `/opt/ros/jazzy` and `~/mrc_ros_ws`, so you don't need to run `source` first. Run it in WSL from the repo root:
```bash
cd "/mnt/c/path/to/MRC-Simulation"   # the repo, seen from WSL
make osu      # ros2 launch mrc_osu_autonomy osu_autonomy.launch.py
make demo     # ros2 launch mrc_waypoint_demo waypoint_demo.launch.py
make build    # bash ros2/setup_ros2_bridge.sh (rebuild after adding files or entry points)
make test     # plain-Python unit tests for both packages
make help     # list the targets
```
- **Launch options:** pass them in `ARGS`, for example `make osu ARGS='waypoints:="[3.0, 0.0, 3.0, 3.0]" max_speed:=0.8'` or `make osu ARGS='sim:=false'`.
- **Other workspace:** if yours isn't `~/mrc_ros_ws`, set `WS=/path/to/ws`.
- **Line endings:** the Makefile must keep LF line endings. `.gitattributes` enforces this.

If you see `Package '…' not found` when you run `ros2 launch` directly, the workspace isn't sourced in that shell. Run `source ~/mrc_ros_ws/install/setup.bash`, or use the make targets instead.

## Topics
| Topic | Type | Direction | Meaning |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | ROS → Unity | `linear.x` m/s (+ forward), `angular.z` rad/s (+ left) |
| `/odom` | `nav_msgs/Odometry` | Unity → ROS | 30 Hz; frame `odom` (origin = rover start), child `rover_base_origin`, ROS axes |
| `/waypoint_demo/status` | `std_msgs/String` | ROS → Unity | `waiting`, `running 2/4`, `done time=… final_error=…` |
| `/arm/named_pose` | `std_msgs/String` | ROS → Unity | Move the arm to a named pose: `stow` (retract, what the rover drives and spawns in) or `home` (upright). It moves within the real joint speed limits; unknown names are logged. **Simulation only:** the real rover reaches the same poses through MoveIt named targets (`rover2_arm/config/rover.srdf`). |

```bash
ros2 topic pub --once /arm/named_pose std_msgs/msg/String "{data: stow}"   # retract the arm
ros2 topic pub --once /arm/named_pose std_msgs/msg/String "{data: home}"   # raise it
```

With `mrc_osu_autonomy` (`osu_autonomy.launch.py`, `sim:=true`) the `osu_command_handler` node accepts OSU's own drive and arm commands as one set: a command for one part never changes the other.

| Interface (OSU's) | Use |
|---|---|
| `/set_joint_angles` (`std_msgs/Float32MultiArray`, six angles in rad: base, shoulder, elbow pitch, elbow roll, wrist pitch, wrist roll) | What OSU's groundstation and `iris_controller` send. Checked, then sent to Unity (`/arm/joint_target`); the arm moves along its real joint limits and holds the pose. Wrong length or NaN is rejected with a log. |
| `/command_control/ground_station_drive`, `/command_control/iris_drive` (`rover2_control_interface/DriveCommandMessage`) | While `controller_present` (and not `ignore_drive_control`) the twist is forwarded as `/cmd_vel` fractions. Needs `rover2_control_interface` built (see `setup_ros2_bridge.sh`). |
| `/cmd_vel` (`Twist`, -1..1 fractions) | Unchanged: Nav2 or the groundstation → `joy_to_drive_sim` → Unity. |

Our own conveniences on top: `ros2 service call /arm/stow std_srvs/srv/Trigger` (also `/arm/home`, `/arm/pickup`, `/arm/arm_board`), the `/arm/command` topic (`stow`, `home`, `pickup`, `arm_board`; OSU's `straight` = `home`), and the launch argument `stow_on_nav_goal:=true`, which stows the arm when Nav2 starts a `NavigateToPose`, `NavigateThroughPoses` or `FollowWaypoints` goal (once per goal; off by default). The arm presets are OSU's (`iris_controller.py`, `rover.srdf`). The Nav2 hook watches Nav2's action status topics and has not been run against a real Nav2 stack.

The simulator publishes the arm's joint angles on `/joint_states` (`sensor_msgs/JointState`, URDF names, rad, 30 Hz), as OSU's groundstation expects.

Unity also has **Stow / Home** buttons on the mission panel (M), and `run_ros_demo.ps1 -ArmPose stow|home|none` picks the spawn pose (Unity: `-arm-pose <name>`). The Nav2 hook watches Nav2's action status topics and has not been run against a real Nav2 stack.

Note: on the real rover, `/cmd_vel` from the ground station is a **-1…1 fraction** that `joy_to_drive.py` scales to 3.7 m/s. Here it is in m/s (the ROS standard); the simulated drive chain applies the rover's real speed and acceleration limits. To use the real rover's interface instead, see the next section.

## Giving the rover tasks (mission panel)
Both drivers (`waypoint_follower` and `osu_waypoint_driver`) take new missions while they run. In Unity (with **Enable Ros**), press **M** for the mission panel:
- **Plan a route:** left-click the ground to drop waypoints (yellow), or type odom `x, y` in metres and press **Add**. Odom x is forward from where the rover started and y is to the left. Use **Undo last** and **Clear plan** to edit.
- **Speed:** set it with the slider, from 0.2 m/s up to the rover's 3.7 m/s.
- **Tasks:**
  - **Send planned route**
  - **Go to start (0, 0)**
  - **5 m square here**
  - **Pause** / **Resume** / **STOP**
- **Active route:** the driver's active route shows in cyan, with the current target in green and reached points in grey.

A new route replaces the current one immediately. To start the driver idle instead of driving the default square, launch it with `autostart:=false`.

| Topic | Type | Direction | Meaning |
|---|---|---|---|
| `/mission/waypoints` | `geometry_msgs/PoseArray` | Unity → driver | new route: x, y of each pose in the odom frame; an empty array stops |
| `/mission/command` | `std_msgs/String` | Unity → driver | `stop`, `pause`, `resume`, `speed <m/s>` (bad commands are logged and ignored) |
| `/mission/route` | `geometry_msgs/PoseArray` | driver → Unity | the active route, republished every second |

The status topic can show `waiting`, `idle`, `running i/n`, `paused i/n`, `stopped` or `done …`.

When a route finishes or is stopped, the driver sends zeros for 1 s and then stops publishing `/cmd_vel`. Leaving the topic free means the driver doesn't fight other drivers. On the real rover, that's the ground station.

You can send the same messages from a terminal:
```bash
ros2 topic pub --once /mission/waypoints geometry_msgs/msg/PoseArray "{header: {frame_id: odom}, poses: [{position: {x: 3.0, y: 0.0}}, {position: {x: 3.0, y: 2.0}}]}"
ros2 topic pub --once /mission/command std_msgs/msg/String "{data: 'speed 1.5'}"
```

## OSU-interface driver (`mrc_osu_autonomy`)
This package runs the same waypoint algorithm, but on the drive interface of OSU's real rover (`OSURoboticsClub/Rover_2026_2027`, `software/ros_packages/rover2_control`), so the node can also run on the rover.
```
 osu_waypoint_driver ── /cmd_vel (Twist, -1…1 fraction) ──► joy_to_drive ── /drive_controller/cmd_vel (TwistStamped, m/s) ──► drive controller
        ▲                                                   sim: joy_to_drive_sim                                        sim: Unity
        └──────────────────────── /drive_controller/odom (nav_msgs/Odometry) ◄──────────────────────────────────────────────────┘
```
- `osu_waypoint_driver` is `waypoint_follower` with two changes:
  - It publishes `/cmd_vel` as fractions: m/s ÷ 3.7, rad/s ÷ 4, clamped to ±1. This is the same convention the ground station and Nav2 use.
  - It reads `odom_topic`, by default the drive controller's wheel odometry. Use `/odometry/local` to steer by the EKF, as Nav2 does.
- `joy_to_drive_sim` is a port of the `/cmd_vel` path in OSU's `joy_to_drive.py`:
  - It multiplies the fraction by 3.7 m/s and 4 rad/s (times `linear/angular_vel_scalar`).
  - It republishes every 0.03 s, with `frame_id rover_base_origin`.
  - It sends zeros after 2 s without input.
  - It needs no OSU message packages.
- In simulation, Unity plays OSU's `diff_drive_controller` plus the hardware. It uses the same 2 m/s² and 2 rad/s² limits.
- The conversion logic is in `osu_interface.py` (plain Python, tested without ROS: `python -m pytest ros2/src/mrc_osu_autonomy/test`).

Run in simulation:
```bash
source ~/mrc_ros_ws/install/setup.bash
ros2 launch mrc_osu_autonomy osu_autonomy.launch.py      # same waypoints / max_speed / log_csv options as above
```
Or use `make osu` from the repo root (see [Make shortcuts](#make-shortcuts)).

Then in Unity, tick **Enable Ros** *and* **Ros Osu Interface** on the `EnvironmentGenerator` and press Play. For a headless run, use `powershell -ExecutionPolicy Bypass -File unity\run_ros_demo.ps1 -Osu`.

On the real rover, start OSU's drive stack (`rover2_control odrive_ros2_control.launch.py`) first, then:
```bash
ros2 launch mrc_osu_autonomy osu_autonomy.launch.py sim:=false            # add odom_topic:=/odometry/local to use the EKF
```
- With `sim:=false`, only the driver starts. The rover's own `joy_to_drive` and `drive_controller` do the rest.
- If the rover's `joy_to_drive` runs with `linear_vel_scalar` or `angular_vel_scalar` other than 1.0, pass the same values here.
- Waypoints are in the odom frame. (0, 0) is wherever the odometry started, not the rover's current position.
- Keep a hand on the e-stop: this is a simple proportional controller with no obstacle avoidance.

| Topic | Type | Direction | Meaning |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | driver → joy_to_drive | -1…1 fractions of 3.7 m/s and 4 rad/s (+ = forward / left) |
| `/drive_controller/cmd_vel` | `geometry_msgs/TwistStamped` | joy_to_drive → controller (Unity) | m/s, rad/s, frame `rover_base_origin` |
| `/drive_controller/odom` | `nav_msgs/Odometry` | controller (Unity) → driver | wheel odometry, frame `odom` → `rover_base_origin` |
| `/waypoint_demo/status` | `std_msgs/String` | driver → Unity HUD | progress, as above |
