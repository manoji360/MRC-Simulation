# Assumed data: what the simulation uses that OSU's codebase doesn't provide

The Unity simulation is built from OSU's rover code ([OSURoboticsClub/Rover_2026_2027](https://github.com/OSURoboticsClub/Rover_2026_2027)). The sources are:
- the URDF generated from its xacro files at commit `1e79992`;
- the drive and arm configs in `rover2_control` and `rover2_arm`, read from `main` on 2026-11-19.

That code doesn't contain everything a physics simulation needs. This page lists every value we had to **assume, derive or invent** because OSU's code doesn't provide it, so you know which simulation results rest on guesses.

- To replace a value with a measurement, follow the [rover measurement guide](rover-measurement-guide.md). It ranks what to measure first and how.
- Physical values live in `physical_parameters` in [`urdf-pipeline/config/osu_rover.json`](../urdf-pipeline/config/osu_rover.json). Each entry has a `status` and a `source`.
- The model constants in sections 3–6 are in code, not the registry. The file is given for each one.

**Status key:** **assumed** means a guess with no rover source. **derived** means we calculated it from OSU's data. **invented** means a simulation-only choice that has no real-rover equivalent.

## 1. Rover physical properties (assumed)

OSU's code has no values for these. They are the guesses with the most effect on results.

| Value | Used | Uncertainty | Effect on results ([sensitivity sweep](rover-measurement-guide.md#measurement-priority)) | Where | Measure |
|---|---|---|---|---|---|
| Wheel torque limit `wheel_max_torque_nm` | 30 N·m per wheel | ±50 % | At 10 N·m the 15 cm step and the 30° ramp can't be climbed. The ODrive current limits and motor torque constants are stored on the controllers, not in the repo | `osu_rover.json`; fallback `RoverRig.WheelDefaultForce` | [§4](rover-measurement-guide.md#4-wheel-torque-limit-wheel_max_torque_nm) |
| Tyre friction on concrete, static / dynamic | 0.75 / 0.70 | ±40 % | Changes how far up slopes the rover gets; low grip triples heading drift. No friction values (`mu`) anywhere in the URDF or configs | `osu_rover.json` | [§3](rover-measurement-guide.md#3-tyre-friction-tyre_mu_surface_static--_dynamic) |
| Tyre friction on sand, static / dynamic | 0.625 / 0.575 | ±40 % | As above, for the desert terrain | `osu_rover.json` | §3 |
| Tyre friction on rock, static / dynamic | 0.70 / 0.65 | ±40 % | As above, for rocks and rubble | `osu_rover.json` | §3 |

## 2. OSU's data replaced or reinterpreted (derived)

OSU's code does have these values, but they were missing, physically impossible or contradictory, so we replaced or reinterpreted them.

| Value | What OSU's data has | What we use | Where |
|---|---|---|---|
| **Link inertia** | 26 inertia tensors in the URDF. They are 3–190× too large, and 15 are physically impossible (bigger than with all the mass at the part's outer edge). This is a CAD export error | **The URDF values, unchanged.** We first replaced them with mesh-derived values, but the rover's actual problem was the centre of mass, so that was reversed. The suspect values are known and can be re-tested with `fix_inertia` | `fix_inertia` in `osu_rover.json`, `urdf_pipeline/mass_properties.py` |
| **Four-bar link joints** (`rover_{front,back}_{left,right}_link_joint`) | Revolute or continuous joints. The xacro comment says "Four Bars Don't exist in URDF's" | **Locked rigid.** The back bar's pin sits at exactly the same point as the front bar's, so the bars form a rigid triangle. Only the bogie joints move. This is our reading of the geometry and hasn't been checked on the rover | `locked_joints` in `osu_rover.json` |
| **Massless links**: gripper jaws, lidar IMU | No `<inertial>`. Unity would give each 1 kg | 1 g placeholder mass each | `massless_link_mass_kg` (pipeline default) |
| **Wheel radius** | Three different values: 0.146 m (`rover_drive.yaml`, tuned for odometry), 0.15 m (`drive_can_control.py`), 0.154 m (the CAD wheel mesh) | The 0.154 m mesh for the physical wheel; 0.146 m in the drive controller's speed maths, as on the rover | `wheel_radius_m`, `drive_limits.controller_wheel_radius_m` |
| **IMU rate** | 100 Hz in the URDF's Gazebo block, 10 Hz in the real driver (`imu08x.py`) | 10 Hz, from the real driver (for the planned sensor simulation) | `imu_rate_hz` |
| **Arm torque limit** | `effort="100"` on every arm joint, which looks like a placeholder | 100 N·m, kept until ODrive limits are known | `arm_max_torque_nm` |

## 3. Model constants with no rover source (assumed)

These are hard-coded in the Unity scripts. They model hardware behaviour that OSU's code doesn't describe.

| Value | Used | What it stands for | Where |
|---|---|---|---|
| Wheel velocity-control gain | 50 N·m per rad/s of speed error | How stiffly the ODrive velocity loop holds the commanded wheel speed. The real loop gains are on the ODrives | `RoverRig.WheelDamping` |
| Arm position-control stiffness / damping | 10 000 N·m/rad, 100 N·m·s/rad | How stiffly the arm ODrives hold position | `RoverRig.ArmStiffness`, `ArmDamping` |
| Passive-joint friction stiffness | 10 000 N·m·s/rad | A numerical device that turns the URDF's 0.2 N·m pivot friction into a Coulomb-like resistance | `RoverRig.CoulombDriveDamping` |
| Suspension springs | **None.** Bogies swing freely within ±15° with the URDF's damping (2.0 N·m·s/rad) and friction (0.2 N·m) | The URDF has no springs or shocks, and those damping and friction values are unverified. The rover tests suggest bogie travel is what lets the body over-pitch on ramps | URDF; `joint_springs` is empty |

## 4. Environment (invented)

None of these exist in OSU's code. They define the worlds the rover drives in.

| Value | Used | Where |
|---|---|---|
| Test course | 8 lanes 30 m long and 5 m apart: 10°, 20° and 30° ramps, 5, 10 and 15 cm steps, rubble and rough ground | `TestCourse.cs` |
| Desert terrain | 400 × 400 m heightmap: rolling ground, mounds, 5 mesas, 2 dry washes, scattered rocks. **There is no ground beyond the edge.** The floor outside is visual only | `DesertTerrain.cs` |
| Surface friction | Concrete 0.9 / 0.8, sand 0.65 / 0.55, rock 0.8 / 0.7, combined by averaging with the tyre. These are used only when the registry has no tyre friction for that surface | `EnvMaterials.cs`, `SurfaceFriction.cs` |
| Gravity | 9.81 m/s² | `ProjectSettings/DynamicsManager.asset` |

## 5. Physics engine settings (invented)

These aren't rover data, but results depend on them.

| Setting | Used | Where |
|---|---|---|
| Physics rate | 100 Hz (0.01 s); `-dt` overrides it in tests | `PhysicsTuning.DefaultTimestep`, `EnvironmentGenerator.FixedTimestep` |
| Solver | PGS, 6 position and 1 velocity iterations; patch friction; enhanced determinism on | `DynamicsManager.asset` |
| Contact | Contact offset 0.01 m, bounce threshold 2 m/s, sleep threshold 0.005, max depenetration 10 m/s | `DynamicsManager.asset` |
| Wheel collision shapes | Convex decomposition (V-HACD) of OSU's wheel collision meshes. The `WheelCollidersAreRound` test checks the result is round | `RoverImport.cs` |

## 6. ROS interface (invented or simplified)

| Value | Used | What the real rover does | Where |
|---|---|---|---|
| Odometry | Perfect: Unity's true pose and velocity, with no wheel slip, noise or drift | Wheel odometry from `diff_drive_controller` (slips, drifts), fused by an EKF into `/odometry/local` | `RosRoverBridge.BuildOdometry` |
| Nav2 localisation | `/odometry/local`, `/odometry/global` and TF are the simulator's odometry passed through (`sim_localization`), `map` = `odom`, no GPS | `robot_localization` EKF + `navsat_transform` fuse wheel odometry, IMU and GPS | `mrc_osu_autonomy/sim_localization.py` |
| Nav2 obstacle sensing | None: costmap observation sources are empty | Depth-camera point clouds `/camera/ground`, `/camera/obstacles` | `config/nav2_params_sim.yaml` |
| Command watchdog in Unity | Stops after 0.5 s without a command | `joy_to_drive` zeroes after 2 s; the sim copy does the same before Unity | `RosRoverBridge.cmdTimeout` |
| `joy_to_drive` copy | Only the `/cmd_vel` path, with the same scaling, rate, watchdog and frame | Also takes input from the iris controller and `/joy` | `mrc_osu_autonomy/joy_to_drive_sim.py` |
| Mission topics | `/mission/waypoints`, `/mission/command`, `/mission/route` | **Ours, not OSU's.** OSU's autonomy uses Nav2 and its own `mission_manager` | `mrc_waypoint_demo/waypoint_follower.py` |
| Sensors | IMU, GPS, cameras and lidar aren't simulated yet (phase 2). Their specs are in the registry | Real sensors | `osu_rover.json` |

## 7. Not modelled at all

These matter on the real rover, but the simulation has nothing for them yet: no data from OSU and no assumption.
- Battery voltage sag and the motor current or thermal limits that come with it.
- Tyre deformation and soft-soil sinkage. Wheels are rigid shapes on rigid ground.
- Motor and gearbox backlash, and ODrive encoder resolution.
- Communication latency and dropouts between the ground station and the rover.

## Present in OSU's data but unverified

These come from OSU's code, so they aren't assumptions, but nobody has checked them against the real rover. Treat them with the same care.

| Value | From OSU | Note |
|---|---|---|
| Total mass | 50.61 kg (sum of URDF link masses) | CAD export, ±10 % assumed. The same export had impossible inertia |
| Centre of mass | 0.50 m above ground, 1.8 cm forward, 1.6 cm to one side | CAD. **Height is the most sensitive input:** ±10 cm decides whether the rover survives the 20° ramp at 2.5 m/s. The 15 kg arm's stowed pose matters most |
| Bogie damping / friction | 2.0 N·m·s/rad, 0.2 N·m | URDF values that look like round placeholders |
| Shoulder joint limits | 0.28 rad/s, 1.12 rad/s² | `joint_limits.yaml` says "should be by measured" |
| Arm stow (retract) pose | base 10°, shoulder 70°, elbow pitch −150°, wrist pitch −10° (rolls 0) | MoveIt `rover.srdf` group state `stow`, also used by `pick_and_place.py`. These are commanded angles; the real arm's tracking error is unknown. The simulation spawns stowed |
| GPS noise | 1.0 m standard deviation | From the URDF's Gazebo block, not the real receiver |

## Keeping this page current
- **When a value is measured:** update its entry in `osu_rover.json` (see the [measurement guide](rover-measurement-guide.md#how-to-enter-a-measurement)), then remove it from this page or move it to the last table.
- **When you add a new constant:** if the simulation gains a hard-coded value that OSU's code doesn't provide, add it here.
- **`mrc-urdf check`:** run `mrc-urdf check … --config urdf-pipeline/config/osu_rover.json` to list every registry value that isn't yet `measured` or from the rover's code.
