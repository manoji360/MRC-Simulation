# Design

## Context and scope

The project builds a simulation environment where university rover teams can test autonomy software before field trials. We build the environment (terrain, a drivable rover, ROS 2 command and feedback topics). We do not build navigation algorithms. The first user is the OSU Robotics Club, whose rover is described by a public URDF (55 links, 54 joints, 34 meshes, pinned to commit `1e79992` of `Rover_2026_2027`).

The platform decision is recorded in [RFC 0001](rfcs/0001-simulation-platform.md): Unity 6.3 LTS, accepted conditionally. This document describes the architecture as built, and marks what is planning only. Unverified claims are labelled as such.

## Architecture

```text
 OSU rover URDF + meshes (club repo, not committed)
        |  urdf-pipeline/generate_input.sh
        v
+-----------------------------+       manifest.json
| urdf-pipeline (Python)      |-----> (every change recorded;
| check / prepare / rebuild   |        original URDF rebuilt as self-check)
+--------------+--------------+
               | prepared URDF + split meshes
               v
+------------------------------------------------+
| Unity 6.3 LTS project (unity/MRC-Rover)        |
| URDF Importer v0.5.2 -> PhysX articulation     |
| rover rig + drive chain (accel limits)         |
| generated test course + Utah-desert terrain    |
| mission panel, HUD, PlayMode tests             |
| camera + noise (PLANNED, not built)            |
+--------------------+---------------------------+
                     | ROS-TCP-Connector v0.7.0
                     | TCP 127.0.0.1:10000
                     v
+------------------------------------------------+
| WSL2 Ubuntu 24.04, ROS 2 Jazzy                 |
| ros_tcp_endpoint                               |
| mrc_waypoint_demo  (waypoint follower)         |
| mrc_osu_autonomy   (OSU autonomy + Nav2 sim)   |
+------------------------------------------------+
```

Interface (documented in [ros2/README.md](../ros2/README.md)): `/cmd_vel` (`Twist`, ROS to Unity), `/odom` (`Odometry`, Unity to ROS, 30 Hz), `/waypoint_demo/status` (`String`). Unity stops the rover if `/cmd_vel` is silent for 0.5 s. Planned, not built: a camera image topic from Unity to ROS 2 through the same bridge; its message type, resolution and rate are not decided.

## Key design choices

- **Unity over Gazebo (conditional).** Chosen after a measured prototype (Nov 8 to 22): 0.0 mm pose error over 55 links, mass exact, drive-straight drift 0.21 degrees, 50.6 times real time physics. Gazebo Harmonic remains the fallback if the TCP bridge cannot pass gate 4 in an automated run. See the RFC for the gate table.
- **Keep the pipeline, replace nothing in the source URDF.** Unity limits (65,535 vertices per mesh, 64 links per articulation) are met by splitting meshes and collapsing frame-only links in a prepared copy. Decision: keep the pipeline engine-independent so it survives an engine switch. Details in [urdf-pipeline/design.md](../urdf-pipeline/design.md).
- **URDF inertia used as exported.** A mesh-derived replacement was tried and reverted (commit `1b86c7c`); the real problem was the centre of mass.
- **Nothing generated is committed.** The scene is built from code at Play time, and rover meshes are git-ignored because they belong to the club.
- **Camera first, with noise (planned, not built).** The partner's next goal after the walking skeleton. The camera is the information relay through the bridge to autonomy software, and the noise is there to give realistic variance in the data. The work is in early planning: resolution, frame rate, noise types and noise values are all undecided.
- **Every symbol documented.** `tools/doc_coverage.py` runs in CI.
- **Every assumed value is logged** in [assumed-data.md](assumed-data.md).

## Deployment and runtime target

**Production target.** The walking skeleton is the thinnest end-to-end slice: a prepared OSU rover driven in Unity by a scripted ROS 2 command stream, with odometry returned. **Status (2026-12-06):** the skeleton runs. The project lead has driven the Unity rover from ROS 2 by hand (`make osu` in WSL2, Unity scene in Play mode), with `/cmd_vel` in and `/odom` out. It is started from the written instructions in [README.md](../README.md) and [ros2/README.md](../ros2/README.md). **Delivery channel.** A private download link to a zip made by `unity/build_standalone.ps1` (holding `MRC-Rover.exe` and a README with controls), stored on a shared drive with access limited to the testers the project lead names. It is deliberately not a GitHub release: this repository is public and the build contains the OSU Robotics Club's rover meshes, so nothing is published publicly before the repository is transferred to the university rover club or the club gives permission (see [risks.md](risks.md)). The project partner should be told who receives the link (not yet recorded). A tester installs it on their own Windows machine by unzipping and running `MRC-Rover.exe`; ROS 2 is optional (`-ros`, see [ros2/README.md](../ros2/README.md)). Deployed means the build installs and runs on a device outside the team. For this invite-only channel, the evidence is a screenshot of the build running on that device, or a link to an issue where its user reports the install. The build was installed and run on a roommate's Windows 10 computer (outside the team) on 2026-12-06; the screenshot is on the Repo Checkpoint 2 cover.

**Owner of the infrastructure.** Manoji Kumaar (project lead) owns the workstation, the Unity licence session and the WSL2 setup. *TBD: record the second teammate who will reproduce setup (RFC gate 1).*

**Who agreed.** The team has no mentor, so the project partner, Jared A. Northrop (OSU Robotics Club contact), is the person to agree this target. He has seen the prototype running at the club presentation on 2026-11-28. He has no formal role beyond suggesting and setting requirements, which are adjusted as the project progresses. His explicit agreement to this production target is not recorded; it is listed in [risks.md](risks.md) as an open prerequisite.

**Who outside the team runs it.** A roommate of the project lead ran the Windows build on their own Windows 10 computer on 2026-12-06. The OSU Robotics Club has not run it yet.

## Decisions intentionally deferred

- IMU and lidar sensor models and their ROS topics (after the camera)
- Validated tyre-soil behaviour and suspension model (inputs are assumptions)
- Running Unity PlayMode tests in CI
- Public release (needs club permission and Unity licence confirmation)

## Open technical questions

- Why did the Nov 17 headless ROS run never connect to the endpoint when the manual run works, and does `unity/run_ros_demo.ps1` pass now (gate 4)?
- Can the agreed scene with sensors run 10 minutes at real time on a recorded computer (gate 6)?
- Is the locked four-bar reading of the suspension right for the physical rover?
- Is Unity Personal eligible for this use, or do we need another licence?
- How will camera images cross the TCP bridge (message type, resolution, rate), and what noise model gives realistic variance? Undecided; early planning.
