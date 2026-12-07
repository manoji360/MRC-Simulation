# Requirements

## Problem statement

University rover teams find autonomy bugs late, during field trials. We are building a simulation environment where a team can drive a simulated version of their rover through a ROS 2 interface, on realistic terrain, before field testing. The first user is the OSU Robotics Club and its rover URDF. We build the environment and its interfaces; we do not build or judge navigation algorithms. The project partner, Jared A. Northrop of the OSU Robotics Club, suggests and sets the requirements, and they are adjusted as the project progresses.

## Functional requirements

1. The simulator shall import the OSU rover from its URDF without editing the source files.
   - Acceptance: imported link poses match the URDF within 1 mm and 0.5 degrees; total mass within 1% (PlayMode tests `CoordinatesMatchManifest`, `MassMatchesUrdf`).
2. The rover shall be drivable on a test course and desert terrain with realistic drive limits.
   - Acceptance: settles on ground, drives straight within 30% of the commanded distance, crosses the 10 and 20 degree ramps, steps, rubble and rough ground.
3. Autonomy software shall command the rover and read its state through ROS 2 topics only.
   - Acceptance (RFC gate 4): a scripted `/cmd_vel` moves the rover, silence stops it, and `/odom` arrives with agreed types, frames and timestamps, verified by a headless run. **Partly met:** the project lead verified this by hand on 2026-12-06 (`make osu` against the Unity scene, commands in, odometry out). No automated headless run has passed and been recorded yet.
4. A removed or broken stream shall be reported as a failure, not passed silently.
   - Acceptance: missing ROS connection fails the test; rover stops after 0.5 s without `/cmd_vel`.
5. A teammate other than the lead shall be able to set up and extend the scene from the written instructions.
   - Acceptance (RFC gates 1 and 7): second teammate launches the baseline and edits one obstacle. **Not yet met.**
6. The repository shall have a CI safety net.
   - Acceptance: `pytest -q` (pipeline tests, ROS controller tests, repo checks, doc coverage) passes on every pull request and on `main`.
7. The simulator shall provide a simulated camera whose images reach autonomy software over ROS 2 through the bridge, with noise built in so the data varies realistically. This is the project partner's next goal after the walking skeleton.
   - Acceptance: to be agreed with the project partner. This work is in early planning: the noise types and values, and the camera's resolution and frame rate, are not decided. **Not yet met:** no camera exists.

## Non-functional requirements

- Performance: agreed scene and sensors run 10 minutes at real time on a recorded computer (gate 6). Physics alone is 50.6 times real time.
- Repeatability: PhysX enhanced determinism, so test runs can be compared.
- Documentation: every Python and C# symbol has a description (enforced).
- Honesty: docs never claim a passing gate, deployment or measured value without a result file or commit.

## Constraints

- **Rover assets.** The URDF and meshes belong to the OSU Robotics Club. They stay out of git; a public release needs the club's written permission.
- **Unity limits.** 65,535 vertices per mesh (16-bit indices) and 64 links per articulation. The rover has 9 oversized meshes and 55 links, so the pipeline must split and collapse.
- **Unity licence.** The team uses the free Unity Personal licence. Eligibility for this use is unchecked; failure makes Gazebo the fallback.
- **Platform.** Unity 6000.3.28f1 on Windows; ROS 2 Jazzy on Ubuntu 24.04 under WSL2 with mirrored networking. The bridge listens on `127.0.0.1:10000` only.
- **Data.** Terrain is procedural, not survey data. Many physics inputs are assumptions ([assumed-data.md](assumed-data.md)).
- **Timeline.** Working simulator by the end of winter term 2027; walking skeleton deployed by fall week 10; a camera with noise is targeted for roughly early February 2027 (the partner's next goal).

## Success metrics

- RFC 0001 gates 1 to 7 pass (currently: 2 and 3 passed, 5 partial, 1, 4, 6, 7 open).
- Algorithm teams can drive the simulated rover through ROS 2 topics alone.
- A teammate other than the lead can extend the scene.
- A simulated camera's images, with noise, reach autonomy software over ROS 2 (target: winter term, roughly early February 2027; acceptance criteria not yet defined).

## Non-goals

- Navigation or autonomy algorithms, or judging their quality
- Validated tyre-soil physics, or survey-accurate terrain
- Cloud hosting or public distribution in this phase

## Open questions

- Which noise types and values should the camera have (for example blur, brightness, dropped frames, latency)? Under discussion; the aim is realistic variance in the data.
- What camera resolution and frame rate? Not decided: this work is in early planning.
- Which sensors follow the camera (IMU, lidar), and which topics do algorithm teams expect?
- Which computer is the recorded reference for the performance gate?
- Is the club's written permission needed for a team-internal demo, or only for public release?
