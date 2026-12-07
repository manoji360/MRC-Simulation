# MRC Simulation

A Unity-based simulation environment where university rover teams can test autonomy software before field trials. We build the environment: terrain, a drivable rover, and ROS 2 command and feedback topics. We do not build the navigation algorithms. The first user is the Oregon State University Robotics Club, and the first rover is described by its public URDF (`Rover_2026_2027`).

**Status: prototype, not yet a finished simulator.** The Unity physics prototype drives the OSU rover on a test course and a procedural Utah-desert terrain, and ROS 2 can drive it over a TCP bridge: the project lead has run the rover in Unity and driven it from ROS 2 (`make osu`, `/cmd_vel` in, `/odom` out) by hand (2026-12-06). That manual check is **not yet** an automated, recorded run (RFC 0001 gate 4), sensors are **not yet** modelled, and many physics inputs are still assumptions (see [docs/assumed-data.md](docs/assumed-data.md)). Platform choice (Unity 6.3 LTS) is conditionally accepted in [RFC 0001](docs/rfcs/0001-simulation-platform.md).

## What is in the repository

| Folder | What it holds |
| --- | --- |
| `urdf-pipeline/` | Python tool (`mrc-urdf`) that checks, reshapes and rebuilds a URDF so Unity can import it (mesh and articulation limits). Has its own design doc and 48 tests. |
| `unity/MRC-Rover/` | Unity 6.3 LTS project: rover rig, drive chain, test course, desert terrain, mission panel, PlayMode tests. See [unity/README.md](unity/README.md). |
| `ros2/` | ROS 2 Jazzy packages `mrc_waypoint_demo` and `mrc_osu_autonomy`, plus the bridge setup script. See [ros2/README.md](ros2/README.md). |
| `tools/doc_coverage.py` | Fails CI if any Python or C# symbol lacks a description. |
| `tests/` | Repository checks (required docs exist, status claims stay honest, doc coverage). |
| `docs/` | `requirements.md`, `design.md`, `risks.md`, `assumed-data.md`, `code-guide.md`, `rfcs/`. |

Rover meshes belong to the OSU Robotics Club and are **not** committed. `urdf-pipeline/env/generate_input.sh` regenerates them in the git-ignored `urdf-pipeline/input/` folder.

## Quickstart (repository checks)

```bash
git clone https://github.com/manoji360/MRC-Simulation.git
cd MRC-Simulation
python -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
python -m pip install --upgrade pip
python -m pip install -e .[dev]
pytest -q
```

This runs the pipeline tests, the ROS-side controller tests (plain Python, no ROS needed) and the repository checks. It does not launch Unity.

## Running the simulation

Needs Unity `6000.3.28f1` (Unity Hub), and for the ROS side WSL2 with Ubuntu 24.04 and ROS 2 Jazzy.

1. Generate the rover input: `bash urdf-pipeline/env/generate_input.sh`.
2. Import and test in Unity: `powershell -ExecutionPolicy Bypass -File unity\run_feasibility.ps1` (Linux/macOS: `bash unity/run_feasibility.sh`).
3. Open `unity/MRC-Rover`, open `Assets/Scenes/RoverTestEnvironment.unity`, press Play.
4. ROS 2 (in WSL): `make build` once, then `make demo` or `make osu`. Details in [ros2/README.md](ros2/README.md).

## Known gaps

- Setup has not yet been reproduced by a second teammate (RFC gate 1).
- The ROS 2 round trip works when run by hand, but no automated headless run has passed and been recorded (RFC gate 4); the last recorded headless run, on Nov 17, failed.
- CI runs only the Python tests. Unity PlayMode tests run on the lead's workstation, not in CI.
- Tyre friction, wheel torque cap and suspension are assumptions awaiting measurement.
