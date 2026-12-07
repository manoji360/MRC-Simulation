# AGENTS.md

This file points at the shared project docs. Use [CONTRIBUTING.md](CONTRIBUTING.md) for the contribution workflow and verification commands, [README.md](README.md) for the quickstart, and [docs/design.md](docs/design.md) for the architecture.

## Current project status

A Unity 6.3 LTS prototype exists: a URDF preparation pipeline (`urdf-pipeline/`), a Unity project with the OSU rover, test course and desert (`unity/MRC-Rover/`), and ROS 2 Jazzy packages (`ros2/`). It is not a finished simulator: the ROS 2 round trip works by hand (`make osu` with the Unity scene) but no automated headless run has been recorded as passing (RFC 0001 gate 4), there are no sensors, and many physics values are assumptions. See [docs/rfcs/0001-simulation-platform.md](docs/rfcs/0001-simulation-platform.md) and [docs/risks.md](docs/risks.md).

## Tooling and runtime direction

Unity is the simulation platform (conditionally accepted); ROS 2 Jazzy under WSL2 is the interface. Gazebo Harmonic is only the fallback if the bridge cannot pass gate 4 in an automated run. Every Python and C# symbol needs a description (`tools/doc_coverage.py` runs in CI). Never commit OSU rover meshes.

## Required files

For a working repository checkpoint, keep these files accurate and consistent:

- [README.md](README.md)
- [CONTRIBUTING.md](CONTRIBUTING.md)
- [docs/requirements.md](docs/requirements.md)
- [docs/design.md](docs/design.md)
- [docs/risks.md](docs/risks.md)
- [.github/workflows/ci.yml](.github/workflows/ci.yml)

Do not claim a passing gate, a deployment or a measured value unless a result file or commit backs it.
