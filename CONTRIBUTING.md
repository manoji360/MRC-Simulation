# Contributing Guide

This repository holds a working Unity physics prototype of the OSU rover, a URDF preparation pipeline, and ROS 2 packages that drive the rover. It is not yet a finished simulator (see the status in [README.md](README.md)), so documentation must stay accurate about what works and what does not.

## Project direction

The simulation runs in Unity 6.3 LTS (conditionally accepted in [RFC 0001](docs/rfcs/0001-simulation-platform.md)). ROS 2 Jazzy is the interface that autonomy software uses, reached through a TCP bridge. Gazebo Harmonic is the named fallback if the bridge cannot pass its gate.

## Getting started

Clone the repository:

```bash
git clone https://github.com/manoji360/MRC-Simulation.git
cd MRC-Simulation
```

Set up the local Python toolchain used for repository checks:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e .[dev]
pytest -q
```

`pytest -q` covers the Python code only. Unity PlayMode tests and the ROS 2 launch demos need the tools listed in [unity/README.md](unity/README.md) and [ros2/README.md](ros2/README.md).

## Branching and workflow

`main` is the default integration branch. Do not commit directly to `main`.

Use a short-lived branch for each change:

```bash
git switch main
git pull --ff-only
git switch -c <type>/<issue-number>-<short-description>
```

Suggested branch prefixes:

- `feature/`
- `docs/`
- `fix/`
- `refactor/`
- `chore/`

Open a pull request to `main` when the work is ready for review and update the branch from `main` before merge.

## Planning and issue tracking

Every change should be associated with a GitHub Issue. Include:

- the problem being solved or the decision being made
- acceptance criteria or review criteria
- the owner and any blockers
- how the change will be verified

Keep work small enough to review in one iteration.

## Commit messages

Use Conventional Commits:

```text
<type>(<optional-scope>): <short description>
```

Examples:

```text
docs(requirements): draft startup requirements
feat(unity): add prototype scene plan
docs(risk): update project risks
chore(ci): add repository health checks
```

Reference the relevant issue when applicable.

## Testing and validation

Run the Python checks locally:

```bash
pytest -q
```

This runs the URDF pipeline tests, the ROS controller tests, the repository-status checks and `tools/doc_coverage.py`. The last one requires a description (docstring or `/// <summary>`) on every Python and C# symbol, so new code needs documentation before CI passes.

The CI workflow (`.github/workflows/ci.yml`) runs the same `pytest -q` on pull requests and on pushes to `main`. CI does not run Unity or ROS; for changes under `unity/` or `ros2/`, run the matching tests locally and say so in the pull request.

## Definition of done

A change is ready to merge when:

- the issue or task is completed and reviewed
- the relevant documentation reflects the current state accurately
- the test suite still passes
- no secrets or restricted materials are committed
- at least one teammate has reviewed the change

Simulation-level tests (Unity PlayMode, ROS round trip) are run by the author before review and are not yet automated in CI. Closing that gap is tracked in [docs/risks.md](docs/risks.md).

## Contribution expectations

All team members should contribute through clear, reviewable updates. Docs must match the code: do not claim a passing gate, a deployment or a measured value that has no result file or commit behind it. Never commit the OSU rover meshes or other restricted material.
