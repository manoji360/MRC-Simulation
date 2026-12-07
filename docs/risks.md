# Risk Register

Updated 2026-12-06. Owners are roles; replace with names where the board lists them.

| Rank | Risk | Owner | Status | Mitigation |
| --- | --- | --- | --- | --- |
| 1 | The Unity-ROS 2 round trip works only when run by hand (project lead, 2026-12-06). The only recorded headless run (Nov 17) never connected to the endpoint, so RFC gate 4 has no automated, recorded pass. | Project lead | Open, reduced | Re-run `unity/run_ros_demo.ps1` with `make osu` running in WSL and keep the result file; if it still fails by week 2 of winter term, find out why the headless run differs from the manual one before considering Gazebo. Pipeline and ROS nodes carry over either way. |
| 2 | Only the project lead has run the simulator end to end (bus factor; RFC gate 1 open). | Project lead | Open | A second teammate follows `README.md`, `unity/README.md` and `ros2/README.md` cold and logs every gap. |
| 3 | CI covers Python only. Unity PlayMode and ROS runs are manual, so regressions in physics can merge unseen. | Quality owner | Open | `pytest -q` passes locally (70 tests) after the 64 missing C# descriptions were added on 2026-12-06; confirm on a CI run. Record PlayMode results under `FeasibilityResults/` per release; evaluate a self-hosted or licensed Unity CI runner. |
| 4 | Physics inputs are assumptions (tyre friction +/-40%, 30 N m torque cap, no suspension springs, locked four-bar joints). The 30 degree ramp currently flips the rover. | Project lead | Open | Measure per `docs/rover-measurement-guide.md`; keep every value in `assumed-data.md` with its source. |
| 5 | Rover assets belong to the OSU Robotics Club; public visibility is not redistribution permission. | Project lead | Open | Keep meshes git-ignored; get written permission before any public release. |
| 6 | Unity editor licence eligibility is unconfirmed. | Project lead | Open | Confirm terms and institutional arrangement before winter handoff; otherwise Gazebo fallback. |
| 7 | Performance with sensors and a 10 minute run is untested; the reference computer is unrecorded. | Project lead | Open | Record the computer; run gate 6 once a camera sensor exists. |
| 8 | Docs drift from code (they described a planning-only repo until 2026-12-06). | Quality owner | Mitigated | `tests/test_repo_status.py` and `doc_coverage.py` in CI; review docs in every pull request. |

## Staging and rollback plan

- **Where changes are exercised.** On a feature branch, locally: `pytest -q`, then for Unity changes `unity/run_feasibility.ps1`, for ROS changes `make test` and `unity/run_ros_demo.ps1`. Results land in `unity/MRC-Rover/FeasibilityResults/`. Plan in place from 2026-12-06.
- **How a bad change is undone.** `main` is protected by the pull-request workflow, so revert the merge commit with `git revert -m 1 <sha>` and push a new pull request. The RFC fallback (Gazebo) is the rollback for the platform decision itself.

## External prerequisites

| Item | Who asked | When asked | Status |
| --- | --- | --- | --- |
| Production target approval (local Unity + ROS 2 demo on a designated workstation, fall week 10) | Project Manager | Planned by 2026-11-15; *date and mentor reply not recorded. TBD* | Pending confirmation |
| Written permission from the OSU Robotics Club for any public release of rover assets | Project lead | Not yet requested | Needed only for public release |
| Unity editor licence eligibility | Project lead | Not yet requested | Open |
| Second teammate reproduces setup (RFC gate 1) | Project lead | Not yet requested | Open |
