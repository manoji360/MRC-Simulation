# Risk Register

Updated 2026-12-06. Owners are roles; replace with names where the board lists them.

| Rank | Risk | Owner | Status | Mitigation |
| --- | --- | --- | --- | --- |
| 1 | The Unity-ROS 2 round trip works only when run by hand (project lead, 2026-12-06). The only recorded headless run (Nov 17) never connected to the endpoint, so RFC gate 4 has no automated, recorded pass. | Project lead | Open, reduced | Re-run `unity/run_ros_demo.ps1` with `make osu` running in WSL and keep the result file; if it still fails by week 2 of winter term, find out why the headless run differs from the manual one before considering Gazebo. Pipeline and ROS nodes carry over either way. |
| 2 | The partner has set a new next goal, a camera with noise communicating through the bridge, for roughly early February 2027, while RFC gates 1, 4 and 6 are still open and nothing about the camera is decided (early planning). | Project lead | Open | Agree the scope and acceptance criteria with the partner before building; camera first, other sensors after; keep the open gates on the board; record the decision in requirements.md. |
| 3 | Only the project lead has run the simulator end to end with ROS 2 (bus factor; RFC gate 1 open). A roommate has run the Windows build only. | Project lead | Open | A second teammate follows `README.md`, `unity/README.md` and `ros2/README.md` cold and logs every gap. |
| 4 | CI covers Python only. Unity PlayMode and ROS runs are manual, so regressions in physics can merge unseen. | Quality owner | Open | CI passes on every pull request (confirmed 2026-12-06) after the 64 missing C# descriptions were added. Record PlayMode results under `FeasibilityResults/` per release; evaluate a self-hosted or licensed Unity CI runner. |
| 5 | Physics inputs are assumptions (tyre friction +/-40%, 30 N m torque cap, no suspension springs, locked four-bar joints). The 30 degree ramp currently flips the rover. | Project lead | Open | Measure per `docs/rover-measurement-guide.md`; keep every value in `assumed-data.md` with its source. |
| 6 | Camera noise types and values are under discussion and have no measured source; noise that is not grounded in a real camera could make the data unrealistic or misleading for algorithm teams. | Project lead | Open | Make each noise parameter configurable; record every value and its source in assumed-data.md; ask the partner whether a sample from a real rover camera is available to compare against. |
| 7 | Rover assets belong to the OSU Robotics Club; public visibility is not redistribution permission. The walking-skeleton Windows build contains the meshes, with no written permission from the club. | Project lead | Open, contained | Keep meshes git-ignored in the repository. Share the build only through a private, access-restricted download link to named testers; no public release before the repository transfers to the university rover club next term or the club gives written permission (team decision, 2026-12-06). Tell the partner who receives the link. |
| 8 | The team uses the free Unity Personal licence; whether its terms allow this use is unchecked. | Project lead | Open | Read the current Unity editor terms and confirm before winter handoff; otherwise Gazebo fallback. |
| 9 | Performance with sensors and a 10 minute run is untested (the camera work planned for roughly early February 2027 makes this relevant sooner); the reference computer is unrecorded. | Project lead | Open | Record the computer; run gate 6 once a camera sensor exists. |
| 10 | Docs drift from code (they described a planning-only repo until 2026-12-06). | Quality owner | Mitigated | `tests/test_repo_status.py` and `doc_coverage.py` in CI; review docs in every pull request. |

## Staging and rollback plan

- **Where changes are exercised.** On a feature branch, locally: `pytest -q`, then for Unity changes `unity/run_feasibility.ps1`, for ROS changes `make test` and `unity/run_ros_demo.ps1`. Results land in `unity/MRC-Rover/FeasibilityResults/`. Plan in place from 2026-12-06.
- **How a bad change is undone.** `main` is protected by the pull-request workflow, so revert the merge commit with `git revert -m 1 <sha>` and push a new pull request. The RFC fallback (Gazebo) is the rollback for the platform decision itself.

## External prerequisites

| Item | Who asked | When asked | Status |
| --- | --- | --- | --- |
| Production target approval (local Unity + ROS 2 demo on a designated workstation, fall week 10). The team has no mentor; the approver is the project partner, Jared A. Northrop | Project Manager | Partner saw the prototype at the club presentation on 2026-11-28; explicit agreement to the target not yet asked | Pending confirmation |
| Written permission from the OSU Robotics Club for distributing a build containing the rover meshes (the build goes only to named testers by private link; no public release until the transfer or permission). The partner has no formal club role, so ask him who can give it | Project lead | Not yet requested; private link to named testers goes ahead on the team's decision | Open |
| Partner agreement on the camera's acceptance criteria, noise and timeline (discussed at a meeting after the 2026-11-28 presentation; nothing decided) | Project lead | Discussed after the presentation (date not recorded); criteria not yet agreed | Open |
| Unity editor licence eligibility. The team uses the free Unity Personal licence; eligibility under its terms for this use is unchecked | Project lead | Not yet checked | Open |
| Second teammate reproduces setup (RFC gate 1) | Project lead | Not yet requested | Open |
| Install and run of the Windows build on a device outside the team, with a screenshot as evidence | Project lead | Done 2026-12-06 on a roommate's Windows 10 computer; screenshot on the Repo Checkpoint 2 cover | Closed |
