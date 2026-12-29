# AGENTS.md

This repository is being prepared as an open-source branch. Any coding agent
working here should optimize for a clean public contributor experience.

## Priorities

1. Keep the simulation workflow easy to discover and easy to run.
2. Keep `main` hardware-independent; sensor-specific code belongs on
   `hardware/*` branches (see docs/HARDWARE.md).
3. Preserve and clarify upstream licensing instead of simplifying it away.
4. Prefer small, reviewable cleanup steps over broad rewrites.

## Repository Rules

- Do not remove upstream license files from subpackages.
- Do not assume the whole repo is MIT: this repo contains mixed licenses,
  including GPLv3 components from the planning/control stack.
- Keep `README.md` short and written for people: what Star Nav is and does,
  how to try it, where to read on. Commands, the robots' table, the
  repository layout and other details belong in
  [docs/GETTING_STARTED.md](docs/GETTING_STARTED.md) and the docs it links.
- When changing launch behavior, verify the simulation path first.
- Do not add proprietary SDK or sensor-specific dependencies to `main`.
- Keep the two robot types apart: `aerial` (the quadrotor, EGO-Planner) and
  `legged` (Lite3, T1, AS2 and G1, the CMU planner) share no planner code. Say which
  type a change, a test result or a fault concerns, and record it on that
  type's page ([docs/QUADROTOR.md](docs/QUADROTOR.md);
  [docs/QUADRUPED.md](docs/QUADRUPED.md), [docs/HUMANOID.md](docs/HUMANOID.md)).

## Recommended Workflow

1. Read [README.md](README.md), then
   [docs/GETTING_STARTED.md](docs/GETTING_STARTED.md): how to build and run
   every robot, the tests, the repository layout and the main entry points.
2. If the change affects onboarding, update:
   - [docs/GETTING_STARTED.md](docs/GETTING_STARTED.md) (and the README
     only when what Star Nav does changes)
   - [docs/SIMULATION.md](docs/SIMULATION.md)
   - [docs/HARDWARE.md](docs/HARDWARE.md)
   - [CONTRIBUTING.md](CONTRIBUTING.md)
3. If the change affects licensing, update:
   - [LICENSE](LICENSE)
   - [docs/LICENSES.md](docs/LICENSES.md)
4. If the change affects scripted entrypoints, prefer updating the helper
   scripts in `/scripts` so docs stay short.
5. If the change affects a test, a check's limit or a test step, update
   [docs/TESTING.md](docs/TESTING.md).
6. If a guide in [skills/](skills/README.md) covers the task, follow it; if
   the change affects what a guide says or runs, update the guide.

## Validation Expectations

Tests run locally, not on GitHub, with `./scripts/run_local_tests.sh`. Its
steps are in three groups; [docs/TESTING.md](docs/TESTING.md) has the
procedure and what each step must show to pass.

- `common` (every change): shell scripts pass `bash -n`; the workspace
  builds; `python3 -B star_nav_bringup/test/test_planner_interface.py`
  passes (keep the contract of
  [docs/PLANNER_INTERFACE.md](docs/PLANNER_INTERFACE.md)); `pytest` in
  `mujoco_sim/` passes; `python3 -B star_nav_console/test/test_console.py`
  passes; `python3 -B utils/star_nav_ros/test/test_roslaunch.py` and
  `test_rviz.py` next to it pass; the
  workspace builds under ROS 2 (`scripts/ros2/run.sh build --packages-up-to
  star_nav_bringup star_nav_console`, the step `build-ros2`), and
  `test_planner_interface.py`, `test_console.py` and
  `utils/star_nav_ros/test/test_rviz2.py` pass there (the steps
  `launch-ros2`, `console-unit-ros2` and `rviz-ros2`).
- `aerial` (the quadrotor, EGO-Planner): `rostest star_nav_bringup
  sim_smoke.test` and `rostest star_nav_bringup mujoco_smoke.test`, with the
  depth camera and with `sensor:=lidar`, `mujoco_frontier_smoke.test` and
  `rostest star_nav_console console_sim_smoke.test` must pass; and, under
  ROS 2, the same test files run by `python3 -m star_nav_ros.rostest` (the
  steps `sim-ros2`, `mujoco-ros2`, `mujoco-frontier-ros2` and
  `console-sim-ros2`) and EGO's map unit tests by `colcon test` (the step
  `unit-ros2`).
- `legged` (Lite3, T1, AS2 and G1, the CMU planner): `python3 -B
  star_nav_bringup/test/test_turn_guard.py` and `test_waypoint_router.py`
  next to it, `lite3_smoke.test`,
  `t1_smoke.test`, `as2_smoke.test`, `g1_smoke.test`, `fetch_smoke.test`, `frontier_smoke.test` and `rostest star_nav_console
  console_lite3_smoke.test` must pass; and, for the lite planner
  (`planner:=lite`), the tests in `planner/lite/test/`,
  `lite3_smoke.test planner:=lite` and, under ROS 2,
  `planner/lite/test/ros2_mission.sh --mission` (the steps `lite-ros2` and
  `lite3-lite-ros2`); and, under ROS 2, the same test files run by
  `python3 -m star_nav_ros.rostest` (the steps `lite3-ros2`,
  `lite3-lite-smoke-ros2`, `t1-ros2`, `as2-ros2`, `g1-ros2`, `fetch-ros2`, `frontier-ros2` and
  `console-lite3-ros2`) and `test_turn_guard.py` and
  `test_waypoint_router.py` in the ROS 2 container (the step
  `cmu-unit-ros2`).
- Lite planner changes (`planner/lite/`): keep ROS out of `grid.py`,
  `terrain.py` and `navigator.py`, and every ROS call behind
  `star_nav_lite/rosio/`, so that the same files run under ROS 1 and ROS 2.
  A change there is tested under both: `lite3-lite`, and
  `lite3-lite-smoke-ros2` and `lite3-lite-ros2`.
- While working, run `common` and the group of the code you change. Push
  only when the whole script passes.
- A mission that fails in one run: read its log before running it again.
  Run it again only when the log shows a fault listed in
  [docs/TESTING.md](docs/TESTING.md#failures-that-do-not-happen-every-time)
  and the change touches nothing that type of robot runs; report both runs.
- A fix for such a fault is shown by repeated runs
  (`./scripts/run_local_tests.sh --repeat N <step>`), not by one pass.
- One source for ROS 1 and ROS 2 ([docs/ROS2.md](docs/ROS2.md)): a C++ node
  meets ROS through `<star_nav_ros/ros.h>` and a Python node or test through
  the bus (`star_nav_lite.rosio`); no second copy of a node, a launch file
  or a test for the other ROS. What both run is tested under both.
- MuJoCo simulator or bridge changes: keep
  `mujoco_sim/star_nav_mujoco/protocol.py` and `mujoco_bridge/src/protocol.h`
  in sync.
- XML/package metadata: keep package names and launch file references accurate.
- Documentation: make simulation commands copy-pasteable.
- Keep `mujoco_sim/` free of ROS imports; ROS-specific code belongs in
  `mujoco_bridge/`.
