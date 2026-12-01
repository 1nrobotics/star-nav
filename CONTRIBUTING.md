# Contributing

Thanks for helping improve Star Nav.

## Scope

`main` holds the simulation and planning stack and stays hardware-independent.
Sensor-specific integration lives on `hardware/*` branches (see
[docs/HARDWARE.md](docs/HARDWARE.md)).

Please prioritize changes that keep the simulation workflow reproducible and
easy to review.

## Development Setup

Ubuntu 20.04 with ROS Noetic. The repository is the `src` folder of a catkin
workspace:

```bash
git clone https://github.com/1nrobotics/star-nav.git ~/catkin_ws/src
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
roslaunch star_nav_bringup exploration_sim.launch use_rviz:=true
```

The MuJoCo simulator and the walking robots need one more step each
(`./scripts/setup_mujoco_env.sh`, `./scripts/fetch_cmu_paths.sh`): see the
[README](README.md#quick-start).

On another system, or without installing ROS: the Docker image holds all of
this (`docker compose up lite3`, `docker compose run --rm test`; see
[docs/SIMULATION.md](docs/SIMULATION.md#docker)). It is built from your
checkout, so build it again after a change: `docker compose build`.

## Before Opening a PR

- Update user-facing docs when launch commands or prerequisites change,
  including the project page in `site/` (see `site/README.md`).
- Keep package license metadata accurate when moving or importing code.
- Run the tests on your machine and push only when they pass:

  ```bash
  ./scripts/run_local_tests.sh
  ```

  It runs in three groups:

  | Group | For | Steps |
  |---|---|---|
  | `common` | every robot | `bash -n` on the shell scripts, `catkin_make`, the planner interface, `pytest` in `mujoco_sim/` |
  | `aerial` | the quadrotor (EGO-Planner) | EGO's map unit tests, `sim_smoke.test`, `mujoco_smoke.test` (depth camera and lidar), `mujoco_frontier_smoke.test` |
  | `legged` | the Lite3 and the T1 (CMU planner) | `lite3_smoke.test`, `t1_smoke.test` and `frontier_smoke.test`, when the robots are downloaded |

  In Docker the same script is `docker compose build && docker compose run
  --rm test`, with the same arguments.

  It prints a summary and exits non-zero when a step fails. While you work,
  run the group of the code you change
  (`./scripts/run_local_tests.sh common aerial`); before you push, run
  everything. [docs/TESTING.md](docs/TESTING.md) has the procedure, what each
  step must show to pass, and what to do when a mission fails in one run and
  passes in the next.
- Say which robot type a change or a fault concerns. Notes on EGO-Planner go
  to [docs/QUADROTOR.md](docs/QUADROTOR.md), notes on the CMU planner and the
  walking policies to [docs/QUADRUPED.md](docs/QUADRUPED.md) and
  [docs/HUMANOID.md](docs/HUMANOID.md).

No test runs on GitHub when you push or open a pull request. The project page
is deployed when `site/` changes on `main`.

## Style

- Use the repository `.editorconfig` defaults.
- Use `.clang-format` for C++ changes when reformatting touched code.
- Avoid drive-by reformatting in unrelated files.

## Licensing

By contributing, you agree that your changes are distributed under the
repository's published licensing terms. See
[docs/LICENSES.md](docs/LICENSES.md) for the mixed
license structure of this repository.
