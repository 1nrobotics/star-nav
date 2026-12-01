# Star Nav

Star Nav is a ROS Noetic navigation stack for **drones and legged robots**:
a waypoint exploration manager and a local planner for each kind of robot
(EGO-Planner flies the quadrotor, the ground version of CMU's local planner
walks the legged robots), with simulators to develop and test them. One mission and one
planner interface drive every robot:

| | Quadrotor | Quadruped (DeepRobotics Lite3) | Humanoid (Booster T1) |
| --- | --- | --- | --- |
| Robot type | `aerial` | `legged` | `legged` |
| Simulation | kinematic, or MuJoCo 4 with flight dynamics | MuJoCo 4, walking with DeepRobotics' own policy | MuJoCo 4, walking with Booster Robotics' own policy |
| World | random forest of pillars and rings | furnished house with a ramp and stairs (default), or the forest | the house (taller walls), or the forest |
| Obstacle sensor | forward depth camera or 360° lidar | lidar on its back | lidar on its head |
| Local planner | EGO-Planner | CMU local planner (ground version) | CMU local planner (ground version) |
| Robot-specific parts | SE(3) flight controller in the simulator; `px4ctrl` for PX4 on the hardware branch | velocity command to the walking policy; CMU terrain analysis for ramps and steps | the same as the Lite3 |
| Launch | `exploration_mujoco.launch` | `exploration_lite3.launch` | `exploration_t1.launch` |
| End-to-end test | `sim_smoke.test`, `mujoco_smoke.test` | `lite3_smoke.test` (the robot is downloaded) | `t1_smoke.test` (the robot is downloaded) |
| Page | [quadrotor page](https://1nrobotics.github.io/star-nav/quadrotor.html) | [quadruped page](https://1nrobotics.github.io/star-nav/quadruped.html) | [humanoid page](https://1nrobotics.github.io/star-nav/humanoid.html) |
| Status | [QUADROTOR.md](docs/QUADROTOR.md) | [QUADRUPED.md](docs/QUADRUPED.md) | [HUMANOID.md](docs/HUMANOID.md) |
| Hardware | `hardware/vk180` branch ([Hardware Guide](docs/HARDWARE.md)) | simulation only so far | simulation only |

The robot type decides the planner, and the two types share no planner code:
what is said about EGO-Planner concerns the quadrotor only, and what is said
about the CMU planner the walking robots only
([docs/PLANNER_INTERFACE.md](docs/PLANNER_INTERFACE.md)).

The `main` branch is simulation-first and hardware-independent. Integration
with specific onboard sensors lives on dedicated hardware branches.

![Quadrotor: MuJoCo simulator (left) and RViz (right) during an exploration mission](site/assets/exploration-demo.jpg)

*Quadrotor. Left: the MuJoCo simulator's follow camera. Right: RViz with the
flown path and the planner's occupancy map.*

![Lite3 quadruped: MuJoCo simulator (left) and RViz (right) in the house](site/assets/lite3-house-rviz.jpg)

*Quadruped. Left: Lite3 on the ramp in the MuJoCo house, with its lidar
returns and the planner's path. Right: RViz with the CMU planner's terrain
map (green: ground to walk on; red: walls and furniture) and the path
walked.* A four-minute overview video with narration, the full videos and the
architecture are on the
[project page](https://1nrobotics.github.io/star-nav/) (source in
[`site/`](site/)).

## Status

- Simulation is the recommended entrypoint. The quadrotor and walking-robot
  missions are covered by end-to-end tests, run locally before pushing:
  `./scripts/run_local_tests.sh`, in the groups `common`, `aerial` and
  `legged` ([docs/TESTING.md](docs/TESTING.md)).
- The repository contains mixed licensing inherited from upstream components.
  Start with [docs/LICENSES.md](docs/LICENSES.md).

## Quick Start

Two ways to run it: in Docker, which needs neither ROS nor a GPU on the
machine (run on Linux so far; Windows and macOS are untested); or in a ROS
workspace on Ubuntu 20.04.

### In Docker

It needs Docker with Compose v2 (Docker Desktop has both) and a browser:

```bash
git clone https://github.com/1nrobotics/star-nav.git
cd star-nav
docker compose up lite3
```

The first run builds the image (about 5 minutes; 5 GB). When the log shows
the address, open http://localhost:8080: the Lite3 walks its mission through
the house, with what its lidar sees and the planner's path. `Ctrl+C` stops
it.

| Command | Simulation | Open |
|---|---|---|
| `docker compose up lite3` | Lite3 quadruped in the house, MuJoCo | http://localhost:8080 |
| `docker compose up t1` | T1 humanoid in the house, MuJoCo | http://localhost:8080 |
| `docker compose up quadrotor` | quadrotor in the pillar forest, MuJoCo | http://localhost:8080 |
| `docker compose up quadrotor-kinematic` | quadrotor, kinematic simulation | http://localhost:6080 (RViz) |

One simulation at a time. `docker compose run --rm test` runs the tests.
RViz next to the MuJoCo viewer, launch arguments such as `explore:=frontier`
and a shell in the image: [docs/SIMULATION.md](docs/SIMULATION.md#docker).

### In a ROS workspace

Ubuntu 20.04 with ROS Noetic. The repository is the `src` folder of a catkin
workspace:

```bash
git clone https://github.com/1nrobotics/star-nav.git ~/catkin_ws/src
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
cd src                                 # the commands below start here
```

### Quadrotor, kinematic simulation

Terminal 1:

```bash
roslaunch star_nav_bringup exploration_sim.launch use_rviz:=true
```

Terminal 2:

```bash
./scripts/trigger_exploration.sh
```

Instead of the trigger script you can also press **Start Exploration** in the
RViz GCS panel. To customize the search area:

```bash
roslaunch star_nav_bringup exploration_sim.launch exploration_width:=12 exploration_height:=12 line_spacing:=4
```

`rostest star_nav_bringup sim_smoke.test` flies the same mission without any
GUI and fails if a waypoint is missed.

### Quadrotor, MuJoCo simulation in the browser

```bash
./scripts/setup_mujoco_env.sh                                       # once
roslaunch star_nav_bringup exploration_mujoco.launch use_rviz:=true
```

Open http://localhost:8080 and trigger exploration as above. Add
`sensor:=lidar` to avoid obstacles with a 360° lidar instead of the depth
camera ([Obstacle Sensors](docs/SENSORS.md)). See
[mujoco_sim/README.md](mujoco_sim/README.md).

### Quadruped (Lite3) in MuJoCo

```bash
./scripts/setup_mujoco_env.sh --lite3                               # once: model + policy
./scripts/fetch_cmu_paths.sh                                        # once: the CMU planner's paths
roslaunch star_nav_bringup exploration_lite3.launch use_rviz:=true   # house, lidar
```

Trigger exploration as above; `world:=forest` walks the pillar forest. See
[docs/QUADRUPED.md](docs/QUADRUPED.md).

### Humanoid (Booster T1) in MuJoCo

```bash
./scripts/setup_mujoco_env.sh --t1                                  # once: model + policy
./scripts/fetch_cmu_paths.sh                                        # once: the CMU planner's paths
roslaunch star_nav_bringup exploration_t1.launch use_rviz:=true      # house, lidar
```

The same mission and planner on a 1.2 m humanoid. See
[docs/HUMANOID.md](docs/HUMANOID.md).

### Tests

```bash
./scripts/run_local_tests.sh
```

Every mission above as a test without a GUI, grouped by robot type
([docs/TESTING.md](docs/TESTING.md)).

## Documentation

- [Simulation Guide](docs/SIMULATION.md)
- [Testing: procedure and what a step must show](docs/TESTING.md)
- [Obstacle Sensors: depth camera or lidar](docs/SENSORS.md)
- [Quadrotor: development status](docs/QUADROTOR.md)
- [Quadruped (Lite3): development status](docs/QUADRUPED.md)
- [Humanoid (T1): development status](docs/HUMANOID.md)
- [Planner interface: one planner per kind of robot](docs/PLANNER_INTERFACE.md)
- [Planning for ground robots: survey notes](docs/GROUND_PLANNING.md)
- [MuJoCo simulator: architecture](docs/SIM_ARCHITECTURE.md)
- [Hardware Guide](docs/HARDWARE.md)
- [Licensing Notes](docs/LICENSES.md)
- [Contributing](CONTRIBUTING.md)
- [Code of Conduct](CODE_OF_CONDUCT.md)
- [Security Policy](SECURITY.md)
- [Citing Star Nav](CITATION.cff)
- [Open-Source Branch Plan](docs/OPEN_SOURCE_PLAN.md)

## Repository Layout

- `star_nav_bringup/`: launch files, RViz config and the simulation smoke tests
- `mujoco_sim/`: standalone MuJoCo simulator for the quadrotor, the Lite3 quadruped and the T1 humanoid (Python, no ROS)
- `mujoco_bridge/`: ROS bridge between `mujoco_sim` and the planning stack
- `planner/`: the planners, one folder each (`ego/`: EGO-Planner for the quadrotor, GPLv3; `cmu/`: the ground version of CMU's local planner, for the walking robots, BSD), and the exploration manager. They sit behind one interface: [docs/PLANNER_INTERFACE.md](docs/PLANNER_INTERFACE.md)
- `uav_simulator/`: simulation, mapping, and local sensing components
- `rviz_gcs_plugin/`: RViz panel to trigger and monitor exploration
- `utils/`: shared ROS messages and utilities
- `scripts/`: helper scripts: simulator setup, the mission trigger, the local tests
- `docker-compose.yml`, `docker/`: the image with every simulation and test, and one service for each ([docs/SIMULATION.md](docs/SIMULATION.md#docker))
- `skills/`: task guides for coding agents and contributors, with the scripts their steps run ([skills/README.md](skills/README.md))
- `site/`: project page, published to GitHub Pages by `.github/workflows/pages.yml`

## Main Entry Points

```bash
# in Docker: lite3, t1, quadrotor or quadrotor-kinematic
docker compose up lite3
# aerial: the quadrotor
roslaunch star_nav_bringup exploration_sim.launch use_rviz:=true     # kinematic simulation
roslaunch star_nav_bringup exploration_mujoco.launch use_rviz:=true  # MuJoCo simulation
rostest star_nav_bringup sim_smoke.test                              # end-to-end test
rostest star_nav_bringup mujoco_smoke.test                           # end-to-end test, MuJoCo
roslaunch star_nav_bringup exploration_mujoco.launch explore:=frontier # no waypoints: the quadrotor maps the area itself
# legged: the walking robots
roslaunch star_nav_bringup exploration_lite3.launch use_rviz:=true   # Lite3 quadruped (setup_mujoco_env.sh --lite3)
rostest star_nav_bringup lite3_smoke.test                            # end-to-end test, Lite3 in the house
roslaunch star_nav_bringup exploration_lite3.launch explore:=frontier # no waypoints: the Lite3 maps the house itself
roslaunch star_nav_bringup exploration_t1.launch use_rviz:=true      # T1 humanoid (setup_mujoco_env.sh --t1)
rostest star_nav_bringup t1_smoke.test                               # end-to-end test, T1 in the house
# every test, grouped by robot type
./scripts/run_local_tests.sh
```

## Notes for Public Users

- Some subpackage READMEs still reflect earlier internal workflows; when in
  doubt, prefer the root docs in this branch.
