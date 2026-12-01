# Simulation Guide

This is the recommended way to evaluate and develop Star Nav.

## What You Get

The simulation flow launches:

- procedural map generation
- the EGO planner stack (quadrotor), or CMU's local planner (walking robots)
- a simulated robot: a quadrotor (depth camera or lidar), or in MuJoCo the
  Lite3 quadruped or the T1 humanoid (lidar; see the
  [MuJoCo Simulator](#mujoco-simulator) section below,
  [QUADRUPED.md](QUADRUPED.md) and [HUMANOID.md](HUMANOID.md))
- the exploration manager
- optional RViz visualization

No flight controller, robot or sensor hardware is required.

Two simulators are available behind the same ROS topics:

| | Kinematic (`exploration_sim.launch`) | MuJoCo (`exploration_mujoco.launch`) |
| --- | --- | --- |
| Vehicle | follows the planner command exactly | rigid-body dynamics, motor lag, SE(3) flight controller |
| Depth camera | CPU point-cloud rendering | OpenGL rendering (EGL or OSMesa) |
| Collisions | not detected | counted on `/mujoco/contacts` |
| Visualisation | RViz | browser (http://localhost:8080) and RViz |
| Clock | wall time | simulation time (`/clock` from the bridge) |
| Obstacle sensor | depth camera | depth camera or 360° lidar (`sensor:=lidar`) |
| Requirements | ROS Noetic | ROS Noetic + Python >= 3.11 |

The kinematic simulator is the quickest check of planner logic; MuJoCo shows
how well the plan can actually be flown.

Both run in [Docker](#docker) on any system, or in a
[ROS workspace](#build) on Ubuntu 20.04.

## Docker

The whole of this guide also runs in a container, without ROS on the machine:
one image holds ROS Noetic, the built workspace, the MuJoCo simulator with
its Python, and the walking robots' models, policies and planner paths. It
needs Docker with Compose v2 (Docker Desktop has both) and a browser; no
GPU, no X server.

So far it was run on Linux on an amd64 processor only. Windows and macOS
have not been tried. On an Apple Silicon Mac the image is built for arm64:
the base image, the ROS packages and the Python packages all exist for it,
but that build has not been run either. If it fails on your system, please
open an issue with the log.

```bash
git clone https://github.com/1nrobotics/star-nav.git
cd star-nav
docker compose up lite3
```

The first run builds the image, which needs the network: about 5 minutes
and 5 GB of disk on a desktop with a fast connection. After that a
simulation is ready about 15 seconds after the command. It prints where to
look, and the mission starts by itself:

| Service | Simulation | Open |
|---|---|---|
| `lite3` | `exploration_lite3.launch`: Lite3 in the house, MuJoCo | http://localhost:8080 |
| `t1` | `exploration_t1.launch`: T1 in the house, MuJoCo | http://localhost:8080 |
| `quadrotor` | `exploration_mujoco.launch`: quadrotor in the forest, MuJoCo | http://localhost:8080 |
| `quadrotor-kinematic` | `exploration_sim.launch`: quadrotor, kinematic | http://localhost:6080 (RViz) |

Port 8080 is the MuJoCo simulator's viewer: the robot, what its lidar sees,
the planner's path, the frontiers. Port 6080 is RViz, on a desktop inside
the container that the browser opens (noVNC). `Ctrl+C` stops a simulation;
`docker compose down` removes its container. Run one simulation at a time:
they use the same ports.

```bash
RVIZ=1 docker compose up lite3            # RViz as well, on http://localhost:6080
START=manual docker compose up lite3      # do not start the mission
docker compose exec lite3 ./scripts/trigger_exploration.sh    # start it (again), from a second terminal
VIEWER_PORT=8081 docker compose up lite3  # the viewer on another port of the host (RVIZ_PORT for RViz)
```

In Windows PowerShell set a variable first (`$env:RVIZ = "1"`), then run the
command. RViz is drawn without a GPU and takes two to three processor
cores, which is why the MuJoCo services leave it out unless asked; its **Start
Exploration** button starts a mission as on a host.

Launch arguments go after the service's name, with `run` in place of `up`:

```bash
docker compose run --rm --service-ports lite3 explore:=frontier
docker compose run --rm --service-ports lite3 world:=rooms seed:=7 explore:=frontier
docker compose run --rm --service-ports quadrotor sensor:=lidar
```

Everything else in this guide runs in a shell in the image, which starts in
the repository's folder with ROS set up:

```bash
docker compose run --rm shell
rostest star_nav_bringup sim_smoke.test                      # for example
skills/room-worlds/scripts/explore.py --seeds 1-3
```

The tests ([TESTING.md](TESTING.md)), all of them or a group or a step:

```bash
docker compose run --rm test
docker compose run --rm test common legged
docker compose run --rm shell ls /tmp/star_nav_tests         # their logs, kept in a volume
```

The image holds a copy of the source: after a change, `docker compose build`
(about a minute when only the ROS packages changed), or
`docker compose up --build lite3`. The ports are published to the machine
itself only (127.0.0.1): neither page asks for a password. The image is not
published; it is built from the checkout, and the models it downloads keep
their own licenses ([LICENSES.md](LICENSES.md)).

## Build

Without Docker: Ubuntu 20.04 with ROS Noetic. The repository is the `src`
folder of a catkin workspace:

```bash
git clone https://github.com/1nrobotics/star-nav.git ~/catkin_ws/src
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
cd src                                 # the commands below start here
```

If `python3` on your `PATH` is not the system Python (for example a conda
environment), the nodes cannot import `rospy`; deactivate that environment
first.

## Headless Test

```bash
rostest star_nav_bringup sim_smoke.test
```

The test triggers the default 9 m x 9 m mission in the kinematic simulator
and checks that:

- the exploration FSM reaches `FINISH`
- all 12 waypoints are reached without a waypoint timeout
- the flown path covers at least 80% of the exploration area

It exits non-zero on failure.

`./scripts/run_local_tests.sh` runs this test and all the others, grouped by
robot type (`common`, `aerial` for the quadrotor, `legged` for the walking
robots); see [TESTING.md](TESTING.md) for the procedure and what each test
must show. Tests are run locally: nothing runs on GitHub when you push.

## MuJoCo Simulator

It needs any Python >= 3.11 next to ROS Noetic; `setup_mujoco_env.sh`
creates its environment in `mujoco_sim/.venv`:

```bash
./scripts/setup_mujoco_env.sh
roslaunch star_nav_bringup exploration_mujoco.launch use_rviz:=true
rostest star_nav_bringup mujoco_smoke.test          # headless test
```

Open http://localhost:8080 for the 3D view and trigger exploration as
[below](#3-trigger-waypoint-exploration). The headless test runs the same
mission as the kinematic test and additionally fails if the quadrotor touches
an obstacle.

Obstacle sensor: the planner uses the forward depth camera by default; add
`sensor:=lidar` for a 360° lidar. How the two inputs differ and how their
accuracy is checked: [SENSORS.md](SENSORS.md).

```bash
roslaunch star_nav_bringup exploration_mujoco.launch use_rviz:=true sensor:=lidar
rostest star_nav_bringup mujoco_smoke.test sensor:=lidar
```

The lidar is an ideal spinning one with evenly spaced beams by default
(`lidar:=uniform`). `lidar:=mid360` imitates Livox's Mid-360 instead: its
non-repetitive pattern (200,000 points per second, elevations −7° … 52°; the
beam table is Livox's, MIT, downloaded, not committed) and its range. Each
robot mounts the sensor its own way (the T1 carries the Mid-360 tilted 30°
nose-down); `--lidar-pitch` in `sim_args` overrides the tilt:

```bash
./scripts/setup_mujoco_env.sh --mid360
rostest star_nav_bringup mujoco_smoke.test sensor:=lidar lidar:=mid360
rostest star_nav_bringup lite3_smoke.test lidar:=mid360 sim_args:="--lidar-pitch 30"
```

Quadruped: the same stack on DeepRobotics' Lite3, walking with its upstream
velocity policy. By default it walks through a furnished house with a ramp, a
platform and stairs on the mission route, with the lidar on its back. The
model and policy (BSD-3-Clause) are downloaded, not committed:

```bash
./scripts/setup_mujoco_env.sh --lite3
./scripts/fetch_cmu_paths.sh
roslaunch star_nav_bringup exploration_lite3.launch use_rviz:=true
rostest star_nav_bringup lite3_smoke.test                  # house, lidar
rostest star_nav_bringup lite3_smoke.test world:=forest    # pillar forest
```

Without preset waypoints (frontier exploration): the robot keeps a 2D map of
the floor it has seen with the lidar and walks to the nearest border between
seen floor and unseen space until none it can reach is left, then walks
home. `scripts/frontier_explorer.py` replaces the exploration manager; the
map is on `/frontier_explorer/map` (`nav_msgs/OccupancyGrid`) and the
frontiers are the pink spheres in the viewer:

```bash
roslaunch star_nav_bringup exploration_lite3.launch explore:=frontier use_rviz:=true
./scripts/trigger_exploration.sh
rostest star_nav_bringup frontier_smoke.test               # maps the whole house
```

It stays inside the exploration area plus `frontier_margin` (1.5 m). The
T1 takes the same argument (`exploration_t1.launch explore:=frontier`).

In a generated house instead of the fixed one: `world:=rooms seed:=N` gives
one house per seed, 11 m x 11 m, with 2 to 4 rooms, doors, furniture, and a
ramp and steps the robot can walk round
([skills/room-worlds](../skills/room-worlds/SKILL.md)). They are for
frontier exploration; the waypoint mission stays in the fixed house.

```bash
skills/room-worlds/scripts/generate.sh --seed 7 --ascii    # draw house 7; no ROS needed
roslaunch star_nav_bringup exploration_lite3.launch world:=rooms seed:=7 explore:=frontier use_rviz:=true
rostopic pub -1 /exploration/trigger geometry_msgs/PoseStamped "{}"    # in a second terminal
skills/room-worlds/scripts/explore.py --seeds 1-10         # the frontier test in houses 1 to 10
```

The quadrotor maps the pillar forest the same way, flying to each frontier
with EGO-Planner; it uses the lidar for this whatever `sensor` says
([QUADROTOR.md](QUADROTOR.md#frontier-exploration-explorefrontier)):

```bash
roslaunch star_nav_bringup exploration_mujoco.launch explore:=frontier use_rviz:=true
./scripts/trigger_exploration.sh
rostest star_nav_bringup mujoco_frontier_smoke.test        # maps 12 m x 12 m round the start
```

The walking robots are steered by CMU's local planner: terrain analysis, a local planner that picks one of its
pre-computed paths, and a path follower that sends the robot a velocity.
Ramps and low steps are ground to it, not obstacles. Its path set (29 MB,
BSD) is downloaded once by `fetch_cmu_paths.sh`, not committed. It needs the
lidar. The quadrotor flies with the EGO planner. Each kind of robot has one
planner, behind one interface:
[PLANNER_INTERFACE.md](PLANNER_INTERFACE.md). For the planners themselves
see [GROUND_PLANNING.md](GROUND_PLANNING.md).

Development status, measurements and limitations: [QUADRUPED.md](QUADRUPED.md).

Humanoid: Booster Robotics' T1, walking with its upstream velocity policy
(Apache-2.0, downloaded, not committed), through the same house with the
lidar on its head:

```bash
./scripts/setup_mujoco_env.sh --t1
./scripts/fetch_cmu_paths.sh
roslaunch star_nav_bringup exploration_t1.launch use_rviz:=true
rostest star_nav_bringup t1_smoke.test                     # house, lidar
```
Status and limitations: [HUMANOID.md](HUMANOID.md).

Details, options and the bridge protocol: [mujoco_sim/README.md](../mujoco_sim/README.md).

## Interactive Workflow

For the quadrotor in the kinematic simulator; the MuJoCo launch files take
the same steps.

### 1. Build the workspace

See [Build](#build). Rebuild with `catkin_make` after changing C++ code; the
Python nodes and the launch files run from the source tree.

### 2. Launch the simulation

Keep this command running in its own terminal:

```bash
roslaunch star_nav_bringup exploration_sim.launch use_rviz:=true
```

Without `use_rviz:=true` it runs without RViz (the default). To override
exploration area parameters:

```bash
roslaunch star_nav_bringup exploration_sim.launch exploration_width:=12 exploration_height:=12 line_spacing:=4
```

The kinematic simulator draws a new forest on every run and logs its seed
(`seed=N`); pass `map_seed:=N` to fly the same forest again. The spawn point is
always kept clear of obstacles.

### 3. Trigger waypoint exploration

Open a second terminal in the repository root and run:

```bash
./scripts/trigger_exploration.sh
```

or press **Start Exploration** in the RViz GCS panel. The script publishes
one message:

```bash
rostopic pub -1 /exploration/trigger geometry_msgs/PoseStamped "{}"
```

### What RViz shows

- coloured point cloud: the generated forest map (pillars and rings, colour =
  height) and the planner's inflated occupancy map
- blue line: the path the vehicle has flown
- red line: the optimized trajectory currently being executed
- axes marker: the vehicle pose
- GCS panel: start button, exploration area and current position

## Useful Topics

```bash
rostopic echo /exploration/state
rostopic echo /drone_0_planning/pos_cmd
rostopic echo /move_base_simple/goal
```

## Troubleshooting

### RViz does not appear

- Confirm the shell has a display (`echo $DISPLAY`); over SSH, RViz needs X
  forwarding.
- Leave out `use_rviz:=true` first to validate the rest of the stack. The
  MuJoCo simulator's browser view (http://localhost:8080) needs no display.

### Docker

- `port is already allocated`: another program on the host uses the port.
  Take another one: `VIEWER_PORT=8081 docker compose up lite3` (`RVIZ_PORT`
  for RViz).
- The build stops at a download: run the command again. The steps that
  finished are kept.
- The build stops in `catkin_make` with `Killed`: Docker has too little
  memory. The four compile jobs need about 4 GB; give Docker more (Docker
  Desktop: Settings, Resources), or use fewer jobs:
  `docker compose build --build-arg BUILD_JOBS=2`.
- A change to the source does not show: the image holds a copy. Run
  `docker compose build`.

### Exploration does not start

- Confirm the simulation launch is still running.
- Publish the trigger once with `./scripts/trigger_exploration.sh`.
- Check `rostopic echo /exploration/state` for FSM progress.
