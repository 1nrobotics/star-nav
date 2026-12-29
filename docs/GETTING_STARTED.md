# Getting Started

How to build Star Nav, run each robot in simulation, run the tests, and find
your way around the repository. The [README](../README.md) says what Star Nav
is; this page says how to use it.

## The robots

One mission and one planner interface drive every robot. The robot type
decides the planner, and the two types share no planner code
([PLANNER_INTERFACE.md](PLANNER_INTERFACE.md)).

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
| Status | [QUADROTOR.md](QUADROTOR.md) | [QUADRUPED.md](QUADRUPED.md) | [HUMANOID.md](HUMANOID.md) |
| Hardware | `hardware/vk180` branch ([Hardware Guide](HARDWARE.md)) | simulation only so far | simulation only |

What is said about EGO-Planner concerns the quadrotor only, and what is said
about the CMU planner the walking robots only. The `main` branch is
simulation-first and hardware-independent; integration with specific onboard
sensors lives on dedicated hardware branches.

## Build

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

If `python3` on your `PATH` is not the system Python (a conda environment, for
example), leave that environment first: ROS needs the system Python.

## Quadrotor, kinematic simulation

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

## Quadrotor, MuJoCo simulation in the browser

```bash
./scripts/setup_mujoco_env.sh                                       # once
roslaunch star_nav_bringup exploration_mujoco.launch use_rviz:=true
```

Open http://localhost:8080 and trigger exploration as above. Add
`sensor:=lidar` to avoid obstacles with a 360° lidar instead of the depth
camera ([Obstacle Sensors](SENSORS.md)). See
[mujoco_sim/README.md](../mujoco_sim/README.md).

## Quadruped (Lite3) in MuJoCo

```bash
./scripts/setup_mujoco_env.sh --lite3                               # once: model + policy
./scripts/fetch_cmu_paths.sh                                        # once: the CMU planner's paths
roslaunch star_nav_bringup exploration_lite3.launch use_rviz:=true   # house, lidar
```

Trigger exploration as above; `world:=forest` walks the pillar forest. See
[QUADRUPED.md](QUADRUPED.md).

`planner:=lite` walks it with the lite planner instead: Star Nav's own small
planner, which needs no paths and also runs under ROS 2
([planner/lite/README.md](../planner/lite/README.md)).

## Humanoid (Booster T1) in MuJoCo

```bash
./scripts/setup_mujoco_env.sh --t1                                  # once: model + policy
./scripts/fetch_cmu_paths.sh                                        # once: the CMU planner's paths
roslaunch star_nav_bringup exploration_t1.launch use_rviz:=true      # house, lidar
```

The same mission and planner on a 1.2 m humanoid. See
[HUMANOID.md](HUMANOID.md).

## Quadruped with an arm (Unitree AS2) in MuJoCo

```bash
./scripts/setup_mujoco_env.sh --as2                                 # once: model + policy
./scripts/fetch_cmu_paths.sh                                        # once: the CMU planner's paths
roslaunch star_nav_bringup exploration_as2.launch use_rviz:=true     # house, lidar
```

The same mission and planner; one policy moves the legs and the arm. It
navigates only: nothing commands the arm yet. See
[QUADRUPED.md](QUADRUPED.md#the-as2-with-an-arm).

## Humanoid with grippers (Unitree G1) in MuJoCo

```bash
./scripts/setup_mujoco_env.sh --g1                                  # once: model + policy
cd mujoco_sim
.venv/bin/python -m star_nav_mujoco.fetch --seeds 0 --record g1.mp4  # takes a bottle from table to table (no ROS)
```

With the planner (once: `./scripts/fetch_cmu_paths.sh`) it does that in the
house, from one room to another, and walks the waypoint mission as the other
robots do:

```bash
roslaunch star_nav_bringup exploration_g1.launch explore:=fetch   # seed:=2: other places
rostopic pub -1 /exploration/trigger geometry_msgs/PoseStamped '{}'  # in another terminal: go
roslaunch star_nav_bringup exploration_g1.launch use_rviz:=true   # the waypoint mission
```

See [HUMANOID.md](HUMANOID.md#fetching-in-the-house).

## Autonomous exploration (no waypoints)

```bash
roslaunch star_nav_bringup exploration_lite3.launch explore:=frontier   # the Lite3 maps the house itself
roslaunch star_nav_bringup exploration_mujoco.launch explore:=frontier  # the quadrotor maps the area round its start
```

Trigger it as above. The robot maps the area and returns to where it
started ([QUADRUPED.md](QUADRUPED.md), [QUADROTOR.md](QUADROTOR.md)).

## Command it from a browser

The operator's console, next to any running simulation: a web page (and the
same calls over gRPC) to start the mission, send waypoints from the map,
watch the robot and its camera, and drive it by hand.

```bash
sudo apt install python3-grpcio python3-grpc-tools                      # once (rosdep installs them too)
roslaunch star_nav_bringup exploration_lite3.launch camera_rate:=10      # one terminal; camera_rate: the camera's images
roslaunch star_nav_console console.launch                                # another
```

Then open http://localhost:8090. [CONSOLE.md](CONSOLE.md) has the calls,
what it does with each type of robot and its limits.

## Under ROS 2

Every robot, the console and RViz also run under ROS 2 Humble, from the
same launch files. The computer needs Docker, not ROS 2:
`scripts/ros2/run.sh` builds a container and runs a command in it. The
quadrotor in its kinematic simulation:

```bash
./scripts/ros2/run.sh build --packages-up-to star_nav_bringup star_nav_console               # once, and after a change
./scripts/ros2/run.sh ros2 launch star_nav_bringup exploration_sim.launch.py use_rviz:=true   # one terminal
./scripts/ros2/run.sh /ws/src/star-nav/scripts/trigger_exploration.sh                         # another: start the mission
```

The walking robots, the MuJoCo simulator, the console, how to watch a
mission and what to do when it does not work: [ROS2.md](ROS2.md).

## Tests

```bash
./scripts/run_local_tests.sh
```

Every mission above as a test without a GUI, grouped by robot type
(`common`, `aerial`, `legged`). Tests run on your machine, not on GitHub;
[TESTING.md](TESTING.md) has the procedure and what each step must show.

## Main entry points

```bash
# aerial: the quadrotor
roslaunch star_nav_bringup exploration_sim.launch use_rviz:=true     # kinematic simulation
roslaunch star_nav_bringup exploration_mujoco.launch use_rviz:=true  # MuJoCo simulation
rostest star_nav_bringup sim_smoke.test                              # end-to-end test
rostest star_nav_bringup mujoco_smoke.test                           # end-to-end test, MuJoCo
roslaunch star_nav_bringup exploration_mujoco.launch explore:=frontier # no waypoints: the quadrotor maps the area itself
# legged: the walking robots
roslaunch star_nav_bringup exploration_lite3.launch use_rviz:=true   # Lite3 quadruped (setup_mujoco_env.sh --lite3)
rostest star_nav_bringup lite3_smoke.test                            # end-to-end test, Lite3 in the house
roslaunch star_nav_bringup exploration_lite3.launch planner:=lite    # the same robot with the lite planner (ROS 1 and ROS 2)
roslaunch star_nav_bringup exploration_lite3.launch explore:=frontier # no waypoints: the Lite3 maps the house itself
roslaunch star_nav_bringup exploration_t1.launch use_rviz:=true      # T1 humanoid (setup_mujoco_env.sh --t1)
rostest star_nav_bringup t1_smoke.test                               # end-to-end test, T1 in the house
roslaunch star_nav_bringup exploration_as2.launch use_rviz:=true     # AS2 quadruped with an arm (setup_mujoco_env.sh --as2)
rostest star_nav_bringup as2_smoke.test                              # end-to-end test, AS2 in the house
roslaunch star_nav_bringup exploration_g1.launch use_rviz:=true      # G1 humanoid with grippers (setup_mujoco_env.sh --g1)
rostest star_nav_bringup g1_smoke.test                               # end-to-end test, G1 in the house
rostest star_nav_bringup fetch_smoke.test                            # the G1 takes a bottle from table to table there
# the operator's console, next to any of the above: http://localhost:8090
# (add camera_rate:=10 to a MuJoCo launch for its camera's image)
roslaunch star_nav_console console.launch
# every test, grouped by robot type
./scripts/run_local_tests.sh
```

The same under ROS 2: [above](#under-ros-2).

## Repository layout

- `star_nav_bringup/`: launch files, RViz config and the simulation smoke tests
- `mujoco_sim/`: standalone MuJoCo simulator for the quadrotor, the Lite3 quadruped, the T1 and G1 humanoids and the AS2 quadruped with an arm (Python, no ROS); `experiments/bar_relay/` is a manipulation experiment next to it ([README](../mujoco_sim/experiments/bar_relay/README.md))
- `mujoco_bridge/`: ROS bridge between `mujoco_sim` and the planning stack
- `star_nav_console/`: the operator's console, a web page and a gRPC service: start the mission, send waypoints, watch the robot and its camera, drive it ([CONSOLE.md](CONSOLE.md))
- `planner/`: the planners, one folder each (`ego/`: EGO-Planner for the quadrotor, GPLv3; `cmu/`: the ground version of CMU's local planner, for the walking robots, BSD; `lite/`: the lite planner, a small one of our own for a robot on the floor, which runs under ROS 1 and ROS 2, MIT), and the exploration manager. They sit behind one interface: [PLANNER_INTERFACE.md](PLANNER_INTERFACE.md)
- `utils/`: shared ROS messages and utilities; and, for the quadrotor only, its lightweight simulator (`utils/uav_simulator/`: the random forest, the forest's points near the vehicle as its sensor, a vehicle that follows the planner exactly, and the RViz marker node) and the RViz panel that starts its exploration (`utils/rviz_gcs_plugin/`). The walking robots use neither
- `utils/star_nav_ros/`: what lets one file serve ROS 1 and ROS 2: the calls the C++ nodes make of ROS, on roscpp and on rclcpp, and the reader that starts the ROS 1 launch and test files under ROS 2 ([ROS2.md](ROS2.md))
- `scripts/`: helper scripts: simulator setup, the mission trigger, the local tests, and the ROS 2 container (`scripts/ros2/`)
- `skills/`: task guides for coding agents and contributors, with the scripts their steps run ([skills/README.md](../skills/README.md))
- `site/`: project page, published to GitHub Pages by `.github/workflows/pages.yml`

## Documentation

- [Architecture: the layers, their topics, one source for ROS 1 and ROS 2](ARCHITECTURE.md)
- [Simulation Guide](SIMULATION.md)
- [Operator's console: web page and gRPC](CONSOLE.md)
- [Testing: procedure and what a step must show](TESTING.md)
- [Obstacle Sensors: depth camera or lidar](SENSORS.md)
- [Quadrotor: development status](QUADROTOR.md)
- [Quadruped (Lite3): development status](QUADRUPED.md)
- [Humanoid (T1): development status](HUMANOID.md)
- [Planner interface: one planner per kind of robot](PLANNER_INTERFACE.md)
- [ROS 2: what runs, how to run and watch it, and how one source serves both](ROS2.md)
- [Planning for ground robots: survey notes](GROUND_PLANNING.md)
- [MuJoCo simulator: architecture](SIM_ARCHITECTURE.md)
- [Planning on a SLAM's odometry](EXTERNAL_LOCALIZATION.md)
- [Hardware Guide](HARDWARE.md)
- [Licensing Notes](LICENSES.md)
- [Contributing](../CONTRIBUTING.md)
- [Code of Conduct](../CODE_OF_CONDUCT.md)
- [Security Policy](../SECURITY.md)
- [Citing Star Nav](../CITATION.cff)
- [Open-Source Branch Plan](OPEN_SOURCE_PLAN.md)

Some subpackage READMEs still reflect earlier internal workflows; when in
doubt, prefer the root docs.
