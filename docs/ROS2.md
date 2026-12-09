# Star Nav under ROS 2

Star Nav builds and runs under ROS 1 Noetic and under ROS 2 Humble from the
same files: one source for each node, one set of launch files, one set of
tests. This page says what runs under ROS 2 today, how to run it, how it is
done and what is not done.

## What runs

| Part | ROS 1 Noetic | ROS 2 Humble |
|---|---|---|
| `legged`: Lite3 and T1 with the CMU planner (`terrain_analysis`, `local_planner`, the turn guard, the waypoint router, the exploration manager) | yes | yes: `lite3-ros2`, `t1-ros2` |
| `legged`: the lite planner (`planner:=lite`) | yes | yes: `lite3-lite-ros2` |
| `legged`: frontier exploration (`explore:=frontier`) | yes | yes: `frontier-ros2` |
| The MuJoCo simulator's bridge (`mujoco_bridge`) | yes | yes |
| `aerial`: the quadrotor with EGO-Planner (`planner/ego/`), its lightweight simulator (`utils/uav_simulator/`), `utils/pose_utils` | yes | no |
| The operator's console (`star_nav_console`) | yes | no |
| RViz: the configurations and the panel (`utils/rviz_gcs_plugin`) | yes | no: start with `use_rviz:=false` (the default) |

Under ROS 2, `colcon` builds eight packages: `star_nav_ros`,
`quadrotor_msgs`, `star_nav_lite`, `exploration_manager`, `local_planner`,
`terrain_analysis`, `mujoco_bridge` and `star_nav_bringup`
(`--packages-up-to star_nav_bringup`). The others have no ROS 2 build yet.

The MuJoCo simulator (`mujoco_sim/`) has no ROS in it and is the same
program under both.

## Run it

On a computer without ROS 2 (this repository is developed on Ubuntu 20.04
with ROS 1), the ROS 2 side runs in a container; the simulator runs on the
computer itself, as under ROS 1. It needs Docker and, the first time, the
network (the image is built from `scripts/ros2/Dockerfile`).

```bash
./scripts/setup_mujoco_env.sh --lite3 --t1    # once: the simulator's environment and the robots
./scripts/fetch_cmu_paths.sh                  # once: the CMU planner's paths
./scripts/ros2/run.sh build --packages-up-to star_nav_bringup   # colcon build, in the container
```

A mission, in three terminals:

```bash
# 1: the simulator, on this computer
./star_nav_bringup/scripts/mujoco_sim.sh --robot lite3 --world house --seed 1 --map-size 50.0 50.0 --sensor lidar --lidar-model uniform
# 2: the nodes, in the container
STAR_NAV_ROS2_DOCKER="-v ${HOME}/.cache/star_nav/cmu_paths:/cmu_paths:ro -e STAR_NAV_CMU_PATHS_DIR=/cmu_paths" \
  ./scripts/ros2/run.sh ros2 launch star_nav_bringup exploration_lite3.launch.py start_sim:=false
# 3: start the mission
./scripts/ros2/run.sh /ws/src/star-nav/scripts/trigger_exploration.sh
```

`exploration_t1.launch.py` is the T1 (`--robot t1` for the simulator). The
arguments are those of the ROS 1 launch files: `planner:=lite`,
`explore:=frontier`, `world:=forest`.

The tests:

```bash
./scripts/run_local_tests.sh build-ros2 lite3-ros2 t1-ros2 frontier-ros2
```

On a computer with ROS 2 Humble (Ubuntu 22.04), the packages the Dockerfile
installs with apt are what the build needs; put this repository in the
`src/` of a colcon workspace and build it as above without `run.sh`. This
has not been run: every result on this page is from the container.

## How it is done

One rule: a file is written once. Nothing below is a second copy of a node,
a launch file or a test for the other ROS.

| What | Where | How |
|---|---|---|
| C++ nodes | `utils/star_nav_ros` (namespace `snr`) | A header with the calls the nodes make of ROS: `snr::init`, `snr::Node` with `advertise`, `subscribe`, `timer`; `snr::param`; `snr::now`; `SNR_INFO`. Two files with the same names, `ros2/include/star_nav_ros/ros.h` on rclcpp and `ros1/include/star_nav_ros/ros.h` on roscpp; the build gives a node the one of the ROS it is built for |
| Messages in C++ | `utils/star_nav_ros/ros1/include` | A node names a message as ROS 2 does (`nav_msgs::msg::Odometry`, `<nav_msgs/msg/odometry.hpp>`). Under ROS 1 a small header gives that name to the ROS 1 type; `ros1/make_shims.py` writes those headers |
| Python nodes and tests | `planner/lite/star_nav_lite/rosio` | The bus: `bus.param`, `subscribe(kind, topic, callback)`, `advertise(kind, topic)`, `timer`, `log`, `spin`. A node gets and gives plain values (`Odom`, `Pose`, `Cloud`, `Map`, ...), not messages; `ros1.py` is rospy, `ros2.py` is rclpy |
| Build | each package's `CMakeLists.txt` and `package.xml` | One `CMakeLists.txt` with an ament half and a catkin half (`$ENV{ROS_VERSION}`); `package.xml` format 3 with `condition="$ROS_VERSION == 1"` or `== 2` on what differs |
| Launch files | `star_nav_ros.roslaunch` (`utils/star_nav_ros/python`) | ROS 2's launch starts the ROS 1 launch files: the reader turns `<node>`, `<param>`, `<rosparam>`, `<remap>`, `<include>`, `<group>`, `<arg>` and the `$(...)` substitutions into ROS 2 launch actions. A robot's `.launch.py` is three lines that name its `.launch` file |
| Tests | `star_nav_ros.rostest` | The ROS 1 `.test` files, run under ROS 2: `python3 -m star_nav_ros.rostest star_nav_bringup lite3_smoke.test`. The test programs are on the bus, so they are the same files too |

What differs between the two, and what the layers do about it:

- **Parameters.** ROS 1 has one tree of parameters for all nodes; ROS 2
  gives each node its own. The launch reader writes each node a parameter
  file with what the launch file gives it; `fsm/replan_time` becomes
  `fsm.replan_time`. `/use_sim_time` goes to every node.
- **Latched topics.** Under ROS 2 the subscriber has to ask for the last
  message too (`latched=True` on the bus, `snr::Qos::Latched` in C++), and a
  subscriber that asks gets nothing from a publisher that does not latch.
- **Lists as parameters.** ROS 2 wants every element of one type: the
  reader makes a list of whole numbers and decimals all decimals, leaves an
  empty list out (the node's default holds) and refuses other mixtures.
- **Sensor topics** are subscribed best-effort (`sensor=True`,
  `snr::Qos::Sensor`), which takes from both kinds of publisher.
- **Callbacks in Python**: rospy runs them in threads, the ROS 2 bus runs
  them in `spin()` and `wait()` only. A node on the bus waits with
  `bus.wait()`, never with `time.sleep()`.

To move another C++ file to the layer, `scripts/ros2/port_cpp.py file.cpp`
does the renaming that has one answer and lists what is left for a person.

## Compatibility with ROS 1

ROS 1 is not a second target that follows later: every file above is built
and tested under ROS 1 first, with the steps that were there before
(`./scripts/run_local_tests.sh`), and the ROS 2 steps run the same missions
with the same limits. Under ROS 1 nothing changes for who uses Star Nav: the
same `roslaunch` and `rostest` commands, the same topics, the same
parameters.

A change to a file both run is tested under both: for the walking robots,
`common legged` covers it (`lite3` and `lite3-ros2`, `t1` and `t1-ros2`,
`frontier` and `frontier-ros2`, `lite3-lite` and `lite3-lite-ros2`).

## Results

Each line is one run unless it says otherwise; none of these is a repeat
measurement.

| Step | Under | Result |
|---|---|---|
| `lite3_smoke.test` (Lite3, house, CMU planner), 2026-12-09 | ROS 2 Humble | Passed: 12/12 waypoints, 0 contacts, 159 s; every process ended cleanly |
| `t1_smoke.test` (T1, house, CMU planner), 2026-12-09 | ROS 2 Humble | Passed: 12/12 waypoints, 0 contacts, peak height 0.88 m, 184 s |
| `frontier_smoke.test` (Lite3, house, no waypoints), 2026-12-09 | ROS 2 Humble | Passed: 18 frontiers, 98.6 % of the house seen, 81 s, back within 0.23 m of the start, 0 contacts |

## Not done

- **The quadrotor**: EGO-Planner and the lightweight simulator are ROS 1
  only.
- **The console** (`star_nav_console`): ROS 1 only.
- **RViz**: no ROS 2 configuration; the panel that starts the mission is a
  ROS 1 plugin. Under ROS 2 the mission is started with
  `scripts/trigger_exploration.sh`.
- **ROS 2 without a container**: not run. The simulator is started from the
  launch file (`start_sim:=true`, the default) only where the simulator's
  environment is on the same computer as ROS 2; in the container it is not,
  hence `start_sim:=false` above.
- **ROS 2 Jazzy**: the lite planner alone was tested there
  ([QUADRUPED.md](QUADRUPED.md)); the whole build was not.
- **Launch files**: the reader knows what Star Nav's launch files use. What
  it does not know it refuses with an error that names the file, and does
  not guess: a tag other than those above (`<machine>`), a `<param>` that
  reads a file or runs a command, a `<rosparam>` command other than `load`,
  a list of mixed types.
- **The Python bus lives in the lite planner's package**
  (`star_nav_lite.rosio`), and `star_nav_bringup` depends on that package
  for it. It belongs in `star_nav_ros`; moved it is not yet.
