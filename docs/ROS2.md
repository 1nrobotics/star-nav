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
| `aerial`: the quadrotor with EGO-Planner (`planner/ego/`), in its lightweight simulator (`utils/uav_simulator/`) and in MuJoCo, with the depth camera and with the lidar | yes | yes: `sim-ros2`, `mujoco-ros2` |
| `aerial`: frontier exploration (`explore:=frontier`) | yes | yes: `mujoco-frontier-ros2` |
| The operator's console (`star_nav_console`): the gRPC service, the page, the camera's stream | yes | yes: `console-sim-ros2`, `console-lite3-ros2` |
| RViz: the configurations and the panel (`utils/rviz_gcs_plugin`) | yes | no: start with `use_rviz:=false` (the default) |

Under ROS 2, `colcon` builds 19 packages (`--packages-up-to
star_nav_bringup star_nav_console`): `star_nav_ros`, `quadrotor_msgs`,
`star_nav_lite`, `exploration_manager`, `mujoco_bridge`, `star_nav_bringup`
and `star_nav_console`; for the
walking robots `local_planner` and `terrain_analysis`; for the quadrotor
EGO's five (`traj_utils`, `plan_env`, `path_searching`, `bspline_opt`,
`ego_planner`), `pose_utils` and the lightweight simulator's four
(`map_generator`, `poscmd_2_odom`, `local_sensing_node`,
`odom_visualization`). `rviz_gcs_plugin` has no ROS 2 build yet.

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
./scripts/ros2/run.sh build --packages-up-to star_nav_bringup star_nav_console   # colcon build, in the container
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

The quadrotor. Its lightweight simulator is ROS nodes, so nothing runs on
this computer but the container; in MuJoCo it is as for the walking robots,
without the CMU paths:

```bash
# the lightweight simulator: one terminal, then the trigger as above
./scripts/ros2/run.sh ros2 launch star_nav_bringup exploration_sim.launch.py
# MuJoCo: the simulator on this computer, the nodes in the container, then the trigger
./star_nav_bringup/scripts/mujoco_sim.sh --seed 1 --map-size 50.0 50.0 --start 0 0 1.0 --sensor depth
./scripts/ros2/run.sh ros2 launch star_nav_bringup exploration_mujoco.launch.py start_sim:=false
```

With `sensor:=lidar` for the launch file, give the simulator `--sensor
lidar`. What a launch file would start the simulator with:
`./scripts/ros2/run.sh python3 -m star_nav_ros.rostest --args-of mujoco_sim.sh star_nav_bringup mujoco_smoke.test sensor:=lidar`.

The console, next to any of them, in one more terminal
([CONSOLE.md](CONSOLE.md)). The container is on this computer's network, so
the page is at http://localhost:8090 and gRPC on port 50051, as under ROS 1:

```bash
./scripts/ros2/run.sh ros2 launch star_nav_console console.launch.py
```

The tests:

```bash
./scripts/run_local_tests.sh build-ros2 lite3-ros2 t1-ros2 frontier-ros2 console-lite3-ros2          # legged
./scripts/run_local_tests.sh build-ros2 sim-ros2 mujoco-ros2 mujoco-frontier-ros2 console-sim-ros2  # aerial
```

On a computer with ROS 2 Humble (Ubuntu 22.04), the packages the Dockerfile
installs with apt are what the build needs, and the two it installs with pip
(gRPC) what the console needs; put this repository in the
`src/` of a colcon workspace and build it as above without `run.sh`. This
has not been run: every result on this page is from the container.

## How it is done

One rule: a file is written once. Nothing below is a second copy of a node,
a launch file or a test for the other ROS.

| What | Where | How |
|---|---|---|
| C++ nodes | `utils/star_nav_ros` (namespace `snr`) | A header with the calls the nodes make of ROS: `snr::init`, `snr::Node` with `advertise`, `subscribe`, `timer`; `snr::param`; `snr::now`; `SNR_INFO`. Two files with the same names, `ros2/include/star_nav_ros/ros.h` on rclcpp and `ros1/include/star_nav_ros/ros.h` on roscpp; the build gives a node the one of the ROS it is built for. Beside it, in the same two versions: `sync.h` (two topics taken as pairs, for EGO's map: depth image and pose) and `tf.h` (a transform sent to `/tf`) |
| Messages in C++ | `utils/star_nav_ros/ros1/include` | A node names a message as ROS 2 does (`nav_msgs::msg::Odometry`, `<nav_msgs/msg/odometry.hpp>`). Under ROS 1 a small header gives that name to the ROS 1 type; `ros1/make_shims.py` writes those headers |
| Python nodes and tests | `planner/lite/star_nav_lite/rosio` | The bus: `bus.param`, `global_param`, `subscribe(kind, topic, callback)`, `advertise(kind, topic)`, `timer`, `log`, `spin`. A node gets and gives plain values (`Odom`, `Pose`, `Cloud`, `Map`, `Image`, ...), not messages; `ros1.py` is rospy, `ros2.py` is rclpy |
| Build | each package's `CMakeLists.txt` and `package.xml` | One `CMakeLists.txt` with an ament half and a catkin half (`$ENV{ROS_VERSION}`); `package.xml` format 3 with `condition="$ROS_VERSION == 1"` or `== 2` on what differs |
| Launch files | `star_nav_ros.roslaunch` (`utils/star_nav_ros/python`) | ROS 2's launch starts the ROS 1 launch files: the reader turns `<node>`, `<param>`, `<rosparam>`, `<remap>`, `<include>`, `<group>`, `<arg>` and the `$(...)` substitutions into ROS 2 launch actions. A robot's `.launch.py` is three lines that name its `.launch` file |
| Tests | `star_nav_ros.rostest` | The ROS 1 `.test` files, run under ROS 2: `python3 -m star_nav_ros.rostest star_nav_bringup lite3_smoke.test`. The test programs are on the bus, so they are the same files too |

What differs between the two, and what the layers do about it:

- **Parameters.** ROS 1 has one tree of parameters for all nodes; ROS 2
  gives each node its own. The launch reader writes each node a parameter
  file with what the launch file gives it; `fsm/replan_time` becomes
  `fsm.replan_time`. `/use_sim_time` goes to every node.
- **Another node's parameters.** The console reads `/robot/*` and
  `/planner/*`, which are no node's own. Under ROS 2 the reader sends every
  parameter of its launch files, by full name, as one latched message on
  `/star_nav/launch_params`; the bus keeps what it hears there, from as many
  launches as run, and `bus.global_param(name, default)` answers from it
  (under ROS 1: from the parameter server). So the console started by its
  own `ros2 launch` knows the robot the navigation's launch described.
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
  `bus.wait()`, never with `time.sleep()`. A thread of the node's own (the
  console's gRPC calls) may send.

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
`frontier` and `frontier-ros2`, `lite3-lite` and `lite3-lite-ros2`), for
the quadrotor `common aerial` (`sim` and `sim-ros2`, `mujoco` and
`mujoco-ros2`, `mujoco-frontier` and `mujoco-frontier-ros2`); the console
is in both (`console-lite3` and `console-lite3-ros2`, `console-sim` and
`console-sim-ros2`).

What did change under ROS 1, in the code and not in its use:

- A subscription made through the layer asks for `tcpNoDelay`. Before, a
  few of the nodes' subscriptions did and most did not.
- `traj_utils/DataDisp` and `quadrotor_msgs/PositionCommand` name their
  header `std_msgs/Header` (ROS 2 does not know the bare `Header`). The
  messages are the same on the wire.
- `odom_visualization` sends its transform with tf2, not with tf.
- The nodes that moved to the layer are built as C++17.
- The lightweight simulator's forest (`/map_generator/global_cloud`) is
  latched, as the MuJoCo bridge's world is: the console subscribes for the
  last message, and under ROS 2 such a subscriber gets nothing from a
  publisher that does not latch.
- The console's `cmd_manual` has an empty `frame_id` (it was `vehicle`;
  nothing reads it), and its two `.test` files give the route as text
  (`"0.0 1.8; 0.0 2.6"`), since ROS 2 has no parameter that is a list of
  lists.

## Results

Each line is one run unless it says otherwise. Three runs show that a
mission runs, not how often it fails.

| Step | Under | Result |
|---|---|---|
| `lite3_smoke.test` (Lite3, house, CMU planner), 2026-12-09 | ROS 2 Humble | Passed: 12/12 waypoints, 0 contacts, 159 s; every process ended cleanly |
| `t1_smoke.test` (T1, house, CMU planner), 2026-12-09 | ROS 2 Humble | Passed: 12/12 waypoints, 0 contacts, peak height 0.88 m, 184 s |
| `frontier_smoke.test` (Lite3, house, no waypoints), 2026-12-09 | ROS 2 Humble | Passed: 18 frontiers, 98.6 % of the house seen, 81 s, back within 0.23 m of the start, 0 contacts |
| `sim_smoke.test` (quadrotor, lightweight simulator), 2026-12-09, three runs in new forests | ROS 2 Humble | All passed: 12/12 waypoints, 59 to 60 s |
| `mujoco_smoke.test` (quadrotor, MuJoCo, depth camera), 2026-12-09, three runs | ROS 2 Humble | All passed: 12/12 waypoints, 0 contacts, 60 to 61 s; the map: no occupied voxel away from an obstacle |
| `mujoco_smoke.test sensor:=lidar`, 2026-12-09, three runs | ROS 2 Humble | All passed: 12/12 waypoints, 0 contacts, 61 to 63 s; no lidar point farther than 2 cm from a surface, no occupied voxel away from an obstacle, 11 of 11 pillars near the quadrotor in the map |
| `mujoco_frontier_smoke.test` (quadrotor, MuJoCo, no waypoints), 2026-12-09, three runs | ROS 2 Humble | All passed: 6 to 7 frontiers, 99.6 to 99.7 % of the area known, 25 to 26 s, home within 0.05 to 0.09 m, 0 contacts |
| The quadrotor's steps under ROS 1 after the port (`unit`, `sim`, `mujoco-depth`, `mujoco-lidar`, `mujoco-frontier`), 2026-12-09 | ROS 1 Noetic | Passed, one run |
| `sim_smoke.test map_seed:=1061743488`, a forest in which EGO does not get on ([QUADROTOR.md](QUADROTOR.md#planner-faults)), one run each | the build before the port, ROS 1 Noetic, ROS 2 Humble | Failed the same way in all three: waypoints 0 and 1 reached, the other ten timed out |

## Not done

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
