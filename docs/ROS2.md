# Star Nav under ROS 2

Star Nav builds and runs under ROS 1 Noetic and under ROS 2 Humble from the
same files: one source for each node, one set of launch files, one set of
tests. [ARCHITECTURE.md](ARCHITECTURE.md) shows where this layer is in the
whole.

On this page:

- **To use it**: [what runs](#what-runs), [set up](#set-up),
  [run a mission](#run-a-mission), [watch it run](#watch-it-run),
  [after a change](#after-a-change), [the tests](#the-tests),
  [when it does not work](#when-it-does-not-work).
- **About the port**: [how it is done](#how-it-is-done),
  [compatibility with ROS 1](#compatibility-with-ros-1),
  [results](#results), [not done](#not-done).

## What runs

| Part | ROS 1 Noetic | ROS 2 Humble |
|---|---|---|
| `legged`: Lite3 and T1 with the CMU planner (`terrain_analysis`, `local_planner`, the turn guard, the waypoint router, the exploration manager) | yes | yes: `lite3-ros2`, `t1-ros2` |
| `legged`: the lite planner (`planner:=lite`) | yes | yes: `lite3-lite-smoke-ros2`, `lite3-lite-ros2` |
| `legged`: frontier exploration (`explore:=frontier`) | yes | yes: `frontier-ros2` |
| The MuJoCo simulator's bridge (`mujoco_bridge`) | yes | yes |
| `aerial`: the quadrotor with EGO-Planner (`planner/ego/`), in its lightweight simulator (`utils/uav_simulator/`) and in MuJoCo, with the depth camera and with the lidar | yes | yes: `sim-ros2`, `mujoco-ros2` |
| `aerial`: frontier exploration (`explore:=frontier`) | yes | yes: `mujoco-frontier-ros2` |
| The operator's console (`star_nav_console`): the gRPC service, the page, the camera's stream | yes | yes: `console-sim-ros2`, `console-lite3-ros2` |
| RViz (`use_rviz:=true`) with the two configurations, `config/star_nav_legged.rviz` and `config/star_nav.rviz` | yes | yes, as rviz2: `rviz-ros2` ([below](#watch-it-run)) |
| `aerial`: the RViz panel that starts the quadrotor's mission (`utils/rviz_gcs_plugin`) | yes | no: the mission is started with `scripts/trigger_exploration.sh` or the console |

The MuJoCo simulator (`mujoco_sim/`) has no ROS in it and is the same
program under both.

## Set up

On a computer without ROS 2 (this repository is developed on Ubuntu 20.04
with ROS 1), the ROS 2 side runs in a container:

| Part | Where it runs | Started with |
|---|---|---|
| The MuJoCo simulator | on the computer itself, as under ROS 1 | `star_nav_bringup/scripts/mujoco_sim.sh` |
| The nodes (navigation, the simulator's bridge, the console, RViz), `ros2` and `colcon` | in a container, on the computer's network | `scripts/ros2/run.sh <command>` |

`run.sh` needs Docker. It builds its image the first time (network; about
3.2 GB, from `scripts/ros2/Dockerfile`) and again by itself after a change
to that file. In the container the repository is at `/ws/src/star-nav`,
read-only; what `colcon` builds is kept in `~/.cache/star_nav/ros2_humble`.
Without a command, `run.sh` gives a shell in the container.

Once:

```bash
./scripts/setup_mujoco_env.sh --lite3 --t1    # the simulator's environment and the walking robots
./scripts/fetch_cmu_paths.sh                  # legged: the CMU planner's paths
./scripts/ros2/run.sh build --packages-up-to star_nav_bringup star_nav_console   # colcon build, in the container
```

The quadrotor in its lightweight simulator needs the last line only.

On a computer with ROS 2 Humble (Ubuntu 22.04), the packages the Dockerfile
installs with apt are what the build needs, and the two it installs with pip
(gRPC) what the console needs; put this repository in the `src/` of a colcon
workspace and build it as above without `run.sh`. This has not been run:
every result on this page is from the container.

## Run a mission

Each block below is one terminal, in the repository's folder. Ctrl-C ends
what a terminal runs.

### The walking robots (`legged`)

```bash
# terminal 1: the simulator, on this computer
./star_nav_bringup/scripts/mujoco_sim.sh --robot lite3 --world house --seed 1 --map-size 50.0 50.0 --sensor lidar --lidar-model uniform
```

```bash
# terminal 2: the nodes, in the container, with the CMU planner's paths
export STAR_NAV_ROS2_DOCKER="-v ${HOME}/.cache/star_nav/cmu_paths:/cmu_paths:ro -e STAR_NAV_CMU_PATHS_DIR=/cmu_paths"
./scripts/ros2/run.sh ros2 launch star_nav_bringup exploration_lite3.launch.py start_sim:=false
```

```bash
# terminal 3: start the mission
./scripts/ros2/run.sh /ws/src/star-nav/scripts/trigger_exploration.sh
```

The robot stands until the mission is started. The arguments are those of
the ROS 1 launch files, an argument of a file they include among them
(`map_size_x:=30.0`), as with `roslaunch`:

| For | Change |
|---|---|
| The T1 | `--robot t1` in terminal 1, `exploration_t1.launch.py` in terminal 2 |
| The AS2 with an arm | `--robot as2` in terminal 1, `exploration_as2.launch.py` in terminal 2 |
| The G1 with grippers | `--robot g1` in terminal 1, `exploration_g1.launch.py` in terminal 2 |
| The G1 fetches a bottle | `--robot g1 --task fetch` in terminal 1, `exploration_g1.launch.py explore:=fetch` in terminal 2 |
| The lite planner | `planner:=lite` in terminal 2 (it needs no paths) |
| Exploration without waypoints | `explore:=frontier` in terminal 2 |
| RViz | `use_rviz:=true` in terminal 2 ([below](#rviz)) |
| The camera's image in the console | `--camera-rate 10` in terminal 1 and `camera_rate:=10` in terminal 2 |

### The quadrotor (`aerial`)

Its lightweight simulator is ROS nodes, so nothing runs on this computer
but the container:

```bash
# terminal 1: the simulator and the nodes
./scripts/ros2/run.sh ros2 launch star_nav_bringup exploration_sim.launch.py
```

```bash
# terminal 2: start the mission
./scripts/ros2/run.sh /ws/src/star-nav/scripts/trigger_exploration.sh
```

In MuJoCo it is as for the walking robots, without the paths:

```bash
# terminal 1: the simulator, on this computer
./star_nav_bringup/scripts/mujoco_sim.sh --seed 1 --map-size 50.0 50.0 --start 0 0 1.0 --sensor depth
```

```bash
# terminal 2: the nodes, in the container; then the mission as above
./scripts/ros2/run.sh ros2 launch star_nav_bringup exploration_mujoco.launch.py start_sim:=false
```

With the lidar, `--sensor lidar` in terminal 1 and `sensor:=lidar` in
terminal 2. Exploration without waypoints is `explore:=frontier` in
terminal 2 and uses the lidar: `--sensor lidar` in terminal 1.
`use_rviz:=true` as for the walking robots.

### The simulator's arguments

Under ROS 1 the launch file starts the simulator; here it is started by
hand (`start_sim:=false`), with what the launch file would give it. For
any mission, the arguments its test starts the simulator with:

```bash
./scripts/ros2/run.sh python3 -m star_nav_ros.rostest --args-of mujoco_sim.sh star_nav_bringup mujoco_smoke.test sensor:=lidar
```

It prints `--seed 1 --map-size 50.0 50.0 --start 0 0 1.0 --sensor lidar
--lidar-model uniform --camera-rate 0 --no-viewer`. `--no-viewer` is the
test's: without it the simulator serves its 3D view.

### The console

Next to any of them, in one more terminal ([CONSOLE.md](CONSOLE.md)). The
container is on this computer's network, so the page is at
http://localhost:8090 and gRPC on port 50051, as under ROS 1:

```bash
./scripts/ros2/run.sh ros2 launch star_nav_console console.launch.py
```

## Watch it run

| What | Where | It shows |
|---|---|---|
| [The simulator's 3D view](#in-a-browser) | http://localhost:8080 | The robot in the world (MuJoCo only) |
| [The console](#in-a-browser) | http://localhost:8090 | The robot on a map of what the lidar has seen, the mission, the route; it starts the mission and drives the robot |
| [RViz](#rviz) | a window on this computer's screen | The robot's track, the maps, the scans and the routes, from the topics |
| [What the programs print](#in-a-terminal) | the terminals of the simulator and the nodes | Waypoints reached, contacts, falls |
| [ROS 2's tools](#in-a-terminal) | one more terminal | The nodes, the topics, a message |
| [A test's log](#the-tests) | `/tmp/star_nav_tests/<step>.log` | What the nodes and the simulator of a test step printed |

### In a browser

- **The simulator's 3D view**, http://localhost:8080: the robot and the
  world, and with `explore:=frontier` the frontiers as pink spheres. It is
  the MuJoCo simulator's own page, the same as under ROS 1;
  `--viewer-port` gives it another port. The quadrotor's lightweight
  simulator has no such page.
- **The console**, http://localhost:8090 ([started as above](#the-console)):
  the robot on a map of what the lidar has seen, the mission's state, the
  route and the contacts; it also starts the mission and drives the robot
  ([CONSOLE.md](CONSOLE.md)).

### RViz

RViz is rviz2, with the configuration written for ROS 1:
`config/star_nav_legged.rviz` for the walking robots, `config/star_nav.rviz`
for the quadrotor. Start it with the navigation, by `use_rviz:=true` on its
launch file:

```bash
./scripts/ros2/run.sh ros2 launch star_nav_bringup exploration_lite3.launch.py start_sim:=false use_rviz:=true
```

or next to a navigation that runs already, in one more terminal:

```bash
./scripts/ros2/run.sh python3 -m star_nav_ros.rviz -d /ws/src/star-nav/star_nav_bringup/config/star_nav_legged.rviz   # legged
./scripts/ros2/run.sh python3 -m star_nav_ros.rviz -d /ws/src/star-nav/star_nav_bringup/config/star_nav.rviz          # aerial
```

What to know:

- **The window** opens on this computer's screen: `run.sh` gives the
  container the screen (`DISPLAY`, its socket and its key). Without a
  screen (over ssh) there is no window: use the two pages above.
- **Who draws.** `run.sh` also gives the container the graphics card's
  devices (`/dev/dri`). Where Mesa drives the card that shows the screen
  (Intel, AMD) the card draws; on the laptop this is developed on that is
  the Intel one (rviz2 reports OpenGL 4.6). Without it the processor draws
  (OpenGL 4.5), which works and is slow: about four cores for one window.
  A screen run by NVIDIA's own driver has not been tried.
- **Start it after the navigation.** It first looks who publishes the
  displays' topics, to take each as it is sent ([How it is
  done](#how-it-is-done)), prints one line per topic and opens a few
  seconds later. Started before the navigation it does not get what was
  sent once (the house's walls, the forest): start it after, or give it
  time with `--wait 30`.
- **The quadrotor's mission panel** is not there: it has no ROS 2 build and
  is left out (`left out, not built for ROS 2: rviz_gcs_plugin/GCSPanel`).
  Start the mission with `trigger_exploration.sh` or the console.
- **A change in the window is not kept.** The configurations are edited
  with RViz under ROS 1.

### In a terminal

- **What the programs print.** The nodes: `exploration_node` writes
  `Planning to waypoint 3: [...]`, `SUCCESS: Reached waypoint 3!` and, at
  the end, `All waypoints completed!`. The MuJoCo simulator: `Contact at
  t=...` when the robot touches the world and `lite3 fell at t=...` when it
  falls.
- **Nodes and topics**, with ROS 2's own tools in one more terminal (each
  command is one more container on this computer's network):

  ```bash
  ./scripts/ros2/run.sh ros2 node list
  ./scripts/ros2/run.sh ros2 topic list
  ./scripts/ros2/run.sh ros2 topic echo --once /exploration/state   # WAIT_TRIGGER, EXEC_WAYPOINT, ...
  ./scripts/ros2/run.sh ros2 topic echo --once /way_point           # legged: where the router sends the robot now
  ./scripts/ros2/run.sh ros2 topic hz /cmd_vel                      # legged: 50 Hz
  ./scripts/ros2/run.sh ros2 topic info -v /terrain_map             # who publishes it, who takes it, and how
  ```

  `ros2 topic hz` and `ros2 topic bw` take a topic best effort, and a
  message of megabytes (the terrain map, a point cloud) mostly does not
  reach them: with the terrain map published at 10 Hz, `hz` printed nothing
  in 10 s and `bw` counted 2 messages in 8 s (the Lite3 in the house,
  2026-12-11). That is the tool, not the navigation. One message of such a
  topic:

  ```bash
  ./scripts/ros2/run.sh ros2 topic echo --once --qos-reliability reliable --field header /terrain_map
  ```

## After a change

| Changed | Then |
|---|---|
| A node (C++ or Python), a launch file, a configuration (`.yaml`, `.rviz`) | `./scripts/ros2/run.sh build --packages-up-to star_nav_bringup star_nav_console`: the container runs what the build installed, a copy, not the repository's files |
| The MuJoCo simulator (`mujoco_sim/`) | Start it again: it runs from the repository |
| `scripts/ros2/Dockerfile` | Nothing: the next `run.sh` builds the image again |

## The tests

Every mission above is a test step ([TESTING.md](TESTING.md)); the steps
under ROS 2 end in `-ros2`:

```bash
./scripts/run_local_tests.sh build-ros2 lite3-ros2 t1-ros2 frontier-ros2 console-lite3-ros2          # legged
./scripts/run_local_tests.sh build-ros2 sim-ros2 mujoco-ros2 mujoco-frontier-ros2 console-sim-ros2  # aerial
./scripts/run_local_tests.sh build-ros2 rviz-ros2                                                    # rviz2 with both configurations, on a display without a screen
```

A step writes what its nodes and its simulator printed to
`/tmp/star_nav_tests/<step>.log` (`lite3-ros2.log`). A mission step's nodes
are in a ROS domain of their own, 47, apart from a mission started by hand;
to look at them while the step runs:

```bash
ROS_DOMAIN_ID=47 ./scripts/ros2/run.sh ros2 node list
```

## When it does not work

| What is seen | Why | What to do |
|---|---|---|
| `[localPlanner-3] Cannot read input files, exit.` and the launch ends (`legged`, CMU planner) | The CMU planner's paths are not in the container | The `export` line of [terminal 2](#the-walking-robots-legged) in the terminal that starts the launch; `./scripts/fetch_cmu_paths.sh` when they were never fetched |
| The robot stands still | The mission waits to be started (`/exploration/state` says `WAIT_TRIGGER`) | `trigger_exploration.sh` (terminal 3), or Start in the console |
| A change to a node or a launch file has no effect | The container runs the installed copy | [Build again](#after-a-change) |
| `qt.qpa.xcb: could not connect to display` | RViz without a screen (ssh, no `DISPLAY`) | The [pages in a browser](#in-a-browser) |
| RViz without the house's walls or the forest | It was started before the navigation | Start it after, or `--wait 30` ([RViz](#rviz)) |
| RViz says `left out, not built for ROS 2: rviz_gcs_plugin/GCSPanel` | The quadrotor's mission panel is ROS 1 only | Nothing: the mission is started with `trigger_exploration.sh` or the console |
| `ros2 topic hz` prints nothing for a large topic | The tool takes it best effort | `ros2 topic echo --once --qos-reliability reliable` ([above](#in-a-terminal)) |
| `ros2 node list` is empty while a mission runs | The two are not in one ROS domain: a mission test's nodes are in 47, and `run.sh` passes on the terminal's `ROS_DOMAIN_ID` | The same `ROS_DOMAIN_ID` in every terminal |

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
| RViz configurations | `star_nav_ros.rviz` (`utils/star_nav_ros/python`) | rviz2 is started with a ROS 1 configuration rewritten for it: a class of RViz's by its ROS 2 name (`rviz/PointCloud2` is `rviz_default_plugins/PointCloud2`, `rviz/Displays` is `rviz_common/Displays`), a display's topic with how it is taken, a panel of a package without a ROS 2 build left out. The launch reader starts a launch file's `<node pkg="rviz" type="rviz">` this way |
| Tests | `star_nav_ros.rostest` | The ROS 1 `.test` files, run under ROS 2: `python3 -m star_nav_ros.rostest star_nav_bringup lite3_smoke.test`. The test programs are on the bus, so they are the same files too |

Under ROS 2, `colcon` builds 19 packages (`--packages-up-to
star_nav_bringup star_nav_console`): `star_nav_ros`, `quadrotor_msgs`,
`star_nav_lite`, `exploration_manager`, `mujoco_bridge`, `star_nav_bringup`
and `star_nav_console`; for the
walking robots `local_planner` and `terrain_analysis`; for the quadrotor
EGO's five (`traj_utils`, `plan_env`, `path_searching`, `bspline_opt`,
`ego_planner`), `pose_utils` and the lightweight simulator's four
(`map_generator`, `poscmd_2_odom`, `local_sensing_node`,
`odom_visualization`). `rviz_gcs_plugin` has no ROS 2 build yet.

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
  In RViz that choice is each display's, written in the configuration, and
  one configuration serves several simulators (the houses' walls are sent
  latched, the terrain map is not). So `star_nav_ros.rviz` looks at the
  publishers there are when it starts and writes each display's topic as
  it is sent; it waits up to 5 s (`--wait`) for the publishers of the
  displays that are on.
- **Lists as parameters.** ROS 2 wants every element of one type: the
  reader makes a list of whole numbers and decimals all decimals, leaves an
  empty list out (the node's default holds) and refuses other mixtures.
- **Sensor topics** are subscribed best-effort (`sensor=True`,
  `snr::Qos::Sensor`), which takes from both kinds of publisher.
- **A large topic of our own nodes** of which only the newest message
  counts is subscribed reliably with depth 1 (`newest=True` on the bus):
  the terrain map, 1.3 to 3.7 MB ten times a second, in the waypoint
  router and the turn guard. A message of megabytes travels in pieces and
  best effort drops it when one is lost: of the terrain maps of a Lite3
  mission about one in 16 reached a best-effort subscriber, with up to 9 s
  between two, and every one a reliable one (2026-12-11). Until then both
  nodes worked from a map up to seconds old under ROS 2, and not under
  ROS 1, whose subscriber is TCP with a queue of one
  ([QUADRUPED.md](QUADRUPED.md#the-routers-memory-of-walls)). The scans
  that the lite planner, the frontier explorer and the console take with
  `sensor=True` were not measured for this.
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
`as2` and `as2-ros2`, `g1` and `g1-ros2`, `fetch` and `fetch-ros2`, `frontier` and `frontier-ros2`, `lite3-lite` and `lite3-lite-smoke-ros2`),
for the quadrotor `common aerial` (`sim` and `sim-ros2`, `mujoco` and
`mujoco-ros2`, `mujoco-frontier` and `mujoco-frontier-ros2`); the console
is in both (`console-lite3` and `console-lite3-ros2`, `console-sim` and
`console-sim-ros2`). The unit tests have a step under each ROS too:
[TESTING.md](TESTING.md#ros-1-and-ros-2-step-by-step) has the list, step by
step.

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
- The nodes in Python are on the bus: the walking robots' router, turn
  guard, frontier explorer and trace recorder, the console's gateway and
  the mission tests. The bus gives every publisher a queue of 5 messages
  and every subscription one of 1 (odometry, scans, maps: only the newest
  counts) or of 10; each node had its own numbers, from 1 to 100. A node
  gets values and not messages, so a message that a node passes on is
  written again from what the bus reads of it: the turn guard's `/cmd_vel`
  has an empty `frame_id` (it was the planner's `vehicle`; nothing reads
  it) and the planner's stamp, and a scan's points that are not finite
  numbers are left out.
- The router sends the robot's frame on `/tf` with a publisher of the bus,
  not with tf2's broadcaster.
- The frontier explorer sends its map twice a second whether or not
  somebody takes it. Before, it sent it only to a subscriber.
- The mission tests start when the first odometry and the explorer's first
  state have come. Before, they waited for odometry and for the explorer
  to subscribe to the trigger.
- `exploration_node` handles its callbacks in one thread (it had four), and
  is built as `Release` with CMake's own flags for it, when no build type
  is given (it set `Release` and `-O3 -Wall -g` itself).
- EGO's `traj_server` sends one more command when a trajectory has ended,
  at rest at its end; then nothing, as before
  ([QUADROTOR.md](QUADROTOR.md#planner-faults) has the fault it ends).
- The console installs `console_camera.py` with its other modules, and
  the MuJoCo bridge times its warning of a simulator that sends nothing on
  this computer's steady clock (it was `ros::WallTime`).

The list is of 2026-12-16, after a review of the port that found the first
one too short.

## Results

Each line is one run unless it says otherwise. Two or three runs show that
a mission runs, not how often it fails.

| Step | Under | Result |
|---|---|---|
| `lite3_smoke.test` (Lite3, house, CMU planner), 2026-12-09 and 2026-12-10, two runs | ROS 2 Humble | Both passed: 12/12 waypoints, 0 contacts, 159 s and 144 s; every process ended cleanly |
| `t1_smoke.test` (T1, house, CMU planner), 2026-12-09 and 2026-12-10, two runs | ROS 2 Humble | Both passed: 12/12 waypoints, 0 contacts, peak height 0.88 m and 0.87 m, 184 s and 179 s. Two runs do not show how often the T1 falls on the steps there ([HUMANOID.md](HUMANOID.md#measured)) |
| `frontier_smoke.test` (Lite3, house, no waypoints), 2026-12-09 and 2026-12-10, two runs | ROS 2 Humble | Both passed: 18 frontiers, 98.6 % of the house seen, 81 s and 104 s, back within 0.23 m and 0.24 m of the start, 0 contacts |
| `sim_smoke.test` (quadrotor, lightweight simulator), 2026-12-09, three runs in new forests | ROS 2 Humble | All passed: 12/12 waypoints, 59 to 60 s |
| `mujoco_smoke.test` (quadrotor, MuJoCo, depth camera), 2026-12-09, three runs | ROS 2 Humble | All passed: 12/12 waypoints, 0 contacts, 60 to 61 s; the map: no occupied voxel away from an obstacle |
| `mujoco_smoke.test sensor:=lidar`, 2026-12-09, three runs | ROS 2 Humble | All passed: 12/12 waypoints, 0 contacts, 61 to 63 s; no lidar point farther than 2 cm from a surface, no occupied voxel away from an obstacle, 11 of 11 pillars near the quadrotor in the map |
| `mujoco_frontier_smoke.test` (quadrotor, MuJoCo, no waypoints), 2026-12-09, three runs | ROS 2 Humble | All passed: 6 to 7 frontiers, 99.6 to 99.7 % of the area known, 25 to 26 s, home within 0.05 to 0.09 m, 0 contacts |
| `console_sim_smoke.test` (the console flies the quadrotor in the lightweight simulator), 2026-12-09, four runs | ROS 2 Humble | All passed: flown by hand about 4.2 m in 3 s, the route, the mission started and stopped; the test took 27 s |
| `console_lite3_smoke.test` (the console drives the Lite3 in the house, with the camera), 2026-12-09, four runs | ROS 2 Humble | All passed: turned and walked by hand, the route, 10 camera images (320 x 240, JPEG) in 1.0 s, the mission started and stopped, 0 contacts; the test took 33 to 34 s |
| The console from its own `ros2 launch`, next to the Lite3's navigation from another, by hand, 2026-12-10 | ROS 2 Humble | It knew the robot from the other launch's parameters (legged, lite3, cmu, 0.6 m/s); the page was served; a turn by hand (0.5 rad/s, 4 s: 1.5 rad); the mission started (4 waypoints in 25 s) and stopped; the map had cells |
| `lite3_smoke.test planner:=lite` (Lite3, house, the lite planner from the launch files every robot uses), 2026-12-10 | ROS 2 Humble | Passed: 12/12 waypoints, 0 contacts, 156 s |
| The whole test script (32 steps, ROS 1 and ROS 2), 2026-12-10, 36 min | both | 31 passed, among them every step under ROS 2. `t1` (ROS 1) failed: the T1 fell on the house's steps 78 s into the mission, the fault of [TESTING.md](TESTING.md#failures-that-do-not-happen-every-time). Then `--repeat 10 t1`: 8 passed, 2 with the same fall ([HUMANOID.md](HUMANOID.md#measured)) |
| The whole test script with every step under both (38 results), three runs on 2026-12-10, 34 to 36 min each | both | First run: 37 passed; `sim` (ROS 1, `aerial`) failed, waypoint 2 timed out: a speed left over at a trajectory's end, the same under ROS 2 and with the build before the port, fixed ([QUADROTOR.md](QUADROTOR.md#planner-faults)). Second run, with the fix: 37 passed; `lite3-ros2` (ROS 2, `legged`) failed, the Lite3 fell at the corridor's steps on the last leg: the waypoint router's route through a wall it had forgotten, and a turn guard that under ROS 2 got one terrain map in 16, both repaired on 2026-12-11 ([QUADRUPED.md](QUADRUPED.md#the-routers-memory-of-walls)); 10 of 10 runs of that mission under ROS 2 and 10 of 10 under ROS 1 passed after it. Third run: 38 of 38 passed ([below](#the-whole-script-ros-1-next-to-ros-2)) |
| The `legged` missions with the terrain map subscribed reliably, 2026-12-11, next to runs with the waypoint router's rule before ([QUADRUPED.md](QUADRUPED.md#the-routers-memory-of-walls)) | ROS 2 Humble | Lite3, the house's mission: 48 of 48 passed, 0 contacts, no fall (and 24 of 24 with the rule before). T1, the same mission: 9 of 10 (a fall going down the steps; the same with the rule before). Lite3, frontier exploration: 10 of 10 in the house, 20 of 20 in generated houses 1 to 10. The numbers are those of the same benches under ROS 1 |
| The whole test script (38 results) with the router's count and the terrain map subscribed reliably, 2026-12-11, 35 min | both | 38 of 38 passed |
| RViz as rviz2 with the navigation (`use_rviz:=true`), on a display without a screen (Xvfb, drawn by the processor), 2026-12-12: the Lite3 in the house (`legged`), then the quadrotor in its lightweight simulator (`aerial`), one run each | ROS 2 Humble | Both: rviz2 loaded the configuration with no class it did not know, every display of a published topic showed `Status: Ok` in the picture taken of the screen (the Lite3: its track, the terrain map, the lidar's scan, the house's walls; the quadrotor: its pose and track, the forest, EGO's map), and the mission went on beside it (the Lite3 8 waypoints, the quadrotor 10, when stopped by hand). `/ego_planner_node/global_list`, a display of the quadrotor's configuration, nobody publishes, under either ROS |
| RViz from the container on this computer's own screen, 2026-12-12, each configuration for 10 s without a navigation | ROS 2 Humble | The window opened; drawn by the Intel card with `/dev/dri` in the container (OpenGL 4.6, no message from Mesa), by the processor without it (OpenGL 4.5) |
| The whole test script with `rviz-ros2` (39 results), 2026-12-12, one run, 35 min | both | 39 passed |
| The whole test script with the changes a review of the port led to, 2026-12-16, two runs, 35 and 36 min | both | First run: 38 passed; `lite3-ros2` (ROS 2, `legged`) failed, waypoint 11 timed out with no contact and no fall: the fault of the router's forgotten wall and the terrain map that does not arrive, in code that did not have their repair yet ([QUADRUPED.md](QUADRUPED.md#the-routers-memory-of-walls)). Second run: 39 passed |
| The whole test script with that repair on top (the router's count, the terrain map subscribed reliably), 2026-12-18, one run, 36 min | both | 39 of 39 passed |
| The quadrotor's steps under ROS 1 after the port (`unit`, `sim`, `mujoco-depth`, `mujoco-lidar`, `mujoco-frontier`), 2026-12-09 | ROS 1 Noetic | Passed, one run |
| `sim_smoke.test map_seed:=1061743488`, a forest in which EGO does not get on ([QUADROTOR.md](QUADROTOR.md#planner-faults)), one run each | the build before the port, ROS 1 Noetic, ROS 2 Humble | Failed the same way in all three: waypoints 0 and 1 reached, the other ten timed out |

### The whole script, ROS 1 next to ROS 2

The third run of 2026-12-10 (34 min; 38 results, all passed), each test
under ROS 1 Noetic on the computer and under ROS 2 Humble in the container,
from the same sources. The seconds are the step's time on the clock, the
start of the simulator and of the nodes included.

| Test (step under ROS 1 / under ROS 2) | ROS 1 Noetic | ROS 2 Humble |
|---|---|---|
| The workspace builds (`build` / `build-ros2`) | passed (catkin) | passed (colcon, 19 packages) |
| `test_planner_interface.py` (`launch` / `launch-ros2`) | 11 tests passed | 11 tests passed |
| `test_console.py` (`console-unit` / `console-unit-ros2`) | 49 tests passed | 49 tests passed, 1 of them skipped (it needs Node.js, which the container does not have) |
| EGO's map unit tests (`unit` / `unit-ros2`) | passed: the ray caster's 3 cases, the grid map's 7 | passed: the same 3 and 7 |
| `sim_smoke.test` (`sim` / `sim-ros2`); a new random forest in each run | 12/12 waypoints, 62 s | 12/12 waypoints, 64 s |
| `mujoco_smoke.test`, depth camera (`mujoco-depth` / `mujoco-depth-ros2`) | 12/12, 0 contacts, peak height 1.03 m, 66 s | 12/12, 0 contacts, peak height 1.12 m, 64 s |
| `mujoco_smoke.test sensor:=lidar` (`mujoco-lidar` / `mujoco-lidar-ros2`) | 12/12, 0 contacts, peak height 1.09 m, 65 s | 12/12, 0 contacts, peak height 1.07 m, 65 s |
| `mujoco_frontier_smoke.test` (`mujoco-frontier` / `mujoco-frontier-ros2`) | 7 frontiers, 99.7 % of the area known (141.6 m2 free), 26 s and 30.2 m flown, home within 0.08 m, 0 contacts; 37 s | 7 frontiers, 99.6 % (141.5 m2), 25 s and 28.8 m, home within 0.10 m, 0 contacts; 36 s |
| `console_sim_smoke.test` (`console-sim` / `console-sim-ros2`) | flown by hand 4.19 m, the route, the mission started and stopped; 27 s | flown by hand 4.17 m, the route, started and stopped; 29 s |
| `test_turn_guard.py` (`cmu-unit` / `cmu-unit-ros2`) | 17 tests passed | 17 tests passed |
| The lite planner's unit tests (`lite-unit` / `lite-ros2`) | 29 + 14 + 19 tests passed | the same 29 + 14 + 19 passed, and 7 that need ROS 2 |
| `lite3_smoke.test`, Lite3, CMU planner (`lite3` / `lite3-ros2`) | 12/12 waypoints, 0 contacts, peak torso z 0.54 m, 147 s | 12/12, 0 contacts, 0.54 m, 145 s |
| `lite3_smoke.test planner:=lite` (`lite3-lite` / `lite3-lite-smoke-ros2`) | 12/12, 0 contacts, 0.54 m, 160 s | 12/12, 0 contacts, 0.54 m, 161 s |
| `t1_smoke.test`, T1, CMU planner (`t1` / `t1-ros2`) | 12/12, 0 contacts, peak trunk z 0.87 m, 182 s | 12/12, 0 contacts, 0.88 m, 184 s |
| `test_frontier_map.py` (`frontier-unit` / `frontier-unit-ros2`) | 10 tests passed | 10 tests passed |
| `frontier_smoke.test`, Lite3 (`frontier` / `frontier-ros2`) | 17 frontiers, 98.6 % of the house seen (107.9 m2), 75 s and 35.6 m walked, home within 0.24 m, 0 contacts; 87 s | 17 frontiers, 98.6 % (107.9 m2), 78 s and 36.1 m, home within 0.26 m, 0 contacts; 89 s |
| `console_lite3_smoke.test` (`console-lite3` / `console-lite3-ros2`) | turned and walked by hand, the route, 10 camera images (320 x 240) in 1.0 s, started and stopped, 0 contacts; 36 s | the same; 39 s |
| `ros2_mission.sh --mission`, the lite planner's nodes from their own ROS 2 launch (`lite3-lite-ros2`) | no such step | 49 checks at the start, 12 waypoints, 8 checks at the end, no contact; 245 s |
| `lint`, `pytest` (99 tests of the simulator), `ros-unit` (4 tests that hold the ROS 2 launch reader to roslaunch's own reading) | run once, passed | |

What the table does and does not show:

- Every test that runs under ROS 1 ran under ROS 2 too, from the same
  file, and passed under both with the same limits. The missions' numbers
  are close under the two. Where they differ more (in the three runs the
  Lite3's frontier mission took 75 to 79 s under ROS 1 and 77 to 99 s
  under ROS 2), three runs do not tell a difference between the two from
  the difference between one run and the next.
- One run each is not a rate. In the two runs before it one step failed
  each time, once under ROS 1 and once under ROS 2 (the row above); the
  cause of both is in code that both run.
- `sim` and `sim-ros2` fly different forests: the lightweight simulator
  draws a new one in each run.
- ROS 2 runs in a container, ROS 1 on the computer. This computer has no
  gRPC for its own Python: `console-sim` and `console-lite3` ran with one
  unpacked into a scratch folder, and are skipped without it.
- How much processor time each takes was measured for the lite planner
  only ([QUADRUPED.md](QUADRUPED.md#ros-1-and-ros-2-compared)).

## Not done

- **The console under ROS 2** runs in the container only, with gRPC from
  pip: with Ubuntu 22.04's own package (`python3-grpcio` 1.30.2) the
  gateway did not return from making its server. Started by its own
  `ros2 launch`, it runs on the computer's clock, not the simulator's (ROS 2
  has no `/use_sim_time` for every node); the simulator runs in real time,
  and nothing compares the console's stamps with another clock. That way of
  starting it was tried by hand, with the Lite3; the tests start it in the
  navigation's launch.
- **RViz's panel** that starts the quadrotor's mission
  (`utils/rviz_gcs_plugin`) is a ROS 1 plugin and has no ROS 2 build; rviz2
  is started without it, and the mission with
  `scripts/trigger_exploration.sh` or the console. The walking robots'
  configuration has no panel.
- **RViz on a screen run by NVIDIA's driver**, and from a container on
  another computer than the screen's: not tried. A configuration changed in
  rviz2's window is not written back to the ROS 1 file.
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
