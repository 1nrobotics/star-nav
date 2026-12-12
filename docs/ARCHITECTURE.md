# Architecture

How Star Nav is put together: its layers, what passes between them, and how
one set of files runs under ROS 1 and ROS 2. This page is the map; each part
has its own page with the details, linked where it is named. Written
December 2026.

## The layers

Four layers, each of which knows only the topics of the one below it, and
under them the layer through which every node meets ROS:

```mermaid
flowchart TB
  subgraph operator["Operator"]
    page["Web page or gRPC client"]
    rviz["RViz<br/>its panel: ROS 1 only"]
  end

  subgraph mission["Mission: where to go next"]
    console["star_nav_console<br/>gateway: gRPC and the page"]
    waypoints["exploration_manager<br/>a list of waypoints"]
    frontier["frontier_explorer.py<br/>no waypoints: the nearest unseen border"]
  end

  subgraph planner["Planner: one backend at a time"]
    iface["planner.xml, the interface<br/>robot type and planner name choose the backend"]
    ego["ego: aerial<br/>EGO-Planner, trajectory server"]
    cmu["cmu: legged, the default<br/>terrain analysis, local planner,<br/>path follower, router, turn guard"]
    lite["lite: legged, by name<br/>one Python node"]
  end

  subgraph robot["Robot: a simulator, or a driver on a hardware branch"]
    light["Lightweight simulator<br/>utils/uav_simulator, aerial only"]
    bridge["mujoco_bridge"]
    sim["mujoco_sim, no ROS<br/>quadrotor, Lite3, T1"]
    hw["A real robot, on a hardware branch<br/>its driver and its SLAM,<br/>on the same topics as a simulator"]
  end

  subgraph ros["ROS layer: every node above is one file for both"]
    snr["star_nav_ros, namespace snr<br/>C++ nodes"]
    bus["the bus, star_nav_lite.rosio<br/>Python nodes and tests"]
    ros1["ROS 1 Noetic"]
    ros2["ROS 2 Humble"]
  end

  page -->|"gRPC, gRPC-Web"| console
  rviz -->|"start"| waypoints
  console -->|"goal, a person's velocity"| iface
  waypoints -->|"goal"| iface
  frontier -->|"goal"| iface
  iface --> ego
  iface --> cmu
  iface --> lite
  ego <-->|"setpoints down<br/>odometry, depth or lidar up"| light
  ego <-->|"setpoints down<br/>odometry, depth or lidar up"| bridge
  cmu <-->|"velocity down<br/>odometry, lidar up"| bridge
  lite <-->|"velocity down<br/>odometry, lidar up"| bridge
  lite ~~~ hw
  bridge <-->|"ZeroMQ"| sim
  light ~~~ snr
  sim ~~~ bus
  snr --> ros1
  snr --> ros2
  bus --> ros1
  bus --> ros2
```

| Layer | Packages | What it does | Language | Page |
|---|---|---|---|---|
| Operator | `star_nav_console/web`, `utils/rviz_gcs_plugin` | A page in a browser: start and stop the mission, send waypoints, watch the robot, its map and its camera, drive it by hand. RViz under both, its panel that starts the quadrotor's mission under ROS 1 | JavaScript; C++ | [CONSOLE.md](CONSOLE.md) |
| Mission | `planner/exploration_manager`; `star_nav_bringup/scripts/frontier_explorer.py`; `star_nav_console` | Decides the next goal. Three sources of goals: a list of waypoints, the border of what the robot has seen, a person at the console | C++; Python | [SIMULATION.md](SIMULATION.md), [QUADRUPED.md](QUADRUPED.md#frontier-exploration-explorefrontier) |
| Planner | `planner/ego`, `planner/cmu`, `planner/lite`; `star_nav_bringup/launch/planner.xml` | Takes a goal, the robot's odometry and its sensor's data; gives the robot a command. One backend runs at a time | C++; Python | [PLANNER_INTERFACE.md](PLANNER_INTERFACE.md) |
| Robot | `utils/uav_simulator`; `mujoco_bridge` and `mujoco_sim`; a driver on a `hardware/*` branch | Follows the command; reports where it is and what its sensor sees | C++; Python without ROS | [SIM_ARCHITECTURE.md](SIM_ARCHITECTURE.md), [HARDWARE.md](HARDWARE.md) |
| ROS | `utils/star_nav_ros`; `planner/lite/star_nav_lite/rosio` | What the nodes above call in place of roscpp, rclcpp, rospy and rclpy, so that each of them is one file for both | C++; Python | [ROS2.md](ROS2.md) |

`star_nav_bringup` holds what joins them: the launch files, each robot's
sizes (`config/robots/<robot>.yaml`) and the missions that test the whole
chain.

## What passes between the layers

The topics a layer may rely on. Everything else is inside one planner or
one simulator and may change with it.

| From | To | Topic | Type | What |
|---|---|---|---|---|
| Mission | Planner | `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | Where to go, world frame; a new goal replaces the old one |
| Console | Planner | `/cmd_vel_manual` | `geometry_msgs/TwistStamped` | A person's velocity for a legged robot; the planner passes it on as far as the robot stays clear of obstacles. A quadrotor is flown by hand with goals |
| Planner | Robot | `/drone_<id>_planning/pos_cmd` | `quadrotor_msgs/PositionCommand` | The `ego` backend: position setpoints |
| Planner | Robot | `/cmd_vel` | `geometry_msgs/TwistStamped` | The `cmu` and `lite` backends: forward, sideways and turn rate, body frame |
| Robot | Planner, Mission | `/drone_<id>_<odom_topic>` | `nav_msgs/Odometry` | Pose and velocity, world frame |
| Robot | Planner, Mission | `/drone_<id>_<cloud_topic>` | `sensor_msgs/PointCloud2` | Lidar returns, world frame |
| Robot | Planner | `/drone_<id>_<depth_topic>` and the camera's pose | `sensor_msgs/Image`, `geometry_msgs/PoseStamped` | Depth image (`sensor:=depth`, the quadrotor) |
| Operator, tests | Mission | `/exploration/trigger`, `/exploration/finish` | `geometry_msgs/PoseStamped`, `std_msgs/Empty` | Start the mission; end it |
| Mission | Operator, tests | `/exploration/state` | `std_msgs/String` | The mission's state |

Parameters that describe the robot to every layer: `/robot/*` (name, sizes,
speeds, from `config/robots/<robot>.yaml`) and `/planner/*` (the robot's
type, the backend, its speed limit). The whole contract, with the rules a
backend keeps, is in [PLANNER_INTERFACE.md](PLANNER_INTERFACE.md#the-contract).

The `drone_<id>_` prefix is EGO-Planner's naming, kept for every robot.

## Two types of robot

A robot's type chooses its planner, and the two types share no planner
code:

| Type | Robots | Planner | Command | Sensor | Simulators |
|---|---|---|---|---|---|
| `aerial` | The quadrotor | `ego`: EGO-Planner, a B-spline trajectory through a voxel map (GPLv3) | Position setpoints | Depth camera or lidar | Lightweight, MuJoCo |
| `legged` | Lite3 (quadruped), T1 (humanoid) | `cmu`, the default: the ground version of CMU's local planner (BSD). `lite`, by `planner:=lite`: a small planner of this project (MIT) | Velocity, to a learned walking policy | Lidar | MuJoCo |

What they do share is everything outside the planner: the mission layer,
the console, the MuJoCo simulator and its bridge, the ROS layer and the
tests' checks. A change, a test result or a fault is therefore named with
its type and recorded on that type's page: [QUADROTOR.md](QUADROTOR.md);
[QUADRUPED.md](QUADRUPED.md), [HUMANOID.md](HUMANOID.md).

## The robot layer

Three things can stand in the robot's place. To the planner they look the
same: they take one of the two commands and publish odometry and sensor
data on the same topics.

- **The lightweight simulator** (`utils/uav_simulator`, `aerial` only): ROS
  nodes. A random forest, a vehicle that takes each setpoint as its pose,
  and a sensor computed from the forest's points. No physics; a mission
  takes a minute.
- **The MuJoCo simulator** (`mujoco_sim`): one Python program without ROS,
  with physics, the three robots, their controllers and walking policies,
  the lidar and the cameras, and its own viewer in a browser. It speaks
  ZeroMQ. `mujoco_bridge` is the one ROS node that knows its wire format
  (`protocol.py` and `protocol.h`, kept in sync) and turns it into the
  topics above. The simulator can therefore run on another computer, or
  outside the container ROS runs in.
- **A real robot**: a driver that turns the command into the vendor's calls,
  and a SLAM that gives the odometry and the cloud. Both belong to one robot
  and its sensor, so they live on a `hardware/*` branch and not on `main`
  ([HARDWARE.md](HARDWARE.md)).

## One source for ROS 1 and ROS 2

No node, launch file or test exists twice. Each kind of file meets ROS
through one thin layer that has a side for each ROS:

```mermaid
flowchart LR
  cpp["C++ node"] --> snr["star_nav_ros/ros.h<br/>namespace snr"]
  snr -->|"ros1/ros.h"| roscpp["roscpp"]:::one
  snr -->|"ros2/ros.h"| rclcpp["rclcpp"]:::two

  py["Python node or test"] --> bus["the bus<br/>star_nav_lite.rosio"]
  bus -->|"ros1.py"| rospy["rospy"]:::one
  bus -->|"ros2.py"| rclpy["rclpy"]:::two

  launch[".launch file"] -->|"as it is"| roslaunch["roslaunch"]:::one
  launch --> reader["star_nav_ros.roslaunch<br/>reads the ROS 1 launch file"]
  reader --> ros2launch["ros2 launch"]:::two

  test[".test file"] -->|"as it is"| rostest["rostest"]:::one
  test --> runner["star_nav_ros.rostest<br/>runs the ROS 1 test file"]
  runner --> checks["the test's nodes and checks<br/>under ROS 2"]:::two

  build["package.xml and CMakeLists.txt"] -->|"ROS_VERSION 1"| catkin["catkin"]:::one
  build -->|"ROS_VERSION 2"| colcon["colcon, ament"]:::two

  classDef one fill:#dbeafe,stroke:#1d4ed8,color:#111827
  classDef two fill:#dcfce7,stroke:#15803d,color:#111827
```

- **C++ nodes** call `snr::init`, `snr::Node` (`advertise`, `subscribe`,
  `timer`), `snr::param`, `snr::now` and the `SNR_INFO` log macros. The
  header `<star_nav_ros/ros.h>` exists twice with the same names, on roscpp
  and on rclcpp; the build gives a node the one of the ROS it is built for.
  A node names its messages as ROS 2 does (`nav_msgs::msg::Odometry`); under
  ROS 1 small headers give those names to the ROS 1 types.
- **Python nodes and tests** talk to a bus: `param`, `global_param`,
  `subscribe`, `advertise`, `timer`, `now`, `log`, `spin`. They get and give
  plain values (`Odom`, `Pose`, `Cloud`, `Map`, `Image`), not messages.
  `ros1.py` is the bus on rospy, `ros2.py` on rclpy, `local.py` in one
  process without ROS for unit tests; `convert.py`, between messages and
  values, is the same file for both.
- **Launch files** stay ROS 1 launch files. Under ROS 2 a reader turns them
  into ROS 2 launch actions; a robot's `.launch.py` is a few lines that name
  its `.launch` file. What the reader does not know it refuses with an error
  that names the file.
- **Test files** stay ROS 1 `.test` files; under ROS 2 a runner starts what
  they name and applies the same limits.
- **The build** is one `package.xml` (format 3, with conditions on
  `$ROS_VERSION`) and one `CMakeLists.txt` with a catkin half and an ament
  half.

Where the two ROS differ in behaviour, the layer decides once for every
node: each node's parameters from the launch file, parameters another node
reads (under ROS 2 sent latched on `/star_nav/launch_params`), latched and
sensor topics, the clock. [ROS2.md](ROS2.md#how-it-is-done) has each of
these, what runs under ROS 2, how to run it and what is not done.

## Processes

What runs where in a simulated mission:

| | ROS 1 | ROS 2 |
|---|---|---|
| The nodes | On the computer, started by `roslaunch` | In a container (`scripts/ros2/run.sh`), started by `ros2 launch` from the same launch files |
| The MuJoCo simulator | On the computer, started by the launch file (`start_sim:=true`) | On the computer, started beside the container (`start_sim:=false` in the launch) |
| Between them | ZeroMQ on this computer | ZeroMQ on this computer; the container uses the host's network |
| The console | A node of its own launch, next to the navigation | The same |

With its default ports (state 5555, commands 5556, the viewer 8080) one
MuJoCo simulator runs on a computer at a time.

## Rules the structure keeps

They are checked by the tests or by review, and [AGENTS.md](../AGENTS.md)
states them for contributors:

- `mujoco_sim/` imports no ROS; what is ROS about the simulator is in
  `mujoco_bridge/`.
- The mission layer and the console use the planner's contract and nothing
  of one planner; `exploration_manager` depends on no planner.
- `aerial` and `legged` share no planner code.
- A C++ node meets ROS through `<star_nav_ros/ros.h>`, a Python node or
  test through the bus; there is no second copy of a file for the other
  ROS, and what both run is tested under both.
- In the lite planner, `grid.py`, `terrain.py` and `navigator.py` import no
  ROS: planning is tested without it.
- `main` holds no driver, vendor SDK or sensor-specific dependency; those
  are on `hardware/*` branches.
- Licences stay with their code: EGO-Planner is GPLv3, CMU's planner BSD,
  this project's own packages MIT, and some utility packages have their
  own ([LICENSES.md](LICENSES.md)).

## Where to change what

| To | Change | Then |
|---|---|---|
| Add a planner | A folder under `planner/`, a file `launch/planners/<name>.xml` | [PLANNER_INTERFACE.md](PLANNER_INTERFACE.md#adding-a-planner) |
| Add a simulated robot | A module in `mujoco_sim/star_nav_mujoco/robots/`, `config/robots/<robot>.yaml`, a launch file | [SIM_ARCHITECTURE.md](SIM_ARCHITECTURE.md), [PLANNER_INTERFACE.md](PLANNER_INTERFACE.md#adding-a-kind-of-robot) |
| Add a world | `mujoco_sim/star_nav_mujoco/` (`world.py`, `house.py`, `rooms.py`) | [skills/room-worlds](../skills/room-worlds/SKILL.md) |
| Bring up a real robot | A driver and a SLAM on a `hardware/*` branch, publishing the robot layer's topics | [HARDWARE.md](HARDWARE.md) |
| Add a call of the console | `star_nav_console/proto/console.proto`, `console_core.py` | [CONSOLE.md](CONSOLE.md) |
| Write a new node | C++ on `<star_nav_ros/ros.h>`, Python on the bus | [ROS2.md](ROS2.md#how-it-is-done) |
| Change a test or a limit | The `.test` file, `scripts/run_local_tests.sh` | [TESTING.md](TESTING.md) |
