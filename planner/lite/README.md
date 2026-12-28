# star_nav_lite: the lite planner

A small planner for a robot that walks or drives on the floor. It takes
odometry and lidar scans, and gives a velocity. It is one Python package that
runs **unchanged under ROS 1 and ROS 2**, needs numpy and nothing else, and
has nothing to compile or download.

- ROS 1 Noetic, ROS 2 Humble and ROS 2 Jazzy (tested), from the same files.
- About 1300 lines of Python; the planning itself knows nothing of ROS and is tested
  without it.
- MIT, original code of this repository.

It is the `lite` backend of Star Nav's planner interface
([docs/PLANNER_INTERFACE.md](../../docs/PLANNER_INTERFACE.md)), for a legged
robot, asked for by name (`planner:=lite`). The legged robots' default
planner stays `cmu`.

## What it does

```
lidar scans ──► height map ──► obstacles ──► route (A*) ──► velocity ──► /cmd_vel
odometry  ─────────┘                            ▲              ▲
goal ───────────────────────────────────────────┘              │
a person's command (cmd_manual) ───────────────────────────────┘
```

- **Height map** (`terrain.py`). A grid of the floor: in each cell the lowest
  lidar return (the ground) and the highest one below the robot's height.
  A cell is an obstacle when something stands on it higher than the step the
  robot climbs, or when its ground is a ledge higher than that step. A ramp
  and low stairs are floor; a table top above the robot is not in the way.
  Returns more than `max_above` above the robot's body (a ceiling) are left
  out.
- **Route** (`grid.py`). A* over the grid, no nearer to an obstacle than
  `robot_radius` and, where there is room, `clearance` away. A goal that
  cannot be reached gets a route to the nearest place that can; the robot
  stops there (`unreachable`) until it has a route that ends elsewhere.
- **Velocity** (`navigator.py`). The robot walks at a point `look_ahead` along
  the route, turns on the spot when the route is behind it, and slows down
  to arrive. Before a turn on the spot it steps to where it has `turn_room`.
  It does not walk into an obstacle that is in its way: it stops, steps
  clear and asks for a new route. When a new goal comes it walks on along
  the old route until the new one is there.
- **Watchdogs.** No odometry for `odom_timeout`, or no scan for
  `scan_timeout`: the command is a stop.
- **A person's command** on `cmd_manual` takes the planner's place for
  `manual_timeout`, and is refused when it would walk the robot into an
  obstacle (`manual_blocked`).

## One code base, two ROS versions

The planner is written once. Only the thin layer that talks to ROS differs:

```
star_nav_lite/
  grid.py terrain.py navigator.py   the planner: numpy only, no ROS
  node.py                           the node: topics, parameters, timers,
                                    written against the bus below
  rosio/__init__.py                 the bus: what a node may ask of ROS
  rosio/ros1.py                     the bus on rospy      (53 lines)
  rosio/ros2.py                     the bus on rclpy      (103 lines)
  rosio/local.py                    the bus in one process, with its own
                                    clock: for tests, no ROS at all
  rosio/convert.py                  messages <-> plain values; the same file
                                    for both, since the message packages have
                                    the same names and fields
```

`rosio.connect()` picks the bus by `ROS_VERSION`, which either ROS sets.
`package.xml` (format 3, with conditions) and `CMakeLists.txt` build the
package with catkin or with colcon/ament, whichever is there.

A node gets from the bus: `param`, `now`, `subscribe`, `advertise`, `timer`,
`log`, `spin`. The scripts in `scripts/` use nothing else, so each of them
also runs under both.

What the ROS 2 side does that rospy did by itself, all in `rosio/ros2.py`:

- **Quality of service.** Odometry and scans are taken best-effort, depth 1
  (from a reliable publisher and from a driver's sensor-data publisher
  alike). A node that needs the newest message of a large topic of our own
  nodes asks for it reliably (`newest=True`; the CMU backend's terrain
  map, [docs/ROS2.md](../../docs/ROS2.md)). `~state`, `~map` and `route`
  are latched (transient local): who subscribes later gets the last one,
  when it subscribes transient local too.
- **Parameters** given in a launch file or on the command line keep their
  type; the others are declared with their defaults when asked for.
- **Ctrl-C and SIGTERM** end the node's loop, and it exits with 0 (`ros2
  launch` reports "finished cleanly").
- **The time** is the node's clock: the computer's, or the simulator's with
  `use_sim_time:=true`.

## Try it in Star Nav's simulation (ROS 1)

After the build and the Lite3's download of
[docs/GETTING_STARTED.md](../../docs/GETTING_STARTED.md):

```bash
roslaunch star_nav_bringup exploration_lite3.launch planner:=lite
```

The robot walks the waypoint mission through the house; open
http://localhost:8080 to watch. The CMU planner's paths
(`fetch_cmu_paths.sh`) are not needed for it.

## Under ROS 2

```bash
mkdir -p ~/lite_ws/src && cp -r planner/lite ~/lite_ws/src/star_nav_lite
cd ~/lite_ws && colcon build && source install/setup.bash
ros2 launch star_nav_lite lite_nav.launch.py odom:=/Odometry cloud:=/cloud_registered frame:=camera_init
ros2 run star_nav_lite lite_goto.py 3 0  3 2  0 0 --ros-args -r odom:=/Odometry -r goal:=/move_base_simple/goal
```

Star Nav's simulator does not use ROS, so it serves both.
`lite_sim_bridge.py` puts it on ROS topics for either version: odometry,
scans, and the simulator's time on `/clock` (not with `sim_clock:=false`).
In the simulation the planner runs on that clock:

```bash
star_nav_bringup/scripts/mujoco_sim.sh --robot lite3 --world house --map-size 50 50 --sensor lidar --no-viewer   # where MuJoCo is
ros2 run star_nav_lite lite_sim_bridge.py
ros2 launch star_nav_lite lite_nav.launch.py use_sim_time:=true profile:=/path/to/lite3.yaml
ros2 run star_nav_lite lite_goto.py 3 4.5  4.5 -4.5  0 0 --ros-args -p use_sim_time:=true
```

(`lite_sim_bridge.py` imports the simulator's protocol: `PYTHONPATH` has to
hold this repository's `mujoco_sim/`, and Python needs pyzmq.)

[test/ros2_mission.sh](test/ros2_mission.sh) runs everything by itself: the
build, the tests, the planner alone from its launch file, and with
`--mission` the Lite3 in the house: checks of the topics, the parameters, a
person's command and goals as another node sees them
([test/ros2_live.py](test/ros2_live.py)), the 12 waypoints, a goal outside
the house, the watchdogs, and a clean end on Ctrl-C. Its header has the
commands, also for a ROS 2 container on a ROS 1 computer.

The rest of Star Nav (the full bridge `mujoco_bridge`, the exploration
manager, frontier exploration, the web console) is ROS 1 only. Under ROS 2
there is this planner, its simulator bridge and `lite_goto.py`.

## On a robot

The planner needs two things from the robot and gives one:

| | Topic | Type | From |
|---|---|---|---|
| in | `odom` | `nav_msgs/Odometry` | a lidar SLAM (FAST-LIO: `/Odometry`) |
| in | `cloud` | `sensor_msgs/PointCloud2` | the same (FAST-LIO: `/cloud_registered`), or the lidar's own scans with `cloud_frame: body` |
| in | `goal` | `geometry_msgs/PoseStamped` | RViz's "2D Nav Goal", `lite_goto.py`, your mission |
| in | `cmd_manual` | `geometry_msgs/TwistStamped` | a person's command; optional |
| out | `cmd_vel` | `geometry_msgs/TwistStamped`, or `Twist` with `cmd_stamped: false` | to the robot's driver: forward and sideways speed (m/s), turn rate (rad/s), in the robot's own frame |
| out | `manual_blocked` | `std_msgs/Bool` | |
| out | `route` | `nav_msgs/Path` | |
| out | `~state` | `std_msgs/String` | `idle`, `planning`, `moving`, `turning`, `blocked`, `arrived`, `unreachable`, `manual`, `no_odometry`, `no_scan` |
| out | `~map` | `nav_msgs/OccupancyGrid` | the obstacles it knows, for RViz |

```bash
# ROS 1
roslaunch star_nav_lite lite_nav.launch odom:=/Odometry cloud:=/cloud_registered frame:=camera_init profile:=/path/to/robot.yaml
# ROS 2
ros2 launch star_nav_lite lite_nav.launch.py odom:=/Odometry cloud:=/cloud_registered frame:=camera_init profile:=/path/to/robot.yaml
```

`profile` is a copy of [config/example.yaml](config/example.yaml), which has
every setting with its default and what it means. The ones to set for a
robot: its box (`robot_length`, `robot_width`, `robot_height`),
`robot_radius`, `turn_room`, `max_step`, `max_vel`, and `min_vel` where its
walk does not follow a slow command.

What is **not** here: the driver that turns `cmd_vel` into the robot's own
commands, and the SLAM. Both belong to the robot, on a `hardware/*` branch
([docs/HARDWARE.md](../../docs/HARDWARE.md)). The planner has not run on a
real robot yet; what is measured is in simulation and on recordings
([docs/QUADRUPED.md](../../docs/QUADRUPED.md#the-lite-planner)).

## Tests

```bash
python3 -B planner/lite/test/test_core.py      # the planner, no ROS
python3 -B planner/lite/test/test_node.py      # the node in a 2D world, no ROS
python3 -B planner/lite/test/test_convert.py   # messages, with the sourced ROS (1 or 2)
python3 -B planner/lite/test/test_ros2_bus.py  # the bus on rclpy, with ROS 2 sourced
planner/lite/test/ros2_mission.sh              # all of it under ROS 2
planner/lite/test/ros2_mission.sh --mission    # and the Lite3 in the house (simulator running)
```

`test_node.py` runs the node with a simulated robot and lidar
(`test/sim2d.py`) on the in-process bus: whole missions in a few seconds,
with the same node code that runs under ROS. In `scripts/run_local_tests.sh`
these are the steps `lite-unit`, `lite-ros2`, `lite3-lite` and
`lite3-lite-ros2`; `lite3-lite-smoke-ros2` is the mission of `lite3-lite`
under ROS 2, from the launch files every robot uses
([docs/TESTING.md](../../docs/TESTING.md)).

## Limits

- **The world stands still** unless `forget` is set: what the lidar saw once
  stays an obstacle. With `forget`, an obstacle not seen again for that long
  is dropped, except near the robot.
- **What the lidar has not seen is free.** The route may go through places
  not seen yet; it is planned again as the map grows.
- **The ground is the lowest return** of a cell: one return below the floor
  (a reflection) makes an obstacle of that cell.
- **An uneven floor, or odometry whose height drifts, becomes obstacles**
  where it makes a ledge above `max_step`: on one recording of a robot
  indoors 37 % of the way it walked
  ([docs/EXTERNAL_LOCALIZATION.md](../../docs/EXTERNAL_LOCALIZATION.md#measured)).
- **A map of fixed size** (`map_size_x`, `map_size_y` around `map_center_*`):
  the robot and its goals stay inside it.
- **No localisation and no stored map.** It plans in the odometry's frame,
  from what it sees in this run.
- **Python.** A new route takes a few ms across open floor; up to 0.4 s when the
  whole 50 x 50 m grid has to be searched (a goal that cannot be reached).
  Commands go out at 20 Hz from another thread and do not wait for it.
  In the simulation the node took an eighth of a core under ROS 1 and a
  third under ROS 2, for the same walk: rclpy takes about 0.5 ms for each
  message, and the simulator sends odometry at 245 Hz
  ([docs/QUADRUPED.md](../../docs/QUADRUPED.md#ros-1-and-ros-2-compared)).
- **A robot that does not walk slowly needs `min_vel`.** The simulated
  Lite3's walking policy stands still on a command of 0.2 m/s or less, in
  any direction (measured, [docs/QUADRUPED.md](../../docs/QUADRUPED.md#measured)).
  With the default `min_vel` (0.1 m/s) it never came to a goal 0.25 to
  0.32 m ahead of where it stood: the speed towards a near goal was below
  what it walks at. Its launch file gives `min_vel: 0.25`. The T1 and a real
  robot: not measured.

## The same logic elsewhere in this repository

The grid, the height map's rules, the guard before a turn and the check of a
person's command were first written for the `cmu` backend's helper nodes
(`star_nav_bringup/scripts/planners/cmu/`, ROS 1). The lite planner has its
own copies, so that it depends on no ROS version; the two are not shared
code today.
