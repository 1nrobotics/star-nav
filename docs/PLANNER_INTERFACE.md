# Planner Interface

Star Nav moves three robots with two planners: the quadrotor flies with
EGO-Planner; the Lite3 quadruped and the T1 humanoid walk with the ground
version of CMU's local planner. A third, the lite planner, moves a legged
robot when asked for by name. This page describes the one interface the
planners sit behind:
what a planner takes and gives, how a robot gets its planner, where each
planner's files are, and how to add a planner or a kind of robot. For what
each planner does inside, see [GROUND_PLANNING.md](GROUND_PLANNING.md) and
[planner/lite/README.md](../planner/lite/README.md).
Written November 2026; the lite planner was added in December 2026.

## Why

Before this, the planner was chosen in three places.
`planning_stack.xml` started EGO unless told `planner:=cmu`;
`exploration_ground.launch` started the CMU planner and the terrain filter,
and sent the simulator's lidar to a different topic for each case; the
quadrotor's launch files repeated EGO's sensor options. Adding a planner or
a kind of robot meant editing all of them.

Now there is one place, `star_nav_bringup/launch/planner.xml`, and one rule:
**a robot says what type it is; the type decides the planner.**

| `robot_type` | Robots | Planner | Also, by name |
|---|---|---|---|
| `aerial` | quadrotor (lightweight simulator, MuJoCo) | `ego` | |
| `legged` | Lite3 quadruped, T1 humanoid, AS2 quadruped with an arm, G1 humanoid with grippers | `cmu` | `lite` |

So a drone flies with EGO and a legged robot walks with the CMU planner.
This is a choice, not a limit of either planner's family: CMU publishes its
local planner in a ground version and an aerial version (see
[CMU's two planners](#cmus-two-planners)). Star Nav has the ground version,
as the `cmu` backend, and flies the quadrotor with EGO.
`planner:=auto` (the default) takes the type's planner; `planner:=<name>`
asks for one by name, and works where the table has the pair. A pair that is
not in the table stops the launch with an error naming it:

- `aerial:cmu`: the `cmu` backend is the ground version of CMU's planner.
  It plans in 2D and sends a ground vehicle's velocity. CMU's aerial version
  is not in this repository.
- `aerial:lite`: the lite planner steers a robot on the floor.
- `legged:ego`: EGO plans a quadrotor's flight. It moved the walking robots
  before the CMU planner was added, at a fixed height and through a filter
  that turned the lidar's scans into obstacle columns
  ([GROUND_PLANNING.md](GROUND_PLANNING.md) has the comparison). That path
  and its terrain filter were removed: each kind of robot has one default
  planner, the one made for it.

`legged:lite` is the one pair with a second planner:
`roslaunch star_nav_bringup exploration_lite3.launch planner:=lite`. The
lite planner (`planner/lite/`) is Star Nav's own: one Python package with no
ROS in its planning code, which runs under ROS 1 and ROS 2 from the same
files. It is here for a robot whose computer runs ROS 2, and as a planner
small enough to read in an afternoon; the default for a legged robot stays
`cmu`, which has many more runs behind it
([QUADRUPED.md](QUADRUPED.md#the-lite-planner)).

## Structure

```
exploration_sim.launch      robot_type aerial ┐
exploration_mujoco.launch   robot_type aerial ├─► planning_stack.xml
exploration_<robot>.launch  robot_type legged │     ├─ planner.xml          the interface
  └ exploration_ground.launch                 ┘     │    ├─ planners/ego.xml   EGO planner, trajectory
                                                    │    │                     server
                                                    │    ├─ planners/cmu.xml   terrain analysis, local
                                                    │    │                     planner, path follower,
                                                    │    │                     waypoint router
                                                    │    └─ planners/lite.xml  the lite planner (one node)
                                                    ├─ exploration manager (waypoints)
                                                    └─ RViz
```

`navigation_ground.launch` starts `planner.xml` alone for a `legged` robot,
on a SLAM's odometry and scans and without the simulator
([EXTERNAL_LOCALIZATION.md](EXTERNAL_LOCALIZATION.md)).

- **`planner.xml`** is the interface. Its arguments describe the robot, the
  world and the sensor, not a planner. It resolves `robot_type` and
  `planner` to a backend and includes `planners/<backend>.xml`. It names no
  planner outside the table.
- **`planners/<backend>.xml`** is everything one planner needs, including
  what it puts in front of itself. Every backend is included the same way,
  with all of `planner.xml`'s arguments; it declares the ones it uses and
  says which kind of command it gives. The waypoint router, for instance,
  belongs to the CMU backend.
- **The simulator's launch file** no longer knows which planner runs. It
  publishes the raw sensor data on fixed topics and accepts both kinds of
  command.

## Where each planner's files are

Each planner's code is in its own folder, so one can be read or replaced
without touching the other:

| | `ego` | `cmu` | `lite` | Shared |
|---|---|---|---|---|
| Source packages | `planner/ego/` (`plan_manage`, `plan_env`, `bspline_opt`, `path_searching`, `traj_utils`) | `planner/cmu/` (`local_planner`, `terrain_analysis`) | `planner/lite/` (`star_nav_lite`) | `planner/exploration_manager` (waypoint missions) |
| Launch | `star_nav_bringup/launch/planners/ego.xml` | `star_nav_bringup/launch/planners/cmu.xml` | `star_nav_bringup/launch/planners/lite.xml`; on its own, `planner/lite/launch/` | `launch/planner.xml`, `launch/planning_stack.xml` |
| Helper nodes | none | `cmu_waypoint_router.py`, `cmu_turn_guard.py` in `star_nav_bringup/scripts/planners/cmu/` | none: route, turn guard and the check of a person's command are in its one node | `scripts/frontier_explorer.py`, `frontier_map.py`; `nav_utils.py` (point clouds and grids, imported by all of them) |
| License | GPLv3 | BSD (the helper nodes are this project's) | MIT | |

Package names did not change with the folders (`ego_planner`, `plan_env`,
`local_planner`, ...), so `rosrun`, `roslaunch` and `find_package` work as
before. One thing still crosses the line: each simulator launch file and
RViz configuration names its planner's display topics (EGO's trajectory
markers for the quadrotor, the CMU planner's paths and terrain map for the
walking robots; the lite planner sends its route to the topic the `cmu`
backend's router uses, `/cmu_route`, so the viewer and RViz show it).
`exploration_manager` depends on no planner.

## The contract

What a backend takes and gives. Everything outside the planner (the
simulator's bridge, the exploration manager, frontier exploration, the
tests) relies on this and nothing else.

### Topics

| Direction | Topic | Type | Notes |
|---|---|---|---|
| in | `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | Where to go, world frame. A 2D planner ignores z. A new goal replaces the old one. |
| in | `/drone_<id>_<odom_topic>` | `nav_msgs/Odometry` | The robot's pose and velocity, world frame. |
| in | `/drone_<id>_<cloud_topic>` | `sensor_msgs/PointCloud2` | Lidar returns in the world frame (`sensor:=lidar`). |
| in | `/drone_<id>_<depth_topic>`, `/drone_<id>_<camera_pose_topic>` | `sensor_msgs/Image`, `geometry_msgs/PoseStamped` | Depth image and the camera's pose (`sensor:=depth`). |
| out | `/drone_<id>_planning/pos_cmd` | `quadrotor_msgs/PositionCommand` | Command kind `position`: setpoints (position, velocity, acceleration, yaw). |
| out | `/cmd_vel` | `geometry_msgs/TwistStamped` | Command kind `velocity`: body frame, forward, sideways and turn rate. |
| in | `/cmd_vel_manual` | `geometry_msgs/TwistStamped` | Command kind `velocity` only: a person's command, or that of a mission that takes the robot up to something (`fetch_mission.py`), body frame. While it keeps coming (0.5 s) it goes to `/cmd_vel` in place of the planner's, as far as the robot stays clear of obstacles. |
| out | `/cmd_vel_manual/blocked` | `std_msgs/Bool` | Command kind `velocity` only: whether an obstacle stopped the last manual command (the robot turns but does not walk). |

A backend gives one kind of command, and the simulator's bridge listens for
both: the quadrotor follows position setpoints, a walking robot's policy a
velocity ([SIM_ARCHITECTURE.md](SIM_ARCHITECTURE.md)). The operator's console
([CONSOLE.md](CONSOLE.md)) uses these topics and parameters only.

The `drone_<id>_` prefix is EGO-Planner's naming, kept for every robot so
that RViz configurations and tests work for all of them. A ground backend takes
`odom_topic` and `cloud_topic` also as an absolute name
(`/star_slam/local_odometry`), which gets no prefix.

A backend that commands a velocity sends zero when it has had no new odometry
for `odom_timeout`. A person's command still passes.

### Parameters

What was resolved is on the parameter server, for tests and tools that need
to know:

| Parameter | Values | Set by |
|---|---|---|
| `/planner/backend` | `ego`, `cmu`, `lite` | `planner.xml` |
| `/planner/robot_type` | `aerial`, `legged` | `planner.xml` |
| `/planner/command` | `position`, `velocity` | the backend |
| `/planner/max_vel` | m/s | `planner.xml` (its `max_vel`) |

### Arguments of `planner.xml`

| Group | Arguments | Meaning |
|---|---|---|
| Choice | `robot_type`, `planner` | See the table above. |
| Topics | `drone_id`, `odom_topic`, `cloud_topic`, `depth_topic`, `camera_pose_topic` | Names without the `/drone_<id>_` prefix. With a ground backend `odom_topic` and `cloud_topic` may be absolute. |
| World | `map_size_x`, `map_size_y`, `map_size_z` | Metres. |
| World (ground) | `map_center_x`, `map_center_y`, `world_frame` | The middle of the map (0, 0), and the frame of the odometry, the scans and the goals (`world`). |
| Safety (ground) | `odom_timeout` | Seconds without new odometry until the robot is sent to a stop (0.5). |
| Robot | `max_vel`, `max_acc`, `obstacles_inflation` | Speed and acceleration limits; clearance to keep (at least the robot's radius). |
| Robot (ground) | `robot_height` | Higher things are overhead, not obstacles. |
| | `robot_length`, `robot_width`, `robot_radius` | The box around the robot (from its description, `config/robots/<robot>.yaml`), and how close to an obstacle its route may pass. |
| Sensor | `sensor`, `lidar_offset`, `cx`, `cy`, `fx`, `fy` | `depth` or `lidar`; lidar position in the body frame; camera intrinsics. |
| EGO options | `lidar_raycasting`, `lidar_max_hits`, `sliding_map`, `sliding_size`, `show_occ_time`, `planning_horizon`, `obj_num`, `visualization_min_height`, `visualization_max_height` | Used by `planners/ego.xml` only. |
| CMU options | `cmu_obstacle_height`, `cmu_path_scale`, `cmu_min_path_scale`, `cmu_turn_room` | Used by `planners/cmu.xml` only. `cmu_turn_room` is the robot's `turn_room` in `exploration_ground.launch`: the room it is given before a turn on the spot (0: none). |
| Lite options | `lite_max_step`, `lite_turn_room`, `lite_min_vel` | Used by `planners/lite.xml` only: the robot's `max_step` (the highest step it walks up), `turn_room` and `min_vel` (the slowest it is sent to walk) in `exploration_ground.launch`. |

The groups marked (ground) are for `cmu` and `lite`; the other groups above
the backends' options mean the same to every backend. A backend's own
options are named for it and have defaults, so a launch file that does not
care never sets them.

A backend receives all of these (`pass_all_args`) and declares, without a
default, the ones it uses: a missing one stops the launch. What only one
backend needs to know stays inside its file (the CMU backend's turn rate and
path folder, EGO's flight type).

## The backends

| | `ego` | `cmu` (CMU's ground version) | `lite` |
|---|---|---|---|
| Plans in | 3D (B-spline optimization on a voxel map) | 2D (one of 343 pre-computed paths on a terrain map) | 2D (A* on a height map, then a point on the route to walk at) |
| Command | position setpoints | velocity | velocity |
| Sensors | depth camera or lidar | lidar only | lidar only |
| Robots | aerial | legged | legged, by name |
| Ramps and steps | not applicable | ground, by terrain analysis | ground, up to the robot's `max_step` a cell |
| Goal behind a wall | may get stuck: local planner only | routed by the waypoint router (A*) | routed (A*) |
| Frontier exploration (`explore:=frontier`) | yes, in MuJoCo: a frontier is a goal like any other, flown to directly | yes: the waypoint router finds the way to a frontier | yes: the frontier explorer sends it goals and it finds the way (one run, [QUADRUPED.md](QUADRUPED.md#the-lite-planner)) |
| Language, nodes | C++, 2 | C++ and Python, 5 | Python, 1 |
| ROS | 1 | 1 | 1 and 2 |
| Extra files | none | path set, `scripts/fetch_cmu_paths.sh` | none |
| License | GPLv3 | BSD | MIT |

What the EGO backend derives from the common arguments (it was spread over
the launch files before):

| Setting | Value |
|---|---|
| Map's input | the depth image and camera pose, or `cloud_topic` with `sensor:=lidar` |
| Ray casting of the cloud | `sensor:=lidar` and `lidar_raycasting:=true` |
| Hits per map update | `lidar_max_hits` with the lidar, 1 with the depth camera |

### CMU's two planners

CMU publishes its local planner twice. Both pick a path from a pre-computed
set and follow it; they differ in what the paths are and what is commanded:

| | Ground version | Aerial version |
|---|---|---|
| Repository | [autonomous_exploration_development_environment](https://github.com/HongbiaoZ/autonomous_exploration_development_environment) | [aerial_navigation_development_environment](https://github.com/caochao39/aerial_navigation_development_environment) |
| Paths | 343 in 7 groups, in the plane | 4,375 in 25 groups, in 3D |
| Obstacles | lidar points after terrain analysis (height above the ground) | a range sensor's point cloud |
| Command | velocity (forward, turn rate) | attitude (roll, pitch, yaw rate, vertical speed) |
| License | BSD (each `package.xml`) | CMU non-commercial |
| In Star Nav | yes: `planner/cmu/`, backend `cmu` | no |

The aerial version's numbers are read from its code (branch
`melodic-noetic`, commit `0dcc4b1`); it was not built or run here. It would
be one more backend for `aerial` (see below). Its command is a third kind,
an attitude command, and its license does not allow commercial use, which
would have to be recorded in [LICENSES.md](LICENSES.md).

## Adding a planner

1. Put its packages in `planner/<name>/` and its helper nodes in
   `star_nav_bringup/scripts/planners/<name>/`.
2. Write `launch/planners/<name>.xml`. Declare the common arguments it
   uses; subscribe to the goal, the odometry and the sensor topics above;
   publish one of the two kinds of command and set `/planner/command`
   to it. Refuse what it cannot do (the CMU backend refuses
   `sensor:=depth`).
3. In `planner.xml`: add the rows of the `backend` table for the robot
   types it can move. There is no include to add: the backend's file is
   found by its name. Options a robot's launch file must be able to set go
   in `planner.xml` too, prefixed with the planner's name.
4. Add it to `NODES`, `COMMAND` and `BY_NAME` (and to `PLANNERS` when it
   is a type's default) in
   `star_nav_bringup/test/test_planner_interface.py` and to the smoke tests
   of the robots it moves (`lite3_smoke.test planner:=lite` is the step
   `lite3-lite`).
5. Record its license in [LICENSES.md](LICENSES.md).

## Adding a kind of robot

A robot type is a name in the `backend` table of `planner.xml` with its
default planner. A wheeled robot, for instance, would add `wheeled:auto` and
`wheeled:cmu`, both `cmu`, and a launch file that sets `robot_type` to
`wheeled` for `exploration_ground.launch`, as `exploration_t1.launch` sets
`legged`. A second planner for a type is one more row (`legged:<name>`),
chosen with `planner:=<name>`. The simulator side of a new robot is in
[SIM_ARCHITECTURE.md](SIM_ARCHITECTURE.md).

## Tests

- `star_nav_bringup/test/test_planner_interface.py` loads every robot's
  launch file the way `roslaunch` does, without starting anything, and
  checks which planner would run, that a pair outside the table is refused
  (and the CMU planner with the depth camera), that `launch/planners/` holds
  exactly the table's backends, and that the planner is wired to the robot's
  topics, or to a SLAM's by `navigation_ground.launch`. It runs in a second:
  the `launch` step of `./scripts/run_local_tests.sh`.
- The smoke tests run each pair for real: `sim_smoke.test`,
  `mujoco_smoke.test` and `mujoco_frontier_smoke.test` (aerial, ego),
  `lite3_smoke.test`, `t1_smoke.test` and `frontier_smoke.test` (legged,
  cmu), `lite3_smoke.test planner:=lite` (legged, lite). They are the
  `aerial` and
  `legged` groups of `./scripts/run_local_tests.sh`; what each must show is
  in [TESTING.md](TESTING.md).
- The lite planner has its own tests, which need no simulator
  (`planner/lite/test/`: the steps `lite-unit` and, under ROS 2,
  `lite-ros2`), and its mission under ROS 2 (`lite3-lite-ros2`, and
  `lite3-lite-smoke-ros2` from the launch files here): the backend is the
  same code under both, so a change to it is tested under both.

## Limits and next steps

- **The command is still one of two kinds.** A planner that outputs a path
  (for a robot's own controller) would be a third.
- **No common status.** Whether a goal was reached, is blocked or was given
  up is judged by whoever sent it, from the odometry (the exploration
  manager, the frontier explorer). A `/planner/status` topic every backend
  publishes would let them share that, and is what a "go to" command needs
  to return ([issue #58](https://github.com/1nrobotics/star-nav/issues/58)).
- **Paths for display differ**: EGO publishes markers, the CMU planner
  `nav_msgs/Path` in the vehicle frame. The simulator's bridge takes both.
- **The table is in a launch file.** `roslaunch` cannot read it from a
  configuration file, so a new robot type is an edit of `planner.xml`.
