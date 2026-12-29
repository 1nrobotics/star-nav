# Testing

How Star Nav is tested: the two kinds of robot and what each one runs, the
procedure, what every step must show to pass, and how a failure that does not
happen in every run is judged.

Tests run on your machine, with one script:

```bash
./scripts/run_local_tests.sh
```

Nothing runs on GitHub when you push ([CONTRIBUTING.md](../CONTRIBUTING.md)).

## The two kinds of robot

Every robot is of one type, and the type decides its planner
([PLANNER_INTERFACE.md](PLANNER_INTERFACE.md)). Code, tests, failures and
notes belong to one type or to both:

| | `aerial` | `legged` |
|---|---|---|
| Robots | quadrotor | Lite3 quadruped, T1 humanoid, AS2 quadruped with an arm, G1 humanoid with grippers |
| Planner | EGO-Planner (`planner/ego/`) | CMU local planner, ground version (`planner/cmu/`); by name (`planner:=lite`), the lite planner (`planner/lite/`) |
| Planner's nodes | `ego_planner_node`, `traj_server` | `terrainAnalysis`, `localPlanner`, `pathFollower`, `cmu_waypoint_router`, `cmu_turn_guard`; or `lite_nav` alone |
| Command | position setpoints | velocity |
| Mission | `exploration_manager` (waypoints), or `frontier_explorer.py` (`explore:=frontier`, MuJoCo) | `exploration_manager` (waypoints), or `frontier_explorer.py` (`explore:=frontier`) |
| Simulator | lightweight (`utils/uav_simulator/`), or MuJoCo | MuJoCo |
| Obstacle sensor | depth camera or lidar | lidar |
| Launch files | `exploration_sim.launch`, `exploration_mujoco.launch` | `exploration_lite3.launch`, `exploration_t1.launch`, `exploration_as2.launch`, `exploration_g1.launch` (all include `exploration_ground.launch`) |
| Status page | [QUADROTOR.md](QUADROTOR.md) | [QUADRUPED.md](QUADRUPED.md), [HUMANOID.md](HUMANOID.md) |
| Test group | `aerial` | `legged` |

A legged robot's launch file starts no EGO node, and the quadrotor's no CMU
node; nor does it use the quadrotor's lightweight simulator, marker node or
RViz panel (`utils/uav_simulator/`, `utils/rviz_gcs_plugin/`). The `launch`
step checks this. So a fault in EGO can only fail the
`aerial` group, and a fault in the CMU planner, in the lite planner or in a
walking policy only the `legged` group.

Both types share the exploration manager, the frontier explorer
(`frontier_explorer.py`, `frontier_map.py`, `nav_utils.py`), the planner interface
(`launch/planner.xml`, `planning_stack.xml`), the MuJoCo simulator and its
bridge (`mujoco_sim/`, `mujoco_bridge/`) and the mission
tests themselves (`star_nav_bringup/test/mission_test.py`: what the
waypoint test `sim_smoke_test.py` and the frontier test
`frontier_smoke_test.py` have in common).

## Steps

| Group | Step | What runs | Time |
|---|---|---|---|
| `common` | `lint` | `bash -n` on every shell script | seconds |
| | `build` | `catkin_make` | seconds when little changed |
| | `launch` | `test_planner_interface.py`: the planner each robot's launch file starts, that it is given the robot's sizes (`config/robots/<robot>.yaml`), and that a walking robot's launch files and RViz config use nothing of `utils/uav_simulator/` and `utils/rviz_gcs_plugin/` | seconds |
| | `pytest` | `mujoco_sim/tests`: the simulator, every robot; that each robot's description file is current | 20 s |
| | `console-unit` | `star_nav_console/test/test_console.py`: the operator's console without ROS, its gRPC service and the page's protobuf codec ([CONSOLE.md](CONSOLE.md)) | seconds |
| | `ros-unit` | `utils/star_nav_ros/test/test_roslaunch.py`: the reader of the ROS 1 launch files that ROS 2 starts them with, held to what `roslaunch` itself makes of the same files. Then `test_rviz.py` next to it: the rewriting of the ROS 1 RViz configurations for rviz2, without ROS | seconds |
| | `build-ros2` | `scripts/ros2/run.sh build --packages-up-to star_nav_bringup star_nav_console`: `colcon build` under ROS 2 Humble, in a container ([below](#the-missions-under-ros-2)) | seconds when little changed |
| | `launch-ros2`, `console-unit-ros2` | The tests of `launch` and `console-unit` under ROS 2: the same files, run in that container. `test_planner_interface.py` loads the launch files there with what starts them under ROS 2 (`star_nav_ros.roslaunch`). The image has no Node: `test_console.py` skips the test of the page's codec there | seconds |
| | `rviz-ros2` | `utils/star_nav_ros/test/test_rviz2.py`, in that container on a display without a screen (Xvfb): rviz2 loads each RViz configuration (`config/star_nav.rviz`, `config/star_nav_legged.rviz`) as rewritten for it, without an error, and subscribes to the topic of every display that is on; it takes a latched topic latched and another one not; a launch file's RViz node is started as rviz2 with that file's configuration ([ROS2.md](ROS2.md#watch-it-run)) | 15 s |
| `aerial` | `unit` | EGO's map unit tests (`plan_env`) | seconds |
| | `sim` | `sim_smoke.test`: the mission in the lightweight simulator | 1 min |
| | `mujoco` | `mujoco_smoke.test` in MuJoCo, twice: depth camera (`mujoco-depth`), lidar (`mujoco-lidar`) | 1 min each |
| | `mujoco-frontier` | `mujoco_frontier_smoke.test`: the quadrotor maps the area round its start without waypoints | 40 s |
| | `console-sim` | `console_sim_smoke.test`: the console flies the quadrotor in the lightweight simulator | 30 s |
| | `unit-ros2` | The tests of `unit` under ROS 2: the same two files, built by `colcon build` and run by `colcon test` | seconds |
| | `sim-ros2`, `mujoco-ros2`, `mujoco-frontier-ros2`, `console-sim-ros2` | The missions of `sim`, `mujoco` (`mujoco-depth-ros2`, `mujoco-lidar-ros2`), `mujoco-frontier` and `console-sim` under ROS 2: the same `.test` files, run by `python3 -m star_nav_ros.rostest` ([below](#the-missions-under-ros-2)) | as under ROS 1 |
| `legged` | `cmu-unit` | `test_turn_guard.py`: the rule of the turn guard, the node between the CMU path follower and the robot, and its stop without odometry. `test_waypoint_router.py`: how the waypoint router's grid counts terrain maps for and against a cell, that a wall out of the lidar's sight stays, and a route round such a wall. `test_goal_ahead.py`, `test_replay_check.py`: the two nodes for trying a planner on a recording ([EXTERNAL_LOCALIZATION.md](EXTERNAL_LOCALIZATION.md)) | seconds |
| | `lite-unit` | `planner/lite/test/`: the lite planner without ROS (`test_core.py`: map, route, velocity; `test_node.py`: its node walking a simulated robot through rooms), then its messages under ROS 1 (`test_convert.py`) | 10 s |
| | `lite-ros2` | `planner/lite/test/ros2_mission.sh` in a ROS 2 container: the lite planner built with colcon; the same three tests with ROS 2's Python and messages; its layer on rclpy (`test_ros2_bus.py`); and the planner started alone from its launch file, which has to warn that it has no odometry and end cleanly on Ctrl-C | 20 s |
| | `lite3` | `lite3_smoke.test`: the Lite3 walks the mission through the house | 3 min |
| | `lite3-lite` | `lite3_smoke.test planner:=lite`: the same mission with the lite planner | 3 min |
| | `lite3-lite-ros2` | `ros2_mission.sh --mission`: the Lite3 in the house with the lite planner under ROS 2, the simulator on this computer and the nodes in the ROS 2 container ([below](#the-lite-planner-under-ros-2)) | 4 min |
| | `t1` | `t1_smoke.test`: the T1 walks the mission through the house | 3 min |
| | `as2` | `as2_smoke.test`: the AS2 with its arm walks the mission through the house, round the corridor with the steps | 4 min |
| | `g1` | `g1_smoke.test`: the G1 with its grippers walks the mission through the house, round the corridor with the steps | 4 min |
| | `fetch` | `test_fetch_mission.py` (`fetch-unit`: the mission's steps and failures, without a simulator), then `fetch_smoke.test`: the G1 takes a bottle from one table in the house to another | 2 min |
| | `frontier` | `test_frontier_map.py` (`frontier-unit`: the map, and the explorer's rule for a robot that stands still), then `frontier_smoke.test`: the Lite3 maps the house without waypoints | 2 min |
| | `console-lite3` | `console_lite3_smoke.test`: the console drives the Lite3 in the house, and streams its camera | 40 s |
| | `cmu-unit-ros2` | The tests of `cmu-unit` under ROS 2: the same files, in the container | seconds |
| | `lite3-ros2`, `lite3-lite-smoke-ros2`, `t1-ros2`, `as2-ros2`, `g1-ros2`, `fetch-ros2`, `frontier-ros2`, `console-lite3-ros2` | The missions of `lite3`, `lite3-lite`, `t1`, `as2`, `g1`, `fetch`, `frontier` and `console-lite3` under ROS 2: the same `.test` files, run by `python3 -m star_nav_ros.rostest` ([below](#the-missions-under-ros-2)). `frontier-ros2` runs `test_frontier_map.py` there first (`frontier-unit-ros2`), `fetch-ros2` `test_fetch_mission.py` (`fetch-unit-ros2`) | as under ROS 1 |

The times are from one machine (2026-11-26, `mujoco-frontier` 2026-11-27,
the lite planner's steps 2026-12-08). With every step that has one under
ROS 2 as well (38 results) the whole script took 34 to 36 minutes there
(2026-12-10, three runs), and 35 minutes with `rviz-ros2`, the 39th
(2026-12-12, one run). A mission that fails takes longer, its waypoints
time out one after the other (a `t1` with a fall: 7 min, not 3).

`lite-ros2` and `lite3-lite-ros2` need Docker and a ROS 2 image (`docker
pull ros:humble-ros-base`; another one with `STAR_NAV_ROS2_IMAGE`).
`lite3-lite-ros2` starts the simulator itself, new for each run, and stops
it; the container is on this computer's network (`--network host`) with
`ROS_LOCALHOST_ONLY=1`, in ROS domain 47 as the other missions' nodes
under ROS 2. The container needs `python3-zmq`: with the plain
image the script installs it with apt in each run, which needs the network.

`build-ros2` and the other steps under ROS 2 (the unit tests `launch-ros2`,
`console-unit-ros2`, `rviz-ros2`, `unit-ros2`, `cmu-unit-ros2`; the missions `sim-ros2`,
`mujoco-ros2`, `mujoco-frontier-ros2`, `console-sim-ros2`; `lite3-ros2`,
`lite3-lite-smoke-ros2`, `t1-ros2`, `frontier-ros2`, `console-lite3-ros2`)
need Docker only:
`scripts/ros2/run.sh` builds their image (`star-nav-ros2:humble`, from
`scripts/ros2/Dockerfile`) the first time, which needs the network.

```bash
./scripts/run_local_tests.sh                    # everything
./scripts/run_local_tests.sh common aerial      # groups
./scripts/run_local_tests.sh lint mujoco-lidar  # single steps
./scripts/run_local_tests.sh --repeat 10 t1     # a mission, 10 times
./scripts/run_local_tests.sh --help
```

The summary lists the steps under their group. Logs are in
`/tmp/star_nav_tests` (`STAR_NAV_TEST_LOG_DIR`), one file per step.

## Procedure

1. **Once**: build the workspace, `./scripts/setup_mujoco_env.sh --lite3 --t1 --as2 --g1`
   and `./scripts/fetch_cmu_paths.sh`. Leave any conda or virtual
   environment: ROS needs the system Python.
2. **While you work**: run `common` and the group of the code you change.

   | Change in | Run |
   |---|---|
   | `planner/ego/`, `launch/planners/ego.xml`, `exploration_sim.launch`, `exploration_mujoco.launch`, `utils/uav_simulator/`, `utils/rviz_gcs_plugin/`, `config/star_nav.rviz` | `common aerial` |
   | `planner/cmu/`, `launch/planners/cmu.xml`, `scripts/planners/cmu/`, `exploration_ground.launch`, `exploration_lite3.launch`, `exploration_t1.launch`, `exploration_as2.launch`, `exploration_g1.launch`, `config/star_nav_legged.rviz` | `common legged` |
   | `planner/lite/`, `launch/planners/lite.xml` | `common lite-unit lite-ros2 lite3-lite lite3-lite-smoke-ros2 lite3-lite-ros2` while you work; `common legged` before you push |
   | `planner/exploration_manager/`, `frontier_explorer.py`, `frontier_map.py`, `nav_utils.py`, `launch/planner.xml`, `planning_stack.xml`, `mujoco_sim/`, `mujoco_bridge/`, `star_nav_bringup/test/`, `utils/` (but its quadrotor-only folders above), `star_nav_console/` | everything |
   | Shell scripts | `lint` |
   | Documentation, `site/` | nothing; `launch` when launch commands changed |

3. **Before you push**: run everything. The push is good when no step says
   `FAIL` and nothing of the type you changed says `SKIP`.
   Ctrl-C ends the script (exit status 130): the step that runs is
   stopped, a mission's container and simulator with it, and no other step
   starts.
4. **A step failed**: read its log and decide what it is (see
   [Failures that do not happen every time](#failures-that-do-not-happen-every-time)).
   Do not run it again until it passes without knowing why it failed.
5. **In the pull request**: paste the summary. For a step that was run
   again, give both results and the reason.

## What a step must show

| Result | Meaning |
|---|---|
| `PASS` | Every check below held. With `--repeat N`: in all N runs. |
| `FAIL` | A check did not hold, or the step could not run (no ROS, no simulator environment). |
| `SKIP` | A legged mission whose robot or path set is not downloaded, a console mission under ROS 1 without gRPC for Python, `lite-ros2` and `lite3-lite-ros2` without Docker or the ROS 2 image, or `build-ros2` and the other `-ros2` steps without Docker. Not a pass. |

`lint`, `build`, `unit`, `launch`, `pytest`, `console-unit`, `ros-unit`, `build-ros2`, `cmu-unit`, `lite-unit`, `lite-ros2` and `frontier-unit` pass when
every script parses, the build succeeds and every test case passes; and so
do `launch-ros2`, `console-unit-ros2`, `rviz-ros2`, `unit-ros2`,
`cmu-unit-ros2` and `frontier-unit-ros2`.

### ROS 1 and ROS 2, step by step

Every step that runs under ROS 1 has one under ROS 2 that runs the same test
file with the same limits:

| Under ROS 1 | Under ROS 2 | Test file |
|---|---|---|
| `build` | `build-ros2` | the workspace (under ROS 2: what `star_nav_bringup` and `star_nav_console` need) |
| `launch` | `launch-ros2` | `star_nav_bringup/test/test_planner_interface.py` |
| `console-unit` | `console-unit-ros2` | `star_nav_console/test/test_console.py` |
| `unit` | `unit-ros2` | `planner/ego/plan_env/test/test_raycast.cpp`, `test_grid_map.cpp` |
| `sim`, `mujoco-depth`, `mujoco-lidar`, `mujoco-frontier`, `console-sim` | the same name with `-ros2` | the same `.test` file |
| `cmu-unit` | `cmu-unit-ros2` | `star_nav_bringup/test/test_turn_guard.py`, `test_waypoint_router.py`, `test_goal_ahead.py`, `test_replay_check.py` |
| `lite-unit` | `lite-ros2` | `planner/lite/test/test_core.py`, `test_node.py`, `test_convert.py` (and, under ROS 2 only, `test_ros2_bus.py` and the planner started alone) |
| `lite3`, `t1`, `as2`, `g1`, `fetch`, `frontier`, `console-lite3` | the same name with `-ros2` | the same `.test` file |
| `fetch-unit` (in `fetch`) | `fetch-unit-ros2` (in `fetch-ros2`) | `star_nav_bringup/test/test_fetch_mission.py` |
| `frontier-unit` (in `frontier`) | `frontier-unit-ros2` (in `frontier-ros2`) | `star_nav_bringup/test/test_frontier_map.py` |
| `lite3-lite` | `lite3-lite-smoke-ros2` | `lite3_smoke.test planner:=lite` |
| none | `rviz-ros2` | `utils/star_nav_ros/test/test_rviz2.py`: the ROS 1 RViz configurations in rviz2. No step starts RViz under ROS 1 |
| none | `lite3-lite-ros2` | the lite planner's own mission test, with the lite planner's package alone in a plain ROS 2 image ([below](#the-lite-planner-under-ros-2)) |

Three steps are not of one ROS: `lint` (shell scripts) and `pytest` (the
simulator, which has no ROS in it and is the same program for both) run
once, and `ros-unit` is the comparison of the two itself (it needs
`roslaunch`, so it runs under ROS 1; its second file, `test_rviz.py`, needs
no ROS).

### The waypoint mission

`sim`, `mujoco-depth`, `mujoco-lidar`, `lite3`, `lite3-lite`, `t1`, `as2` and `g1` run
the same mission and the same test (`sim_smoke_test.py`): 12 waypoints over
9 m x 9 m, lines 3 m apart. Times are simulated time in MuJoCo.

| Check | `sim` | `mujoco-depth`, `mujoco-lidar` | `lite3`, `lite3-lite`, `t1`, `as2`, `g1` |
|---|---|---|---|
| The mission reaches `FINISH` within | 180 s | 180 s | 420 s |
| Waypoints started | 12 of 12 | 12 of 12 | 12 of 12 |
| Waypoints that timed out | 0 (30 s each, reached within 0.5 m) | 0 (30 s, 0.5 m) | 0 (60 s, 0.3 m) |
| Path's extent in x and in y | 80 % of the area's side (7.2 m) | 7.2 m | 7.2 m |
| Contacts with obstacles (`/mujoco/contacts`) | not measured | 0 | 0 |
| Highest point of the body | | | house: Lite3 0.5 m, T1 0.8 m (it got onto the 0.21 m platform); not for the AS2 and the G1, which walk round it |
| EGO's map against the world | | see below | |

A waypoint is also reached by a robot that has stood still for 3 s within
1.5 m of it (`fsm/stall_radius`, `fsm/stall_time`; the log says `stopped
... m short`): a planner does not go right up to a goal next to an
obstacle.

Timeouts are read from `/rosout` (rostest starts no `rosout` node, so
`/rosout_agg` stays empty). For a walking robot, the ground and its feet on
the ramp, the platform and the steps are not contacts. A fall is not a check of its own: the robot
stops, so the waypoints after it time out. The script reads the simulator's
line about the fall from the log and puts it in the summary
(`t1 FAIL (t1 fell at t=76.18; ...)`).

The quadrotor in MuJoCo is also checked against the simulator's obstacles
(`map_accuracy.py`; [SENSORS.md](SENSORS.md#how-accuracy-is-checked)):

| Check | `mujoco-depth` | `mujoco-lidar` |
|---|---|---|
| Occupied voxels of the inflated map farther than 0.45 m from any obstacle | 1 % at most | 1 % at most |
| Lidar points farther than 2 cm from any surface | | 0.1 % at most |
| Pillars within 2.5 m of the quadrotor that are in the map | | 95 % at least |

### The missions under ROS 2

A step whose name ends in `-ros2` runs the test file of the step without
that ending under ROS 2 Humble: the same launch files, the same nodes built
from the same sources, the same test programs, the same limits.

| Type | Steps | Test file |
|---|---|---|
| `aerial` | `sim-ros2` | `sim_smoke.test` |
| | `mujoco-ros2`: `mujoco-depth-ros2`, `mujoco-lidar-ros2` | `mujoco_smoke.test`, and with `sensor:=lidar` |
| | `mujoco-frontier-ros2` | `mujoco_frontier_smoke.test` |
| `legged` | `lite3-ros2` | `lite3_smoke.test` |
| | `t1-ros2` | `t1_smoke.test` |
| | `as2-ros2` | `as2_smoke.test` |
| | `g1-ros2` | `g1_smoke.test` |
| | `fetch-ros2` | `fetch_smoke.test` |
| | `frontier-ros2` | `frontier_smoke.test` |

What a step must show is what its ROS 1 step must show
([The waypoint mission](#the-waypoint-mission), [Fetching](#fetching),
[Frontier exploration](#frontier-exploration)), the map's checks of the
quadrotor in MuJoCo among them.

| Part | How it runs |
|---|---|
| Build | `build-ros2`, once in a run of the script; a `-ros2` mission whose build failed is `FAIL` |
| Simulator | On this computer, new for each run, with the arguments the test's launch file gives it (`python3 -m star_nav_ros.rostest --args-of mujoco_sim.sh <package> <file.test>`). `sim-ros2` and `console-sim-ros2` start none: the lightweight simulator is nodes of the launch file, in the container |
| Nodes and test | In the container, on this computer's network with `ROS_LOCALHOST_ONLY=1`, in ROS domain 47 (`ROS_DOMAIN_ID` for another one): `python3 -m star_nav_ros.rostest <package> <file.test> start_sim:=false` (`sim-ros2`, `console-sim-ros2`: without `start_sim`); the package is `star_nav_bringup`, for the console's two `star_nav_console` |
| Result | The test program's exit status. A test that takes longer than its `time-limit` has failed; so has one whose nodes ended before it did |
| The robot's fall | In the simulator's log, `<step>.sim.log` |

The console's missions run there too (`console-sim-ros2`,
`console-lite3-ros2`): the gateway, its gRPC service and the test that
calls it are all in the container, whose image has gRPC for Python.

### The lite planner under ROS 2

`lite3-lite-ros2` runs `planner/lite/test/ros2_mission.sh --mission` in the
ROS 2 container: the Lite3 in the house, the simulator's bridge
(`lite_sim_bridge.py`), the planner from its launch file with the Lite3's
settings and `use_sim_time:=true`, and a checker that is a plain rclpy node
(`planner/lite/test/ros2_live.py`), so that what it sees is what any other
ROS 2 node sees. Every time is simulated time, from the bridge's `/clock`.

| Part | What must hold |
|---|---|
| Build and tests | As `lite-ros2` |
| Topics | The checker sends its first goal when the planner has subscribed to it (a goal is sent once, and its topic is not latched). `/odom` reaches a reliable subscriber; `/lite_nav/state`, `/lite_nav/map` and `/lite_nav/route` are offered latched (transient local) and reliable, `/cmd_vel` reliable; the planner asks for `/odom` and `/cloud` best effort |
| Parameters | 9 of the planner's, read through its parameter service, have the value and the type the profile, the launch file or the default gives them (`use_sim_time` true among them) |
| Commands without a goal | 54 to 66 in 3 s (20 Hz), all a stop, stamped within 0.1 s of `/clock`; state `idle` |
| A person's command | A turn at 0.6 rad/s goes out as it came in and nothing else does (state `manual`); 0.3 m/s forward where the way is free is not refused and walks the robot more than 0.5 m; the planner is back (`idle`) afterwards. Towards the wall 0.55 m ahead of the start: 10 messages in a row say `manual_blocked`, the command sent is a stop, and the robot's centre stays more than its half length from the wall |
| A goal as RViz sends it, 2.5 m away | `arrived` within 60 s and within 0.3 m; `moving` on the way; a route in the map's frame that ends at the goal; no command faster than `max_vel` (0.6 m/s) and one faster than 0.3 m/s; the latched map is 50 m x 50 m in 0.1 m cells with more than 100 obstacle cells |
| A goal 0.3 m ahead of the standing robot | `arrived` within 15 s, the robot more than 0.05 m from where it stood and within 0.25 m of the goal; no command to walk below the Lite3's `min_vel` (0.25 m/s: its walking policy stands still on 0.2 m/s or less) |
| A goal replaced on the way | The robot arrives at the new one and comes no nearer than 0.6 m to the old one |
| The mission | `lite_goto.py`: the 12 waypoints of `lite3_smoke.test`, each within 0.3 m in 60 s |
| A goal outside the house | `unreachable` within 90 s, the robot inside the house, between y = 4.0 m and 5.3 m (the wall is at 5.5 m); every command of the next 2 s is a stop |
| The watchdogs | With the bridge stopped: `no_odometry` within 2 s, and stops still sent at 20 Hz (34 to 46 in 2 s). Odometry from a best-effort publisher is taken (`no_scan` next), and scans from one are (the state leaves `no_scan`) |
| The end | The bridge exits with 0 on SIGTERM; `ros2 launch` on Ctrl-C exits with 0 and reports that the planner finished cleanly; no Python traceback in the planner's or the bridge's log |
| Contacts with obstacles | 0, by the simulator's count, over all of it |

The checks at the start count on where the house's walls are from the
robot's start, so the simulator has to be new for the run; the step starts
one each time. By hand: start the simulator as the script's header says,
then the `docker run` line there.

### Fetching

`fetch` runs `fetch_smoke.test` (`fetch_smoke_test.py`): the G1 walks to a
table in the house, takes the bottle, carries it to another table and puts it
down ([HUMANOID.md](HUMANOID.md#fetching-in-the-house)).

| Check | Limit |
|---|---|
| The mission reaches `FINISH` within | 300 s |
| Lines with `FAILED` in the mission's log | none |
| The bottle from its place on the goal table | 5 cm at most |
| The bottle's tilt | 5° at most |
| Contacts (`/mujoco/contacts`): the robot with anything but the floor, the bottle with anything but the fingers and the tables | 0 |

### Frontier exploration

No waypoints are given; both steps run the same test
(`frontier_smoke_test.py`). `frontier` (legged) runs `frontier_smoke.test`:
the Lite3 maps the house. `mujoco-frontier` (aerial) runs
`mujoco_frontier_smoke.test`: the quadrotor maps the pillar forest round its
start.

| Check | `frontier` | `mujoco-frontier` |
|---|---|---|
| The mission reaches `FINISH` within | 600 s | 240 s |
| Frontiers given up on a timeout, way home not finished, explorer's time limit reached | none | none |
| Share of the area that is known | 95 % at least, of the floor inside the walls (10.8 m x 10.8 m) | 95 % at least, of the exploration area with its margin (12 m x 12 m) |
| Distance from the start at the end | 0.6 m at most | 0.6 m at most |
| Contacts with obstacles | 0 | 0 |

`frontier_smoke.test` also takes `world:=rooms seed:=N` (a generated house
instead of the fixed one) and `robot:=t1`. No step runs it that way: the
steps stay on the fixed house, so that their results can be compared from
one change to the next. `skills/room-worlds/scripts/explore.py --seeds 1-10`
runs it over a range of houses and prints one record per house
([skills/room-worlds](../skills/room-worlds/SKILL.md)); a failure there is a
finding to record on the robot's page, not a failed step. The checks are the
same but for the coverage: it leaves out the footprints of the furniture
(the test's `not_counted`, empty in the steps), which no lidar sees into and
which take 5 to 11 % of a generated house's floor (seeds 1 to 200).

The start is where the robot is just before the trigger. (Until 2026-11-27
the test took it when it first saw `EXEC_FRONTIER`, up to a second later: a
walking robot has hardly moved by then, the quadrotor has flown 0.8 m.)

### The operator's console

`console-sim` (aerial: the quadrotor in the lightweight simulator's forest)
and `console-lite3` (legged: the Lite3 in the house) run the same test
(`star_nav_console/test/console_smoke_test.py`). It asks, through gRPC alone,
what an operator asks, in order ([CONSOLE.md](CONSOLE.md)):

| Check | `console-sim` | `console-lite3` |
|---|---|---|
| The console answers, with odometry and a waiting mission, within | 90 s | 90 s |
| The page and its schema are served | yes | yes |
| Manual control | flown east at top speed for 3 s: more than 1.5 m, mostly along x, height kept within 0.5 m | turned left at 0.5 rad/s by 1.45 rad within 8 s, then walked 3 s at 0.3 m/s: more than 0.4 m |
| After the commands end | at rest within 8 s, then less than 0.15 m in 3 s | the same |
| Route, `DONE` within 120 s, ending within 0.6 m of its last waypoint | (0, 0, 1), (0.8, 0.8, 1.5) | (0, 1.8), (0, 2.6), along the corridor |
| The camera, after the route | not checked (no colour camera) | 10 new images as JPEG within 30 s, each once, the last not of one colour (pixel spread over 10); `State.camera` true |
| The mission | starts, the robot goes 0.3 m within 30 s; 12 waypoints | the same |
| After Stop | the mission ends within 5 s; at rest as above | the same |
| Contacts with obstacles | not measured | 0 |
| The map | not empty | not empty |

The whole test must end within 300 s (`console-sim`) and 420 s
(`console-lite3`).

`console-sim-ros2` and `console-lite3-ros2` run the same two `.test` files
under ROS 2, with the same checks and limits
([above](#the-missions-under-ros-2)).

### Changing a check

The numbers are parameters of the `.test` files and defaults of the two test
scripts. A change that loosens one is a change of what the project promises:
say so in the pull request, with the measurement behind it, and update the
tables above.

## Failures that do not happen every time

A mission runs a planner, a simulator and, for the walking robots, a learned
policy; some faults show in one run of ten. They are recorded here with the
sign they leave, so that a failed step can be told apart from a new fault.

| Type | Steps | Fault | Sign in the log | How often | State |
|---|---|---|---|---|---|
| `aerial` | `sim`, `sim-ros2` | The lightweight simulator's forest has a ring next to the quadrotor's start: EGO cannot plan out of it | `ERROR! the drone is in obstacle. This should not happen.` within a second of the first goal, and every waypoint times out with the quadrotor about 0.2 m from its start | 1 of 4 runs on 2026-12-07 (not a measured rate); the forest is new on every run, and `rostest star_nav_bringup sim_smoke.test map_seed:=1328909892` repeats it | Open; [QUADROTOR.md](QUADROTOR.md#planner-faults) |
| `aerial` | `sim`, `sim-ros2` | In some of the lightweight simulator's forests EGO does not get past an obstacle next to the route | After a waypoint, `First 3 control points in obstacles! return false` many times a second (25 000 lines in a run), and the later waypoints time out with the quadrotor less than a metre from one of them | 1 of 6 new forests on 2026-12-09 (not a measured rate); `map_seed:=1061743488` repeats it, with the build before the ROS 2 port too | Open; [QUADROTOR.md](QUADROTOR.md#planner-faults) |
| `aerial` | `mujoco-lidar-ros2` | The test counts a waypoint too few though the quadrotor reached all 12 | `11 != 12 : unexpected number of waypoints`, and 12 lines `SUCCESS: Reached waypoint` in the same log | 1 run on 2026-12-29, while two videos were being encoded on the same computer; then 6 of 6 passed on the idle one | Open: the test counts changes of `/exploration/state`, and some states last 50 ms. The same day it once missed `FINISH`: all 12 reached, then `Timed out after 180 s waiting for FINISH state`, while another program had used up the computer's memory. Run missions on an otherwise idle computer |
| both | every step in MuJoCo with a lidar | The simulator crashes: the lidar's threads shared one `MjData` | The simulator's lines stop, no `fell` or `Contact`; `dmesg` has `segfault ... in libmujoco.so` | 1 of 20 missions of the G1 on 2026-12-29; a crash of 2026-12-28 in the same function | Fixed 2026-12-29: a copy for each thread (`lidar.py`), `test_lidar_threads_do_not_share_data` |
| `legged` | `t1`, `t1-ros2` | The T1 falls going down the house's 7 cm steps | `t1 fell at t=...`, then every later waypoint times out | 17 of 120 runs of the simulator alone; 3 of 20 runs of `t1` (2 of 10, then 1 of 10; all about 75 s into the mission); 2 of 4 on 2026-12-07 and 2026-12-08; 3 of 11 on 2026-12-10 (1 of 1, then 2 of 10). None in 3 more runs of the whole script that day. Under ROS 2, which has the same simulator and policy: none in the 15 runs of `t1-ros2` on 2026-12-09 and 2026-12-10, then 4 of 40 missions on 2026-12-11 (75 to 78 s into the mission; under ROS 1 in the same benches 3 of 44). It falls under both ([HUMANOID.md](HUMANOID.md#measured)) | Open; [HUMANOID.md](HUMANOID.md#limitations) |
| `legged` | `frontier` | The Lite3 goes down on the platform of the corridor's steps, after climbing them on a route south through the corridor | `Contact at t=...: world:walk/platform(...) / lite3/TORSO...` about 60 s into the mission, and no line about a fall; or, down on the steps themselves, `world:walk/step0(...) / lite3/TORSO...` and `lite3 fell at t=...`; then `[frontier] TIMEOUT: did not get home`, and the test fails with `exploration reported: [...]` | 1 of 230 runs of `frontier` (2026-11-30); the route goes up the steps in 10 of them. 1 of 228 on a branch that was not merged (2026-11-28). 1 of 11 (2026-12-02), on the steps | Open; [QUADRUPED.md](QUADRUPED.md#limitations) |

**Judging a failed step**

1. No sign from the table in the log: it is a new fault. Find the cause; do
   not push.
2. A sign from the table, and the change touches nothing that type of robot
   runs (first table of this page): run the step once more. If it passes,
   push, and report both runs in the pull request. If it fails again, treat
   it as a new fault.
3. A sign from the table, and the change does touch that type: one more run
   proves nothing. Measure the rate (`--repeat`) and compare it with the
   table's.

**Measuring a rate**

```bash
./scripts/run_local_tests.sh --repeat 20 t1
```

runs the mission 20 times, keeps each run's log (`t1.1.log` ...) and reports
`17/20 passed, 3 with a fall`. When the fault shows early in the mission, a
shorter scenario gives more runs in the same time; describe it in the pull
request so that it can be repeated.

**Claiming a fix**

A fault that showed in `k` of `n` runs is taken as fixed when at least
`3 n / k` runs of the same scenario with the fix show none. (With no failure
in `N` runs, the rate is below `3 / N` with 95 % confidence.) For 17 of 120
that is 22 runs. EGO's hang at the mission's first corner
([QUADROTOR.md](QUADROTOR.md#planner-faults)) showed in 3 of 39 runs: 39
were needed, and 80 were made. Then remove the row from the table and
record the fix on the robot's status page.

**A new fault** that cannot be fixed at once gets a row: its type, the steps
it fails, the sign in the log and the measured rate.

Rows that left the table by that rule, and where the fix is recorded:

| Type | Fault | Showed in | Runs without it | Record |
|---|---|---|---|---|
| `aerial` | EGO hangs at the mission's first corner | 3 of 39 | 80 | [QUADROTOR.md](QUADROTOR.md#planner-faults) |
| `aerial` | In `sim` and `sim-ros2`, waypoint 2 times out with the quadrotor 0.57 to 0.59 m from it and EGO silent: the speed left over when a trajectory ends | 13 of 19 in the forest of `map_seed:=1810335892` (8 of 12 under ROS 1, 5 of 7 under ROS 2) | 16 in that forest (8 and 8, 2026-12-10) | [QUADROTOR.md](QUADROTOR.md#planner-faults) |
| `legged` | The Lite3 touches the wall's end in `lite3`, turning round next to it | 1 of 21 | 65 (2026-11-30) | [QUADRUPED.md](QUADRUPED.md#a-turn-next-to-an-obstacle) |
| `legged` | The Lite3 touches the cabinet in `frontier`, turning round next to it | 1 of 76 | 230 (2026-11-30) | [QUADRUPED.md](QUADRUPED.md#a-turn-next-to-an-obstacle) |
| `legged` | On the mission's last leg the Lite3 walks into the corridor's north end and falls going up its steps (`lite3-ros2`): the waypoint router's route through a wall it had forgotten, and under ROS 2 a turn guard that got one terrain map in 16 | 1 of 15 under ROS 2 with a fall, and 1 of 14 with the last leg's timeout and no fall (2026-12-16, in code without the repair): 2 of 29, which asks for 44; none under ROS 1 | 48 under ROS 2 (2026-12-11), and 20 under ROS 1 | [QUADRUPED.md](QUADRUPED.md#the-routers-memory-of-walls) |
| `legged` | A frontier is given up in `frontier` | 1 of 56 | 250 (20, then 230 on 2026-11-30); the cause of the one run is not known | [QUADRUPED.md](QUADRUPED.md#limitations) |

To measure such a fault in the runs that pass, instead of counting the
ones that fail, see [skills/planner-lab](../skills/planner-lab/SKILL.md).
