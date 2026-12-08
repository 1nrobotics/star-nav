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
| Robots | quadrotor | Lite3 quadruped, T1 humanoid |
| Planner | EGO-Planner (`planner/ego/`) | CMU local planner, ground version (`planner/cmu/`); by name (`planner:=lite`), the lite planner (`planner/lite/`) |
| Planner's nodes | `ego_planner_node`, `traj_server` | `terrainAnalysis`, `localPlanner`, `pathFollower`, `cmu_waypoint_router`, `cmu_turn_guard`; or `lite_nav` alone |
| Command | position setpoints | velocity |
| Mission | `exploration_manager` (waypoints), or `frontier_explorer.py` (`explore:=frontier`, MuJoCo) | `exploration_manager` (waypoints), or `frontier_explorer.py` (`explore:=frontier`) |
| Simulator | lightweight (`utils/uav_simulator/`), or MuJoCo | MuJoCo |
| Obstacle sensor | depth camera or lidar | lidar |
| Launch files | `exploration_sim.launch`, `exploration_mujoco.launch` | `exploration_lite3.launch`, `exploration_t1.launch` (both include `exploration_ground.launch`) |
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
| `aerial` | `unit` | EGO's map unit tests (`plan_env`) | seconds |
| | `sim` | `sim_smoke.test`: the mission in the lightweight simulator | 1 min |
| | `mujoco` | `mujoco_smoke.test` in MuJoCo, twice: depth camera (`mujoco-depth`), lidar (`mujoco-lidar`) | 1 min each |
| | `mujoco-frontier` | `mujoco_frontier_smoke.test`: the quadrotor maps the area round its start without waypoints | 40 s |
| | `console-sim` | `console_sim_smoke.test`: the console flies the quadrotor in the lightweight simulator | 30 s |
| `legged` | `cmu-unit` | `test_turn_guard.py`: the rule of the turn guard, the node between the CMU path follower and the robot | seconds |
| | `lite-unit` | `planner/lite/test/`: the lite planner without ROS (`test_core.py`: map, route, velocity; `test_node.py`: its node walking a simulated robot through rooms), then its messages under ROS 1 (`test_convert.py`) | 10 s |
| | `lite-ros2` | `planner/lite/test/ros2_mission.sh` in a ROS 2 container: the lite planner built with colcon; the same three tests with ROS 2's Python and messages; its layer on rclpy (`test_ros2_bus.py`); and the planner started alone from its launch file, which has to warn that it has no odometry and end cleanly on Ctrl-C | 20 s |
| | `zsibot-unit` | `star_nav_zsibot/test/test_driver.py`: the rules of the driver for Zhishen's dog (when it asks for the control, when it sends sticks, the stop), without ROS, the SDK or a robot | seconds |
| | `zsibot-ros2` | `star_nav_zsibot/test/ros2_zsibot.sh` in the ROS 2 container, without network: the driver and the lite planner built with colcon, `zsibot_link` with Zhishen's SDK in it; `test_driver.py`; `test_link.py` (the driver, `zsibot_link` and a fake dog over UDP on this computer); the driver's node from its launch file, alone and with the fake dog ([below](#the-driver-for-zhishens-dog)) | 90 s |
| | `lite3` | `lite3_smoke.test`: the Lite3 walks the mission through the house | 3 min |
| | `lite3-lite` | `lite3_smoke.test planner:=lite`: the same mission with the lite planner | 3 min |
| | `lite3-lite-ros2` | `ros2_mission.sh --mission`: the Lite3 in the house with the lite planner under ROS 2, the simulator on this computer and the nodes in the ROS 2 container ([below](#the-lite-planner-under-ros-2)) | 4 min |
| | `lite3-zsibot-ros2` | `ros2_zsibot.sh --mission`: all of `zsibot-ros2`, then the Lite3 in the house with the lite planner, its velocity going through the driver, the SDK and the fake dog to the simulator | 5 min |
| | `t1` | `t1_smoke.test`: the T1 walks the mission through the house | 3 min |
| | `frontier` | `test_frontier_map.py` (`frontier-unit`: the map, and the explorer's rule for a robot that stands still), then `frontier_smoke.test`: the Lite3 maps the house without waypoints | 2 min |
| | `console-lite3` | `console_lite3_smoke.test`: the console drives the Lite3 in the house, and streams its camera | 40 s |

The times are from one machine (2026-11-26, `mujoco-frontier` 2026-11-27,
the lite planner's steps and the three of the driver for Zhishen's dog
2026-12-08); everything but those three takes about 20 minutes there. A mission that fails takes longer: its waypoints time out one after
the other (a `t1` in which the T1 fell: 7 min).

`lite-ros2` and `lite3-lite-ros2` need Docker and a ROS 2 image (`docker
pull ros:humble-ros-base`; another one with `STAR_NAV_ROS2_IMAGE`).
`lite3-lite-ros2` starts the simulator itself, new for each run, and stops
it; the container is on this computer's network (`--network host`) with
`ROS_LOCALHOST_ONLY=1`. The container needs `python3-zmq`: with the plain
image the script installs it with apt in each run, which needs the network.
`lite3-zsibot-ros2` is run the same way. It and `zsibot-ros2` also need
Zhishen's SDK (`star_nav_zsibot/scripts/fetch_zsibot_sdk.sh`, once), which
the container gets read-only. No step talks to a robot: the fake dog is at
127.0.0.1 on ports that are not the SDK's.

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

1. **Once**: build the workspace, `./scripts/setup_mujoco_env.sh --lite3 --t1`
   and `./scripts/fetch_cmu_paths.sh`. Leave any conda or virtual
   environment: ROS needs the system Python.
2. **While you work**: run `common` and the group of the code you change.

   | Change in | Run |
   |---|---|
   | `planner/ego/`, `launch/planners/ego.xml`, `exploration_sim.launch`, `exploration_mujoco.launch`, `utils/uav_simulator/`, `utils/rviz_gcs_plugin/`, `config/star_nav.rviz` | `common aerial` |
   | `planner/cmu/`, `launch/planners/cmu.xml`, `scripts/planners/cmu/`, `exploration_ground.launch`, `exploration_lite3.launch`, `exploration_t1.launch`, `config/star_nav_legged.rviz` | `common legged` |
   | `planner/lite/`, `launch/planners/lite.xml` | `common lite-unit lite-ros2 lite3-lite lite3-lite-ros2` while you work; `common legged` before you push |
   | `star_nav_zsibot/` | `common zsibot-unit zsibot-ros2 lite3-zsibot-ros2` while you work; `common legged` before you push |
   | `planner/exploration_manager/`, `frontier_explorer.py`, `frontier_map.py`, `nav_utils.py`, `launch/planner.xml`, `planning_stack.xml`, `mujoco_sim/`, `mujoco_bridge/`, `star_nav_bringup/test/`, `utils/` (but its quadrotor-only folders above), `star_nav_console/` | everything |
   | Shell scripts | `lint` |
   | Documentation, `site/` | nothing; `launch` when launch commands changed |

3. **Before you push**: run everything. The push is good when no step says
   `FAIL` and nothing of the type you changed says `SKIP`.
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
| `SKIP` | A legged mission whose robot or path set is not downloaded, a console mission without gRPC for Python, or `lite-ros2`, `lite3-lite-ros2`, `zsibot-ros2` and `lite3-zsibot-ros2` without Docker or the ROS 2 image, the last two also without Zhishen's SDK. Not a pass. |

`lint`, `build`, `unit`, `launch`, `pytest`, `console-unit`, `cmu-unit`, `lite-unit`, `lite-ros2`, `zsibot-unit` and `frontier-unit` pass when
every script parses, the build succeeds and every test case passes.

### The waypoint mission

`sim`, `mujoco-depth`, `mujoco-lidar`, `lite3`, `lite3-lite` and `t1` run
the same mission and the same test (`sim_smoke_test.py`): 12 waypoints over
9 m x 9 m, lines 3 m apart. Times are simulated time in MuJoCo.

| Check | `sim` | `mujoco-depth`, `mujoco-lidar` | `lite3`, `lite3-lite`, `t1` |
|---|---|---|---|
| The mission reaches `FINISH` within | 180 s | 180 s | 420 s |
| Waypoints started | 12 of 12 | 12 of 12 | 12 of 12 |
| Waypoints that timed out | 0 (30 s each, reached within 0.5 m) | 0 (30 s, 0.5 m) | 0 (60 s, 0.3 m) |
| Path's extent in x and in y | 80 % of the area's side (7.2 m) | 7.2 m | 7.2 m |
| Contacts with obstacles (`/mujoco/contacts`) | not measured | 0 | 0 |
| Highest point of the body | | | house: Lite3 0.5 m, T1 0.8 m (it got onto the 0.21 m platform) |
| EGO's map against the world | | see below | |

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

### The driver for Zhishen's dog

`zsibot-ros2` and `lite3-zsibot-ros2` run
`star_nav_zsibot/test/ros2_zsibot.sh` in the ROS 2 container. The robot's
place is taken by `star_nav_zsibot/test/fake_dog.py`, which speaks the
SDK's protocol as far as it was read off the SDK. **A pass says that our
side and the vendor's library do what is meant, down to the packets that
leave for the robot. It says nothing of what a real dog does with them**
([star_nav_zsibot/README.md](../star_nav_zsibot/README.md) lists what the
fake dog guesses).

| Part | What must hold |
|---|---|
| Build | colcon builds both packages, and `zsibot_link` with the SDK's library |
| `test_driver.py` | Every case passes |
| `test_link.py` | Every case passes: the robot's state arrives; the driver takes the control, stands the robot up, walks it with sticks of the right sign and gives the control back; the fake dog gets zero sticks within 0.6 s of a driver that hangs and within 0.5 s of one that is killed, and of SIGTERM or SIGINT to `zsibot_link`; none of 12 codes that are not allowed (stunts among them) reaches it; no stick beyond the limit; after a person takes the remote nothing more is sent until `go`; `estop` reaches it 5 times and holds; without the control the SDK passes on neither sticks nor a stop; a silent robot is `no_robot`; the calibration finds the fake dog's speeds within 2 %; with no robot at all `zsibot_link` still ends by itself |
| The driver alone | From its launch file with nothing set: it says that the robot will not be moved, and `no_robot`; `ros2 launch` on Ctrl-C exits with 0 and reports that it finished cleanly; no `zsibot_link` is left |
| The driver with the fake dog | A plain rclpy node (`test/ros2_driver_live.py`) sees: the state latched; a velocity does not move a robot that sits; an order that is none (`back_flip`) changes nothing and is refused in the log; `stand`, then a velocity: `moving`, with the stick the calibration gives (0.25 for 0.2 m/s); commands that stop: `ready` within 0.5 s; `estop` holds against a velocity and against `stand` until `go` |
| The end | On Ctrl-C the fake dog is left with zero sticks and the remote in control, and was never asked for a stunt |
| The mission (`lite3-zsibot-ros2`) | The driver gets the Lite3 standing in its control (`ready`) within 30 s; `lite_goto.py`: the 12 waypoints of `lite3_smoke.test`, each within 0.3 m in 60 s of simulated time; 0 contacts with obstacles by the simulator's count; the same end; the bridge exits with 0; no Python traceback in a log |

In the mission the planner runs on the simulator's clock and the driver on
the computer's, as on a robot. The robot in it is the Lite3 with its own
walking policy: the step shows that the chain from the planner through the
SDK carries a mission, not how Zhishen's dog walks.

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
| `aerial` | `sim` | The lightweight simulator's forest has a ring next to the quadrotor's start: EGO cannot plan out of it | `ERROR! the drone is in obstacle. This should not happen.` within a second of the first goal, and every waypoint times out with the quadrotor about 0.2 m from its start | 1 of 4 runs on 2026-12-07 (not a measured rate); the forest is new on every run, and `rostest star_nav_bringup sim_smoke.test map_seed:=1328909892` repeats it | Open; [QUADROTOR.md](QUADROTOR.md#planner-faults) |
| `legged` | `t1` | The T1 falls going down the house's 7 cm steps | `t1 fell at t=...`, then every later waypoint times out | 17 of 120 runs of the simulator alone; 3 of 20 runs of `t1` (2 of 10, then 1 of 10; all about 75 s into the mission) | Open; [HUMANOID.md](HUMANOID.md#limitations) |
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
| `legged` | The Lite3 touches the wall's end in `lite3`, turning round next to it | 1 of 21 | 65 (2026-11-30) | [QUADRUPED.md](QUADRUPED.md#a-turn-next-to-an-obstacle) |
| `legged` | The Lite3 touches the cabinet in `frontier`, turning round next to it | 1 of 76 | 230 (2026-11-30) | [QUADRUPED.md](QUADRUPED.md#a-turn-next-to-an-obstacle) |
| `legged` | A frontier is given up in `frontier` | 1 of 56 | 250 (20, then 230 on 2026-11-30); the cause of the one run is not known | [QUADRUPED.md](QUADRUPED.md#limitations) |

To measure such a fault in the runs that pass, instead of counting the
ones that fail, see [skills/planner-lab](../skills/planner-lab/SKILL.md).
