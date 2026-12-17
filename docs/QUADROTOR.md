# Quadrotor: Development Status

The quadrotor is Star Nav's aerial robot (`robot_type` `aerial`): it flies
the exploration mission with EGO-Planner, in the lightweight simulator and in
MuJoCo. This page records what works, the planner's faults that were found
and what is missing. How to run it: [SIMULATION.md](SIMULATION.md). The
walking robots have their own pages, [QUADRUPED.md](QUADRUPED.md) and
[HUMANOID.md](HUMANOID.md); nothing on this page applies to them: they do
not run EGO.

## Summary

| Area | Status |
|---|---|
| Lightweight simulator (`exploration_sim.launch`) | Working: the quadrotor follows the planner's command exactly; it senses the forest's points within 5 m ahead, cut from the map (a point cloud, no camera image); collisions are not detected. `utils/uav_simulator/` |
| MuJoCo (`exploration_mujoco.launch`) | Working: rigid-body dynamics, motor lag, SE(3) flight controller; contacts are counted |
| Planner | EGO-Planner (`planner/ego/`, GPLv3): position setpoints |
| Obstacle sensor | Forward depth camera, or 360° lidar (`sensor:=lidar`); see [SENSORS.md](SENSORS.md) |
| Mission in the pillar forest | 12/12 waypoints, no contacts, with either sensor |
| Frontier exploration (`explore:=frontier`) | Working in MuJoCo, in the pillar forest, with the lidar: the quadrotor maps the area round its start without waypoints ([below](#frontier-exploration-explorefrontier)) |
| Localisation | The simulator's pose |
| Hardware | `hardware/vk180` branch ([HARDWARE.md](HARDWARE.md)) |
| ROS 2 | The same missions pass under ROS 2 Humble, in a container, from the same sources, launch files and tests: the lightweight simulator, MuJoCo with either sensor, frontier exploration; three runs each ([below](#measured), [ROS2.md](ROS2.md)). The console too, in the lightweight simulator. RViz as rviz2 (`use_rviz:=true`), without the panel that starts the mission: one run next to the mission in the lightweight simulator, on a display without a screen (2026-12-12) |
| Operator's console | Working in the lightweight simulator: mission, route, manual flight, Stop ([CONSOLE.md](CONSOLE.md)). In MuJoCo the camera's image (`camera_rate:=10`) was checked by hand; the rest not tested there |
| Tests | `scripts/run_local_tests.sh aerial` ([TESTING.md](TESTING.md)) |

## Architecture

The quadrotor is an aerial robot, so it flies with EGO-Planner
([PLANNER_INTERFACE.md](PLANNER_INTERFACE.md)):

```
mission waypoints (exploration_manager)
  -> ego_planner_node: a B-spline trajectory through its voxel map
  -> traj_server: position setpoints (position, velocity, acceleration, yaw)
  lightweight simulator: the quadrotor takes the setpoint as its pose
  MuJoCo, over the ZeroMQ bridge:
  -> SE(3) flight controller: setpoint -> 4 rotor thrusts

depth image and camera pose, or lidar cloud (world frame) -> EGO's voxel map
```

| Parameter | Value |
|---|---|
| `max_vel`, `max_acc` | 1.5 m/s, 3.0 m/s² |
| Flight height (`altitude`) | 1.0 m |
| `obstacles_inflation` | 0.2 m in MuJoCo |
| Waypoint tolerance | 0.5 m |
| Waypoint timeout | 30 s |

The map (ray casting, hits per update, sliding window) is described in
[SENSORS.md](SENSORS.md); the simulator in
[SIM_ARCHITECTURE.md](SIM_ARCHITECTURE.md).

### Frontier exploration (`explore:=frontier`)

Without preset waypoints, in MuJoCo (`exploration_mujoco.launch`):
`star_nav_bringup/scripts/frontier_explorer.py` takes the place of
`exploration_manager`. From the lidar scans it keeps a 2D map of what stands
in the way at flight height, sends EGO the nearest border between seen free
space and unseen space as its next goal (`/move_base_simple/goal`, at the
flight height), and the start as the last goal when no border is left. The
node, its map and its rules are those of the walking robots
([QUADRUPED.md](QUADRUPED.md#frontier-exploration-explorefrontier)); the
quadrotor gives it other numbers:

| Parameter | Value |
|---|---|
| Sensor | The lidar, whatever `sensor` says: the map is made from lidar scans |
| Goal height (`altitude`) | 1.0 m |
| Obstacle (`robot_height`) | What rises from the ground into the 0.5 m above the flight height (1.5 m) |
| Goals' distance from obstacles (`clearance`) | `obstacles_inflation` + 0.3 m: 0.5 m |
| Area | The exploration area plus `frontier_margin` (1.5 m) on every side: 12 m x 12 m by default |

The map is on `/frontier_explorer/map` (`nav_msgs/OccupancyGrid`), separate
from EGO's voxel map. EGO flies straight to each goal through its own map;
nothing plans a route (see [Limitations](#limitations)).

A cell of which a scan saw only something overhead, and a later scan the
ground under it, starts again from the ground; before 2026-12-16 it stayed
an obstacle for the rest of the run. A review of the ROS 2 port found that
by reading the code, in the map both types use
([QUADRUPED.md](QUADRUPED.md#the-lite-planner)); no flight had shown it.
`mujoco-frontier` and `mujoco-frontier-ros2` pass with the change (two runs
of each, in the whole test script).

## Measured

Frontier exploration in MuJoCo, seed 1 (2026-11-27; times are simulated,
from the trigger to `FINISH`):

| Check | Result |
|---|---|
| `mujoco_frontier_smoke.test` (12 m x 12 m), 10 runs (`run_local_tests.sh --repeat 10 mujoco-frontier`) | 10 passed: 4 to 8 frontiers, 99.6 to 99.7 % of the area known, 22 to 27 s, 26 to 30 m flown, home within 0.06 to 0.30 m, 0 contacts |
| The same, 5 more runs, after the explorer stopped taking a turn on the spot for standing still | 5 passed |
| 24 m x 24 m (`exploration_width:=21 exploration_height:=21`), one run | 43 frontiers, 99.7 % of the area known, 64 s, 82 m flown, home within 0.18 m, 0 contacts |

Under ROS 2 Humble (2026-12-09; in a container, the MuJoCo simulator on
the computer itself; the first run of each by hand, the others by
`run_local_tests.sh`; the limits are those of ROS 1):

| Check | Result |
|---|---|
| `sim_smoke.test` (lightweight simulator), 3 runs in new forests | 3 passed: 12/12 waypoints |
| `mujoco_smoke.test` (depth camera), 3 runs | 3 passed: 12/12 waypoints, 0 contacts; 46 850 to 49 136 occupied voxels, none away from an obstacle; 7 of 10, 8 of 11 and 9 of 11 pillars near the quadrotor in the map (no limit with the camera, which looks ahead only) |
| `mujoco_smoke.test sensor:=lidar`, 3 runs | 3 passed: 12/12 waypoints, 0 contacts; of 200 000 to 208 000 lidar points none farther than 2 cm from a surface; 159 942 to 162 663 occupied voxels, none away from an obstacle; 11 of 11 pillars |
| `mujoco_frontier_smoke.test`, 3 runs | 3 passed: 6 to 7 frontiers, 99.6 to 99.7 % of the area known, 25 to 26 s, 28 to 31 m flown, home within 0.05 to 0.09 m, 0 contacts |
| The steps under ROS 1 with the same sources (`unit`, `sim`, `mujoco-depth`, `mujoco-lidar`, `mujoco-frontier`), 1 run | passed |
| `console_sim_smoke.test` (the console, lightweight simulator), 4 runs | 4 passed: flown by hand 4.2 m in 3 s (the limit: more than 1.5 m), the route's two waypoints, the mission started and stopped |
| The whole `aerial` group once more, under ROS 1 and ROS 2, with the console ported (2026-12-10) | 11 of 11 steps passed |
| Every `aerial` step under ROS 1 next to its step under ROS 2, in three runs of the whole test script (2026-12-10) | In the third all 12 passed; [ROS2.md](ROS2.md#the-whole-script-ros-1-next-to-ros-2) has the numbers, step by step. In the first `sim` (ROS 1) failed at waypoint 2, the fault [a speed left over when a trajectory ends](#planner-faults), fixed before the second; the other 11 passed. In the second all 12 passed |
| `mujoco-lidar` (ROS 1) in the second of those runs | Passed (12/12 waypoints, 0 contacts), with a peak height of 3.42 m; the flight height is 1.0 m, and the peak was 1.03 to 1.17 m in the 11 other runs of `mujoco_smoke.test` in the three whole runs. EGO printed `Solver error. Return = -1008` once, 10.1 s into the simulation, on getting waypoint 1; the waypoints' times were as in the other runs. No check limits the height, and where the quadrotor rose and why was not looked for |

Three runs each show that the missions run under ROS 2, not how often
they fail there.

## Tests

The `aerial` group of `scripts/run_local_tests.sh`: EGO's map unit tests,
the mission in the lightweight simulator, the mission in MuJoCo with the
depth camera and with the lidar, and frontier exploration in MuJoCo
(`mujoco_frontier_smoke.test`), and the operator's console in the lightweight
simulator (`console_sim_smoke.test`); then the missions again under ROS 2
(`sim-ros2`, `mujoco-ros2`, `mujoco-frontier-ros2`, `console-sim-ros2`). What each must show, and how a failure that
does not happen every time is judged: [TESTING.md](TESTING.md).

## Planner faults

Faults of EGO-Planner found while testing. They concern the quadrotor only.

**Fixed**

- **Waypoint callback** (`ego_replan_fsm.cpp`): it busy-waited for
  `EXEC_TRAJ`. If the trajectory ended during that wait, the planner hung and
  ignored all further waypoints. This was behind lidar missions that failed
  now and then (2 of 4 runs). It now triggers from `WAIT_TARGET` or replans
  from `EXEC_TRAJ` directly; 4/4 runs pass.

- **Replanning from a trajectory that is ending** (`planner_manager.cpp`,
  `reboundReplan`): the planner samples the rest of its previous trajectory
  as the start of the new one, and loops until it has 7 points. With less
  than one sampling step (0.4 s) of the trajectory left and the target
  within 0.3 m of its end, there is one sample and no length: the loop never
  ended, and read past its arrays. The node has one thread, so commands
  stopped and every later waypoint timed out; `ego_planner_node` used a whole
  processor core and printed nothing. It happened at the mission's first
  corner, where three waypoints 0.5 to 1 m apart are reached within about a
  second: 4 of 108 runs of the lidar mission up to that corner, and 3 of 39
  when measured again (2026-11-26). The planner now starts from a polynomial
  in that case (and when the previous trajectory has already ended). With
  the fix, 80 of 80 runs passed the corner; in 79 earlier runs under a
  debugger the case came up twice and the mission went on.

- **A goal that was not taken** (`ego_replan_fsm.cpp`, `getLocalTarget`):
  the local target is found by walking along the global trajectory in steps
  of `planning_horizon / 20 / max_vel` (0.25 s); its end counted only when
  the walk passed it (`t > global_duration_`). A two-point trajectory lasts
  `4 × distance / max_vel`, so for a goal at a round distance from a
  hovering quadrotor (0.75, 1.125, 1.5, 2.25, 3.0 m ...) the walk ended
  exactly on the end and the local target was not set. After an earlier
  goal it kept that goal's value: `[EGO] Close to goal` again and again, and
  no flight. As the first goal it was never set at all (`local_target_pt_`
  had no initial value): depending on what was in memory, the first
  planning (`reboundReplan`) halved its sampling step without end, one core
  busy and gigabytes of memory taken, every later goal ignored. The mission
  tests did not show it; the operator's console did, its manual goals from
  the start being such distances (2.25 m at full speed): 2 of 6 runs of
  `console_sim_smoke.test`, always in the same two forests (2026-12-02). The
  end now counts when the walk reaches it (`>=`), and the local target
  starts at zero. Goals of exactly 0.75, 1.125, 2.25 and 3.0 m from the
  start, each 0.00 m flown before, were flown; the two forests passed twice
  each and 10 of 10 runs passed in new ones.

- **A speed left over when a trajectory ends** (`traj_server.cpp`). The
  trajectory server sent nothing once a trajectory's time was over, so its
  last command was the trajectory's last sample, speed included. EGO's
  trajectories need not end at rest, nor at the goal (the optimiser weighs
  the end, it does not fix it). At the mission's first corner the quadrotor
  gets waypoint 2 while flying at 1.75 m/s, 0.8 m from it: EGO's trajectory
  was 0.47 s long and ended 0.57 m from the waypoint at 0.86 m/s. Its time
  over, EGO took the goal as done and waited for the next. The lightweight
  simulator's odometry is the last command: the position stood, the speed
  stayed 0.86 m/s for 30 s, the mission's rule for a robot that has stopped
  short (slower than 0.1 m/s for 3 s within 1.5 m) never applied, and
  waypoint 2 timed out, EGO printing nothing meanwhile. In most forests the
  quadrotor passes just inside waypoint 2's 0.5 m (0.46 to 0.50 m in every
  run looked at); in the forest of seed 1810335892 it mostly does not:
  `sim` failed in the whole script (2026-12-10), then
  `sim_smoke.test map_seed:=1810335892` failed in 4 of 7 more runs under
  ROS 1, in 3 of 4 with the build before the ROS 2 port and in 5 of 7
  under ROS 2. It is not of the port: the line is from 2025-10-15. The
  server now sends one command at rest at the trajectory's end, then
  nothing, as before (a flight controller takes the end of the commands as
  the end of the planner's control). With it, 16 of 16 runs in that forest
  passed (8 under ROS 1, 8 under ROS 2); in 13 of them the case came up,
  and waypoint 2 counted as reached 0.55 to 0.59 m short, 3 s later. EGO
  still stops short of a goal it gets that way; the mission accepts it.

**Open**

- **A ring at the start** (`utils/uav_simulator/map_generator`, the
  lightweight simulator only; not a fault of EGO). The forest's pillars
  keep `start_clearance` (1.5 m) from the quadrotor's start; its 50 rings
  do not. In the forest of seed 1328909892 a ring stands 0.18 m from the
  start, between 0 and 1.9 m high: EGO reported `the drone is in obstacle`
  0.3 s after the first goal, the quadrotor stopped 0.2 m from its start
  and all 12 waypoints timed out (`sim`, 2026-12-07; the same again with
  `map_seed:=1328909892`, also with `main`'s launch files; 3 more runs in
  new forests passed). Not fixed: the rings need the same check as the
  pillars.

- **A forest EGO does not get through** (the lightweight simulator only).
  In the forest of seed 1061743488 the quadrotor reaches waypoints 0 and 1
  and stops: `First 3 control points in obstacles! return false` 25 000
  times, and the other ten waypoints time out (waypoint 2 with the
  quadrotor 0.77 m from it). One run each with the build before the ROS 2
  port, with the ported build under ROS 1 and under ROS 2 (2026-12-09,
  `sim_smoke.test map_seed:=1061743488`): the same in all three, so it is
  not of the port. In the forest of seed 1681358006 the mission failed in
  some runs and passed in others (before the port 1 of 4 passed, after it
  2 of 4): `Suddenly discovered obstacles. emergency stop!`, then waypoint
  2 timed out. The cause was not looked for in either: whether an obstacle
  stands too near the route (the forest's fault, as the ring above) or EGO
  should have found a way round is not known. In the forest of seed
  1810335892 waypoint 5 stands next to an obstacle: every run stops 0.52 to
  0.67 m short of it, which the mission accepts, and in 1 of 35 runs
  (under ROS 2, 2026-12-10) the quadrotor did not get on from there:
  waypoints 6 to 9 timed out, with 76 000 lines of the same message and
  77 000 of `the drone is in obstacle`.

## Limitations

- **Local planner only.** A goal behind a wall may leave the quadrotor
  stuck; there is no route planner as for the walking robots.
- **Frontier exploration without a route planner.** A frontier is given to
  EGO as it is. In the pillar forest that is enough; a frontier behind a
  wall is given up after 60 s (`goal_timeout`), or after 6 s of standing
  still (`stall_time`: neither flying nor turning), and the area behind it
  stays unmapped. It needs the lidar, and it
  runs in MuJoCo only.
- **The lightweight simulator detects no collisions.** Only the MuJoCo
  missions check contacts.
- **Tested in the pillar forest only**, not in the house.
- **Simulator pose.** No odometry or SLAM is in the loop on `main`.
- **Under ROS 2**: in a container only, a few runs of each mission; RViz's
  panel that starts the mission is ROS 1 only
  ([ROS2.md](ROS2.md#not-done)).
