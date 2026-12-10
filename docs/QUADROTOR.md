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
| ROS 2 | The same missions pass under ROS 2 Humble, in a container, from the same sources, launch files and tests: the lightweight simulator, MuJoCo with either sensor, frontier exploration; three runs each ([below](#measured), [ROS2.md](ROS2.md)). The console too, in the lightweight simulator. Not RViz |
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
  should have found a way round is not known.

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
- **Under ROS 2**: in a container only, a few runs of each mission; RViz
  is ROS 1 only ([ROS2.md](ROS2.md#not-done)).
