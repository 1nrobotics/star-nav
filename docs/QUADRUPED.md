# Quadruped (Lite3): Development Status

Status of the walking-robot path on the `feature/quadruped` branch: what
works, how it fits together, what was measured, and what is missing. How to
run it: [SIMULATION.md](SIMULATION.md#mujoco-simulator) and
[mujoco_sim/README.md](../mujoco_sim/README.md#lite3-quadruped). The other
quadruped, the AS2 with an arm, has [its own section](#the-as2-with-an-arm);
the rest of the page is about the Lite3.

## Summary

| Area | Status |
|---|---|
| Lite3 in MuJoCo, upstream walking policy | Working |
| CMU local planner driving the robot | Working: terrain analysis, local planner, path follower; velocity commands |
| House with the lidar: furniture, 12° ramp, 0.21 m platform, 7 cm steps | 12/12 waypoints, no contacts (65 of 65 runs, 2026-11-30) |
| A turn on the spot next to an obstacle | A turn guard steps away first; no contact with an obstacle in 335 runs ([below](#a-turn-next-to-an-obstacle)) |
| Frontier exploration (`explore:=frontier`) | Working in the house |
| The lite planner (`planner:=lite`) | A second planner, by name: one Python package that runs under ROS 1 and ROS 2. House: 12/12 waypoints, no contacts in 10 of 10 runs under ROS 1 and 19 of 19 under ROS 2 (Humble; two of them under Jazzy; 2026-12-08; [below](#the-lite-planner)). The same walk under both, for about twice the CPU under ROS 2 ([compared](#ros-1-and-ros-2-compared)). The default stays the CMU planner |
| ROS 2 | The same missions pass under ROS 2 Humble, in a container, from the same sources, launch files and tests: the house with the CMU planner, frontier exploration, the console; two to five runs each ([below](#under-ros-2), [ROS2.md](ROS2.md)). RViz as rviz2 (`use_rviz:=true`): one run next to the Lite3's mission in the house, on a display without a screen (2026-12-12) |
| Depth camera | Not supported: the planner takes the lidar's scans |
| Localisation | Simulator ground truth |
| Steps above 8 cm | Not supported (blind policy) |
| Hardware | None |
| RViz (`use_rviz:=true`) | The robot and its track drawn from the odometry; no start panel (start the mission with the [console](CONSOLE.md) or `/exploration/trigger`). Nothing of the quadrotor's `utils/uav_simulator/` and `utils/rviz_gcs_plugin/` is used: the `launch` step checks it, and the legged missions passed with both hidden from ROS (2026-12-02) |
| Operator's console | Working in the house: mission, route, manual walking with the obstacle check, Stop, the front camera's image (`camera_rate:=10`) ([CONSOLE.md](CONSOLE.md)); `console_lite3_smoke.test`, under ROS 1 and ROS 2 |
| Tests | Local: `scripts/run_local_tests.sh legged` (needs the downloaded assets); what must hold: [TESTING.md](TESTING.md) |

## Architecture

The Lite3 is a legged robot, so it walks with the CMU local planner
([PLANNER_INTERFACE.md](PLANNER_INTERFACE.md)), on the lidar's scans:

```
mission waypoints (exploration_manager)
  -> cmu_waypoint_router.py: route around the walls (A* on the terrain map),
     a waypoint up to 3 m along it
  -> localPlanner: the pre-computed path group that is free and best aligned
  -> pathFollower: body-frame velocity (forward, turn), 50 Hz
  -> cmu_turn_guard.py: before a turn on the spot with less than 0.5 m of
     room, a step to where there is more (forward, sideways, turn)
  ==== ZeroMQ bridge ==== MuJoCo
  -> tracking.Holonomic.limit: speed and turn-rate limits
  -> walking policy (ONNX, 83 Hz): command -> 12 joint targets
  -> PD (500 Hz): joint targets -> torques

lidar (world frame) -> terrainAnalysis: height above the ground -> localPlanner,
                                                                  router, turn guard
```

Until November 2026 the quadrotor's EGO planner could move the robot too
(`planner:=ego`: position setpoints at a fixed height, on a terrain filter's
map). That path was removed; what it did and how it compared is in
[GROUND_PLANNING.md](GROUND_PLANNING.md).

### Control (`mujoco_sim/star_nav_mujoco/robots/lite3.py`)

- **Model and policy**: DeepRobotics' Lite3 MJCF
  ([deep_robotics_model](https://github.com/DeepRoboticsLab/deep_robotics_model))
  and the PPO velocity policy from
  [Lite3_rl_deploy](https://github.com/DeepRoboticsLab/Lite3_rl_deploy), both
  BSD-3-Clause. They are downloaded at pinned commits with a SHA-256 check
  (`star-nav-mujoco --fetch lite3`), not committed. We did not train anything.
- **Policy**: 45 observations (body angular velocity, projected gravity,
  command, joint positions and velocities, last action). The command is limited
  to ±0.8. The policy outputs joint offsets from the standing pose. It runs
  every 6 physics steps (2 ms each, about 83 Hz).
- **PD**: kp 30, kd 1, ±30 N·m, every physics step. These match the upstream
  deployment.
- **Command**: the planner's velocity (forward, turn rate) goes to the
  policy within 0.8 m/s and 0.8 rad/s (`tracking.Holonomic.limit`). The
  simulator can also steer the robot to position setpoints
  (`tracking.Holonomic.twist`, which the EGO path used); no planner sends
  them now.
- **Safety in the simulator**: a fall is logged when the torso drops below half
  the standing height. Contacts with the ground count as walking, not
  collisions; so do feet and lower legs on `walk/` geoms (ramp, platform,
  steps).

### Planning

- **Planner**: the CMU local planner; see
  [GROUND_PLANNING.md](GROUND_PLANNING.md#10-the-cmu-planner-in-star-nav)
  for how it is wired and its parameters. The robot's sizes are in
  `star_nav_bringup/launch/exploration_lite3.launch`, the rest in
  `exploration_ground.launch`:

  | Parameter | Value |
  |---|---|
  | `max_vel` | 0.6 m/s |
  | `robot_height` (higher returns are overhead) | 0.55 m |
  | Obstacle height (`cmu_obstacle_height`) | 0.15 m above the ground |
  | Room before a turn on the spot (`turn_room`) | 0.5 m from its centre |
  | Waypoint tolerance | 0.3 m |
  | Waypoint timeout | 60 s |

- **Mission**: the default 12-waypoint lawnmower from `exploration_manager`.
- **Lidar**: it looks −30° … 52° so that it sees the ground near the robot,
  roughly a forward-tilted Mid-360.

### Frontier exploration (`explore:=frontier`)

Without preset waypoints: `star_nav_bringup/scripts/frontier_explorer.py`
takes the place of `exploration_manager` and sends the planner its goals.

- **Map** (`frontier_map.py`, no ROS): a 2D grid of 0.1 m cells over the
  whole run, built from the lidar scans in the world frame. Nothing is
  forgotten. It is published on `/frontier_explorer/map`
  (`nav_msgs/OccupancyGrid`) and is separate from the planner's own map.

  | Per scan | What is kept |
  |---|---|
  | Every return | The cell's lowest return (the ground) and its highest within `robot_height` above that. A cell of which only something overhead was seen, and the floor under it later, starts again from the floor |
  | Rays that end no higher than the lidar, up to 8 m, at most 4,000 a scan | The cells under the ray are *seen* |
  | The robot | The cells within 0.5 m of it are seen (the lidar does not look under the robot) |

  | Cell | State |
  |---|---|
  | Highest return more than 9 cm (`max_step`) above the ground (wall, leg, box) | Obstacle |
  | Ground 9 cm to 0.55 m above a neighbour's (box top, platform edge) | Obstacle |
  | Seen, not an obstacle | Free |
  | Unknown, with three of its four neighbours known (a gap between two rays) | Free |
  | Anything else | Unknown |

- **Frontiers**: free cells the robot can reach (0.4 m clear of obstacles),
  next to an unknown cell, inside the exploration area plus `frontier_margin`.
  They are grouped into clusters of 5 cells or more.
- **Mission**: walk to the nearest cluster (by path length); when no frontier
  is left near the goal, take the next one. A frontier that takes more than
  60 s (`goal_timeout`), or on the way to which the robot stands still for
  6 s (`stall_time`), is given up; a robot that turns on the spot does not
  stand still. When none is left the robot walks home. The states are on `/exploration/state`
  (`PLAN_TO_FRONTIER`, `EXEC_FRONTIER`, `RETURN_HOME`, `FINISH`).
- **Goals**: the frontier itself; the CMU planner's waypoint router finds
  the way to it.
- **Done** means no reachable frontier is left. Coverage is not part of the
  rule; `frontier_smoke.test` measures it afterwards as the share of known
  cells (free or obstacle) of the floor inside the house's walls
  (10.8 m x 10.8 m), and expects 95 %.

## Measured

Flat ground, policy command → speed reached:

| Command | Reached |
|---|---|
| forward 0.5 m/s | 0.49 m/s |
| sideways 0.3 m/s | 0.24 m/s |
| turn 0.5 rad/s | 0.45 rad/s |

A command of 0.2 m/s or less does not start the walk (2026-12-08; from
standing, the velocity sent to the simulator for 3 to 4 s, no planner):

| Command | Went |
|---|---|
| forward 0.1 m/s; backward 0.1 and 0.2 m/s | 0.01 m in 3 to 4 s |
| sideways 0.1, 0.15 and 0.2 m/s (left and right) | 0.01 m in 4 s |
| 0.14 m/s back and 0.14 m/s sideways together (0.2 m/s) | 0.01 m in 3 s |
| forward 0.22, 0.25, 0.3 m/s | 0.17, 0.19, 0.25 m/s |
| sideways 0.25 m/s | 0.09 m/s to the left, 0.19 m/s to the right |
| sideways 0.3 m/s | 0.21 m/s |

Nothing in `mujoco_sim/` drops a small command: it is the walking policy
that stands. A planner that slows down to less than that before a goal
leaves the robot short of it; the lite planner has a setting for it
(`min_vel`, [below](#the-lite-planner)). The CMU planner's missions do not
show it (65 of 65 runs); what its slowest command is was not looked at.

Terrain (house corridor, both directions):

| Obstacle | Result |
|---|---|
| 12° ramp | Climbs |
| 7 cm steps | Reliable |
| 8 cm steps | Sometimes stalls |
| 10 cm steps | Falls |

Verification on 2026-11-26, with the CMU planner as the only one (one run
each; times are simulated):

| Check | Result |
|---|---|
| `lite3_smoke.test` (house; the default) | 12/12, 0 contacts, 0 timeouts, reached the platform (peak torso z 0.54 m), 143 s |
| `lite3_smoke.test world:=forest` | 12/12, 0 contacts, 0 timeouts, 136 s |
| `frontier_smoke.test` (house) | 18 frontiers, 98.6 % of the floor known, 80 s, 36.2 m walked, home within 0.25 m, 0 contacts (six earlier runs: 15 to 20 frontiers, 98.6 to 98.8 %, 72 to 86 s) |
| `frontier_smoke.test` (house), 56 runs on 2026-11-27 | 54 passed: 16 to 20 frontiers, 98.5 to 98.7 % of the floor known, 68 to 118 s, 33 to 45 m walked, home within 0.18 to 0.29 m. 1 run with a contact and 1 with a frontier given up ([Limitations](#limitations)) |
| The same, 20 more runs (`run_local_tests.sh --repeat 20 frontier`), after the explorer stopped taking a turn on the spot for standing still | 20 passed: 16 to 21 frontiers, 0 given up, 0 contacts |
| `pytest` in `mujoco_sim/` | 63 passed (with both robots downloaded) |

Generated houses (`world:=rooms seed:=N`, 2 to 4 rooms with doors,
furniture and a corridor with a ramp and steps;
[skills/room-worlds](../skills/room-worlds/SKILL.md)), 2026-11-30. One run
of `frontier_smoke.test` per house, by
`skills/room-worlds/scripts/explore.py`; the coverage is that of the floor
without the furniture's footprints. No test step runs these:

| Check | Result |
|---|---|
| Houses 1 to 10 (`--seeds 1-10`) | 9 passed: 8 to 16 frontiers, 96.6 to 100 % known, 48 to 99 s, 18 to 47 m walked, home within 0.23 to 0.29 m, 0 contacts. House 2: a thigh touched a door's jamb |
| House 8, 5 runs (`--seeds 8 --repeat 5`) | 4 passed; in 1 a lower leg touched a door's jamb |
| Houses 1 to 10 without the corridor (`--seeds 1-10 --no-terrain`) | 9 passed: 6 to 15 frontiers, 99.9 to 100 % known, 43 to 70 s, 16 to 30 m walked. House 2: a foot touched the corner of the bed |
| Houses 1 to 10, an earlier run that counted the furniture's floor too | 8 passed: 96.3 to 99.3 % known. House 8: fell in the corridor. House 10: 93.8 % known, nothing else wrong |
| House 10, 1 more run | Fell on the corridor's steps |

In all: 26 runs in houses with the corridor, 2 falls in it and 2 contacts
with a door's jamb; 10 runs without it, 1 contact
([Limitations](#limitations)). These are from before the turn guard; the
runs with it are in
[A turn next to an obstacle](#a-turn-next-to-an-obstacle).

The forest test no longer compares a map with the pillars: that check read
EGO's map.

### Under ROS 2

ROS 2 Humble (2026-12-09 and 2026-12-10; the nodes in a container, the
MuJoCo simulator on the computer itself; the limits are those of ROS 1;
[ROS2.md](ROS2.md)):

| Check | Result |
|---|---|
| `lite3_smoke.test` (house, CMU planner), 2 runs | 2 passed: 12/12 waypoints, 0 contacts, 144 s and 159 s |
| The same in three runs of the whole test script (`lite3-ros2`, 2026-12-10) | 2 passed: 12/12 waypoints, 0 contacts, peak torso z 0.54 m, the step took 145 s both times. In the second run the Lite3 fell at the corridor's steps on the mission's last leg, 148.8 s into the simulation, and waypoint 11 timed out ([Limitations](#limitations)) |
| The same, 10 runs with the poses, the goals, the router's waypoints and its routes recorded (`STAR_NAV_TRACE`), after that fall | 10 passed: 12/12 waypoints, 0 contacts, peak torso z 0.54 m. On the last leg the router's waypoint lay east of the corridor's west wall in 5 of them, for 0.7 to 2.0 s ([Limitations](#limitations)) |
| `lite3-ros2` on 2026-12-16, with the changes a review of the port led to ([The lite planner](#the-lite-planner)) and without the repair of the router and the terrain map: the whole test script, 12 runs of the mission with the trace, and the whole script again | 13 of 14 passed. In the whole script's first run waypoint 11 timed out with the Lite3 2.39 m from home, no contact and no fall; the turn guard's only line on that leg came 57.6 s into it. The 12 traced runs passed: 12/12 waypoints, 0 contacts, peak torso z 0.54 m. In 11 of them the guard changed its first command 13.8 to 15.6 s into the last leg and the leg took 25.5 to 31.4 s; in one it changed none, and the leg took 49.7 s ([The router's memory of walls](#the-routers-memory-of-walls)). The whole script's second run passed, every step of it (39 of 39) |
| The same 10 traced runs under ROS 1 | 10 passed: 12/12 waypoints, 0 contacts, peak torso z 0.54 m. The waypoint lay there in 2 of them, one waypoint each |
| The same 48 times with the terrain map subscribed reliably and the router counting maps (2026-12-11; 12 one at a time, 36 four at a time, each with the poses and the routes recorded) | 48 passed: 12/12 waypoints, 0 contacts, no fall; no route of the last leg through the corridor ([The router's memory of walls](#the-routers-memory-of-walls)) |
| Every `legged` step under ROS 1 next to its step under ROS 2, in the whole test script (2026-12-10) | [ROS2.md](ROS2.md#the-whole-script-ros-1-next-to-ros-2) has the numbers, step by step |
| `frontier_smoke.test` (house, no waypoints), 2 runs | 2 passed: 18 frontiers both times, 98.6 % of the house seen, home within 0.23 m and 0.24 m, 0 contacts |
| `console_lite3_smoke.test` (the console, with the camera), 5 runs | 5 passed: turned and walked by hand, the route along the corridor, 10 camera images in 1.0 s, the mission started and stopped, 0 contacts |
| `lite3_smoke.test planner:=lite` (the lite planner from `exploration_lite3.launch`), 1 run | passed: 12/12 waypoints, 0 contacts, 156 s |
| The steps under ROS 1 with the same sources (`cmu-unit`, `lite-unit`, `lite3`, `lite3-lite`, `frontier`, `console-lite3`), 1 run (2026-12-10) | passed |

These runs show that the missions run under ROS 2. Without the repair of
2026-12-11 `lite3_smoke.test` failed once in 15 runs there, with a fall,
and once in 14 on 2026-12-16, with the last leg's timeout, and in no run
under ROS 1: under ROS 2 the waypoint router and the turn guard got one
terrain map in 16
([The router's memory of walls](#the-routers-memory-of-walls)). With that
repaired the mission's numbers are those of ROS 1. The turn guard's 335
runs and the house's 65 are under ROS 1.

## A turn next to an obstacle

The path follower turns the Lite3 round on the spot when its next point
lies at its side or behind it, wherever the robot stands. A turn on the
spot reaches 0.40 m from the robot's centre (a lower leg; the body's box
alone 0.36 m), and the local planner walks past an obstacle as near as
0.3 m from the centre. Until 2026-11-30 such a turn could touch the
obstacle: 1 contact in 21 runs of `lite3_smoke.test` (a front foot on the
north end of the corridor's west wall, at (0.65, 1.8)), 1 in 76 runs of
`frontier_smoke.test` (a lower leg on the cabinet's corner at (3.7, -2.5),
when the next frontier lay behind the robot), and in generated houses 3 in
36 runs, then 4 in 40 (a door's jamb, a wall's end, a bed's corner).

**How it was measured.** A contact in one run of twenty cannot be worked on
by counting contacts. The simulator's `--near 0.3` logs every pass of the
robot within 0.3 m of an obstacle, with the smallest distance, and a
recorder writes the pose and the velocity command (`STAR_NAV_TRACE`), so
every run has a number: how near a turn came.
[skills/planner-lab](../skills/planner-lab/SKILL.md) has the procedure, and
its [journal](../skills/planner-lab/JOURNAL.md) every run below with its
command. What the turns of the code before the change showed (frontier
exploration, generated houses without the corridor, 110 runs):

| The turn began with, between the robot's centre and the nearest obstacle | Turns | Came within 0.10 m of an obstacle |
|---|---|---|
| 0.50 m or more | 365 | 0 |
| less than 0.50 m | 187 | 62 |

Where a turn began with less, a place with 0.50 m was 0.18 m away at most.

**The turn guard** (`cmu_turn_guard.py`, `turn_room` 0.5 m for the Lite3)
stands between the path follower and the robot. While the planner asks for
a turn on the spot and an obstacle of the terrain map is nearer than 0.5 m
to the robot's centre, the command it sends has a velocity towards where
the room is larger (0.1 to 0.3 m/s, sideways too), and the turn waits: no
turn rate at 0.4 m of room or less, all of it at 0.5 m. Every other command
passes unchanged. So does the turn when no step of 5 cm gives more room, or
after 3 s.

Lite3, 2026-11-30, with the guard and without it (`turn_room` 0):

| Runs | Without the guard | With the guard |
|---|---|---|
| Frontier exploration, 14 generated houses without the corridor, 30 runs each | 0 contacts; 19 turns within 0.10 m of an obstacle | 0 contacts; 0 turns within 0.10 m; mission time the same (52.8 and 52.6 s in the six houses with close turns) |
| Frontier exploration, generated houses 1 to 10 with the corridor, 40 runs each | 36 passed; 4 contacts (houses 2 and 8, a front thigh on a wall); 32 turns within 0.10 m | 40 passed; 0 contacts; 6 turns within 0.10 m; time 71.0 and 69.2 s, 99.7 and 99.6 % known |
| `lite3_smoke.test`, 65 runs | | 65 passed, 0 contacts, 140 to 173 s. At the wall's end the Lite3 began a turn with 0.35 to 0.48 m of room in every run; the guard took it to 0.52 to 0.56 m |
| `frontier_smoke.test`, 230 runs | | 229 passed, 0 contacts with an obstacle, no frontier given up; 68 to 101 s. Next to the cabinet it turned with 0.36 to 0.49 m of room in 171 runs, and came no nearer to it than 0.109 m. 1 run ended on the corridor's platform ([Limitations](#limitations)) |

By the rule of [TESTING.md](TESTING.md#failures-that-do-not-happen-every-time)
(a fault seen in `k` of `n` runs needs `3 n / k` runs without it) the wall's
end needed 63 runs and the cabinet 228. Both rows have left that table.

**What is left.** The guard acts when the turn begins. In 6 of the 40 runs
with the corridor, and in 1 of the 65 missions, the Lite3 walked to within
0.10 m of a wall's end before it was told to turn (its centre 0.25 to
0.36 m away, the nearest pass 0.052 m); the guard then took it to 0.5 m.
How near the walk into a turn comes is the local planner's, and is not
changed.

**Tried, and not taken:**

| Change | Runs | Result |
|---|---|---|
| The waypoint router keeps 0.40 m from obstacles instead of 0.25 m (`robot_radius`) | 20 houses, once each | Close turns 0.25 a run against 0.30. The router moves the waypoint; the way to it is the local planner's, and the robot's centre was as near in the close turns (median 0.44 m against 0.43 m) |
| The local planner's smallest path scale 0.75 instead of 0.5 (`cmu_min_path_scale`) | the same | No measure moved |
| Both | the same | 1 contact in 20 runs |
| The local planner's own check of a turn (`checkRotObstacle`), with the body's box | 14 houses, 30 runs | 4 contacts, 26 passed. The check forbids the turn and leaves the robot beside the obstacle with no path it allows; on 2026-11-28, in 6 scripted runs at the cabinet, it stopped 4 cm from it once |
| The same with a box for the reach of 0.5 m | the same | 6 contacts, 16 passed |
| A rule in the waypoint router: a new goal behind the robot waits until the robot has 0.7 m to turn in (2026-11-28; the code is not in the repository) | 228 runs of `frontier_smoke.test` | No contact at the cabinet, but 3 at the wall's end, where no goal changes, and 1 run that ended on the corridor's platform. Dropped |

## The router's memory of walls

The waypoint router (`cmu_waypoint_router.py`; the Lite3 and the T1 with
the CMU planner) keeps the terrain map's obstacles in a grid and plans the
route in it. Until 2026-12-11 it cleared, with every terrain map, each
cell within 3.5 m of the robot that had no obstacle point in that map,
also the cells the lidar could not see from where the robot stood. It
forgot walls that way, and a route could lead through one.

**The fault.** By the time the Lite3 is at waypoint 10 of the house's
mission, in the north-west room, the corridor's west wall (x = 0.6 m) was
cleared south of y = 1.0 m: 7 to 18 of its 50 cells were left. The strip
that leads home, between that wall and the wall at x = -0.6 m, is 1.0 m
wide in the grid, less than twice the router's `clearance`, so every cell
of it costs; through the cleared wall, a route by the corridor's north
end and up its steps was cheaper. The last leg's first route went that
way for 7 to 13 s in every run, under ROS 1 and ROS 2, until the lidar saw
the wall again. In one run of `lite3-ros2` (the whole test script,
2026-12-10; 1 of 15 runs of the mission under ROS 2, none under ROS 1) the
Lite3 followed it: it walked into the corridor and up the steps, its
thighs touched both steps, and it fell at the foot of them 148.8 s into
the simulation.

**The rule now.** Each terrain map counts for or against the cells it has
points in, at any distance: one up for a cell with an obstacle point, one
down for a cell with floor points only, between -40 and 40 (`floor_maps`,
`obstacle_maps`; 4 s of maps). A cell is an obstacle while its count is
above zero. A cell the map does not cover keeps its count. The rule and
its numbers are the same for both robots and under both ROS;
`keep_unseen: false` on the router is the rule before.

**Measured** (2026-12-10 and 2026-12-11, simulation; `rule before` and
`count` side by side in each bench, and 24 more missions of the Lite3
with the count under ROS 2; with
[skills/planner-lab](../skills/planner-lab/SKILL.md); its
[journal](../skills/planner-lab/JOURNAL.md), round 5, has every run).
"Through the corridor" is the time the last leg's route passed between
the corridor's walls (`legs.py --box 0.6,-3.2,2.4,1.8 --goal -1`):

| | ROS 1: rule before | ROS 1: count | ROS 2: rule before | ROS 2: count |
|---|---|---|---|---|
| Lite3, the house's mission: passed | 20 of 20 | 20 of 20 | 24 of 24 | 48 of 48 |
| Last leg's route through the corridor | 8.3 s, in 20 of 20 | 0 of 20 | 7.9 s, in 24 of 24 | **0 of 48** |
| Contacts; falls | 0; 0 | 0; 0 | 0; 0 | 0; 0 |
| Mission time; distance walked | 145.1 s; 62.1 m | 144.7 s; 62.0 m | 146.4 s; 62.4 m | 148.8 s; 62.9 m |
| Leg 7, through the corridor (up the ramp, down the steps) | 20 of 20 | 20 of 20 | 24 of 24 | 48 of 48 |
| T1, the house's mission, 10 each: passed | 10 | 9; a fall going down the steps | 9; a fall going down the steps | 9; a fall going down the steps |
| T1, last leg's route through the corridor | 8.9 s, in 10 of 10 | 0 of 10 | 7.8 s, in 9 of 9 that got there | 0 of 10 |
| T1, leg 7 through the corridor | 10 of 10 | 10 of 10 | 10 of 10 | 10 of 10 |
| Lite3, frontier exploration in the house, 10 each: passed; seen; time | 10; 98.6 %; 80.8 s | 10; 98.6 %; 81.0 s | 10; 98.6 %; 82.9 s | 10; 98.6 %; 82.1 s |
| Lite3, frontier exploration in generated houses 1 to 10, twice each: passed | 19; down in house 5 | 19; down in house 5 | 19; down in house 5 | 20 |

The fall showed in 1 of 15 runs under ROS 2; by the rule of
[TESTING.md](TESTING.md#failures-that-do-not-happen-every-time) 45 runs
without it are needed there, and 48 were made. The runs under ROS 2 in
the table are those with the terrain map arriving (below). The mission's
time under ROS 2 with the count is no different from the rule before:
legs 4 and 5 take 12 to 15 s more in some runs with either rule (18 of 68
with the count and 9 of 44 with the rule before, over both ROS), and the
other ten legs take 121.6 s next to 121.2 s.

**The terrain map under ROS 2.** The fall needed a second thing. Under
both ROS the Lite3, walking east at 0.6 m/s, comes past the strip to the
corridor's mouth, and the turn guard
([above](#a-turn-next-to-an-obstacle)) steps it away from the wall's end
and lets it turn back. Under ROS 2 the router and the guard subscribed to
the terrain map (1.3 to 3.7 MB, ten times a second) as to a sensor, best
effort: about one map in 16 reached them in a mission run alone, with up
to 9 s between two. The guard decided from a map seconds old and was late
or silent at the mouth in 7 of 24 such missions; in 2 the Lite3 walked
into the corridor and fell on the steps (the rule before), in 1 it
touched the wall's end (the count). The router counted the same few maps.
Both nodes now subscribe reliably with a depth of one (`newest=True` on
the bus, [ROS2.md](ROS2.md#how-it-is-done)); every map arrives,
and the guard's first changed command came within 0.25 s in each of the
53 turns at the mouth in the 48 missions. Under ROS 1 nothing changed:
its subscriber is TCP with a queue of one. With the terrain map arriving,
the rule before did not show the fall either (24 of 24 missions): either
repair removes it in these runs, and the route through a wall is wrong
under both.

The fault showed once more in code with neither repair, the port as it
was merged: `lite3-ros2` in the whole test script on 2026-12-16, this
time without a fall. No contact; the turn guard, which speaks 14 to 16 s
into the last leg in a run that passes, spoke once, 57.6 s into it, at
(0.91, 2.04); waypoint 11 timed out with the Lite3 2.39 m from home. Of 12
traced runs after it, all passed, one shows that end: the guard changed no
command, the Lite3 walked on from the mouth to the foot of the steps
(x 1.3 to 1.6 m, y 1.2 to 1.3 m), where the path follower turned it on the
spot; it turned 0.8 rad in 24 s there, walked out and was home 49.7 s into
the leg, of the 60 s a waypoint may take. With the whole script's second
run that day, which passed, that is 1 of 14 runs failed and 2 of 14 with
the guard silent at the mouth. With both failures the fault showed in 2 of
29 runs under ROS 2; the rule asks for 44 without it, and the 48 above
stand. The whole test script with both repairs, 2026-12-18: 39 of 39 passed.

The guard's delays in this section were read from traces recorded before
a stamp's repair ([The lite planner](#the-lite-planner)): such a trace
marks about half of the commands the guard changed, so a delay read from
it is the true one or longer by a few commands. "Within 0.25 s" holds; the
one delay of 0.3 s may have been in time.

**Tried, and not taken**

- *The last map with a point in a cell decides* (no cell cleared unseen,
  no count). The Lite3's route on leg 7 went round the corridor in 20 of
  20 missions and the test failed (`never got high enough`). Seen from
  3.5 to 4.5 m, the terrain map has points on the corridor's platform as
  obstacles, in cells that are floor in most other maps; the rule before
  cleared them by accident when a wall hid them, and this one kept them.
- *The count with floor maps counted within 3.5 m only*, 5 and 10 maps:
  right for the Lite3, but the T1, whose lidar looks down onto the
  platform from 1.25 m, went round the corridor in 3 of 10 missions. The
  wrong points are set from farther than 3.5 m.

**What is left**

- With the route down the strip from the leg's start, the Lite3 still
  walks to the corridor's mouth and turns there: the last leg takes 27 s
  with either rule, and with the count it turns with 1 to 2 cm less room
  (0.401 m next to 0.415 m to the wall's end, 44 runs each; none nearer
  than 0.10 m to it on the leg). The walk into a turn is the local
  planner's ([Limitations](#limitations)).
- The count is for a world that does not change: an obstacle that goes
  away while the lidar does not see its place stays in the grid.
- In the generated houses under ROS 2 the Lite3 turned on the spot 7.6
  times a run with the count and 6.7 with the rule before (more in 9 of
  10 houses), with no difference in time or in the nearest pass; under
  ROS 1 the same bench shows no difference. Not settled.
- The T1's falls going down the steps ([HUMANOID.md](HUMANOID.md#measured))
  and the step of generated house 5 are not the router's.

## The lite planner

`planner:=lite` walks the Lite3 with the lite planner in place of the CMU
planner's five nodes: one node, `lite_nav`, of the package `star_nav_lite`
([planner/lite/README.md](../planner/lite/README.md) says what it does and
how it is built). It takes the same odometry and scans and gives the same
`/cmd_vel`; the bridge, the walking policy, the mission and the console are
the same. It is written so that the same files run under ROS 1 and ROS 2:
the planning has no ROS in it, and the node talks to ROS through one small
layer with a version for each.

```bash
roslaunch star_nav_bringup exploration_lite3.launch planner:=lite
rostest star_nav_bringup lite3_smoke.test planner:=lite
```

It gets the robot's sizes from the same launch file: the box 0.61 m x
0.39 m, `robot_radius` 0.25 m, `turn_room` 0.5 m, `max_step` 0.09 m,
`max_vel` 0.6 m/s, `min_vel` 0.25 m/s (the slowest it is sent to walk: its
policy stands still on 0.2 m/s or less, [above](#measured)); its routes keep
0.55 m from obstacles where there is room (`robot_radius` + 0.3 m).

Under ROS 2 the same node runs with the simulator's bridge of the same
package (`lite_sim_bridge.py`: odometry, scans and `/clock` out, `/cmd_vel`
in) and every node on the simulator's clock. The test of it,
`planner/lite/test/ros2_mission.sh --mission` (the step `lite3-lite-ros2`),
runs the planner and the bridge in a ROS 2 container and the simulator on
the host; beside the mission it checks the topics' QoS, the parameters, a
person's command, goals as RViz sends them, a goal outside the house and
the watchdogs ([TESTING.md](TESTING.md#the-lite-planner-under-ros-2)).

Measured on 2026-12-07 and 2026-12-08, in simulation, the uniform lidar
unless the row says otherwise, ground-truth odometry (times are simulated):

| Check | ROS | Runs | Result |
|---|---|---|---|
| `lite3_smoke.test planner:=lite` (house) | 1 (Noetic) | 6 (1, then `--repeat 5 lite3-lite`) | 6 passed: 12/12 waypoints, 0 contacts, 0 timeouts, reached the platform, 157 to 160 s. The CMU planner on the same day: 141 s |
| `lite3_smoke.test planner:=lite world:=forest` | 1 | 1 | Passed: 12/12, 0 contacts, 158 s |
| `frontier_smoke.test planner:=lite` (house) | 1 | 1 | Passed: 19 frontiers, 98.5 % of the floor known, 90 s, 34.5 m walked, home within 0.22 m, 0 contacts. The CMU planner on the same day: 17 frontiers, 98.6 %, 78 s |
| `planner/lite/test/ros2_mission.sh --mission` (house; the planner and its simulator bridge in a `ros:humble-ros-base` container, the simulator on the host), 2026-12-07, on the computer's clock, the mission alone | 2 (Humble) | 3 | 3 passed: 12/12 waypoints, 0 contacts, about 150 to 160 s |
| The same on the simulator's clock with the checks before and after the mission, before the two fixes of 2026-12-08 below | 2 (Humble) | 6 (1, then `--repeat 5 lite3-lite-ros2`) | 5 passed. In all 6: 12/12 waypoints, 0 contacts. The one that failed: the checker's goal outside the house did not reach the planner (see below) |
| `lite3-lite-ros2` with the fixes (`--repeat 5`, and once in a run of the whole test script), 2026-12-08 | 2 (Humble) | 6 | 6 passed: 57 checks, 12/12 waypoints in 151.5 to 152 s, 0 contacts, the planner ended cleanly on Ctrl-C |
| The same in `ros:jazzy-ros-base` (`STAR_NAV_ROS2_IMAGE`) | 2 (Jazzy) | 1 | Passed: the same checks, 150.5 s |
| The same with the simulator's Mid-360 pattern (`--lidar-model mid360`, by hand) | 2 (Humble) | 1 | Passed: the same checks, 151.5 s, 0 contacts |
| `lite3_smoke.test planner:=lite` with the fixes (`--repeat 3 lite3-lite`, and once in a run of the whole test script), 2026-12-08 | 1 | 4 | 4 passed: 12/12, 0 contacts, 156 to 157 s |
| `lite-ros2` and `lite3-lite-ros2` once more, on the pushed branch, 2026-12-08 | 2 (Humble, Jazzy) | 2 (1 each) | 2 passed: 57 checks, 12/12 waypoints in 151.4 s and 151.0 s, 0 contacts |
| The bridge, the planner and `lite_goto.py` alone under each ROS ([compared below](#ros-1-and-ros-2-compared)), 2026-12-08 | 1, 2 (Humble), 2 (Jazzy) | 9 (3 each) | In all 9: 12/12 waypoints, 0 contacts |

Faults the ROS 2 checks found, and what was done (2026-12-07 and 2026-12-08):

| Fault | Where | Fix |
|---|---|---|
| The planner ended at its first warning: rclpy refuses a logging call that changes severity (`Logger severity cannot be changed between calls`). The mission alone had not shown it: a mission that goes well logs no warning | The ROS 2 layer (`rosio/ros2.py`) | A call of its own for each severity; `test_ros2_bus.py` |
| On Ctrl-C or SIGTERM the node ended with a Python error, and `ros2 launch` reported that it died | The ROS 2 layer | The layer takes the two signals itself, ends its loop and shuts ROS down; the node exits with 0. Checked alone and under `ros2 launch` |
| At a goal it could not reach the robot stopped (`unreachable`), then started again slowly and crept towards the wall, again and again | The planning (`navigator.py`), under ROS 1 too | It stays stopped until a route ends elsewhere; `test_node.py` |
| A goal 0.25 to 0.32 m ahead of the standing Lite3 was never reached (state `moving` for 30 s, 0.00 to 0.01 m walked): the speed towards a near goal was below what the policy walks at | The planning, under ROS 1 too | The setting `min_vel`, 0.25 m/s for the Lite3; `test_node.py`, and a check of `lite3-lite-ros2` |
| 1 run of 6: a goal sent once, as soon as the checker saw the planner's state, was lost; the planner had not yet found the checker's publisher | The checker (`ros2_live.py`), not the planner | It waits until the planner has subscribed. 0 of 8 runs since. RViz does not have this: it has been up for a while before a person sets a goal |

Faults a review of the ROS 2 port found by reading the code (2026-12-15),
and what was done (2026-12-16). No mission had shown either:

| Fault | Where | Fix |
|---|---|---|
| A cell of which one scan saw only something overhead (a door's lintel, the ceiling) and a later scan the floor stayed an obstacle for the rest of the run: it kept the top the first scan gave it | The lite planner's map (`terrain.py`), under ROS 1 too. The frontier map (`frontier_map.py`) had the same lines, with either planner and for the quadrotor | The cell starts again from the floor; `test_core.py`, `test_frontier_map.py`. A wall whose foot is seen later stays an obstacle |
| A time written into a message's stamp was cut off below the nanosecond, not rounded (12.34 s became 12.339999999 s). The turn guard sends a command on with the stamp it came with, and the trace recorder pairs the two by it: of the stamps on the simulator's 2 ms steps about half came out 1 ns early, and where the guard had changed such a command the trace gave the command sent as the planner's, without `sv`, `sy`, `sw` | The layer's messages (`rosio/convert.py`), under ROS 1 too, since the guard and the recorder are on the bus (the ROS 2 port; `main` does not have it) | Rounded; `test_convert.py` writes and reads every stamp of five minutes at 2 ms |

What these runs do not show:

- **Few runs.** The CMU planner's turn guard has 335 runs behind it, the
  lite planner's 40 missions (11 on 2026-12-07, 29 on 2026-12-08), none with
  a contact. The fault the guard was made for (a leg against an obstacle in
  a turn on the spot, [above](#a-turn-next-to-an-obstacle)) is rare; 40 runs
  do not show that the lite planner's own guard prevents it.
- **Generated houses** (`world:=rooms`): not run. The Mid-360 pattern: one
  run, under ROS 2; `lidar:=mid360` under ROS 1 not run.
- **Under ROS 2: the house and the Lite3 only.** With the lite planner,
  the forest, frontier exploration and the T1 were not run under ROS 2.
  `lite3-lite-ros2` runs the planner with its own bridge and
  `lite_goto.py`; the mission's other nodes (waypoints, console) run under
  ROS 2 too ([ROS2.md](ROS2.md)), and `lite3_smoke.test planner:=lite`
  passed there in its one run (2026-12-10: 12/12 waypoints, 0 contacts,
  156 s), which no test step repeats.
- **The comparison of ROS 1 and ROS 2**
  ([below](#ros-1-and-ros-2-compared)): three runs each, on one computer
  (i7-12700H under the `powersave` governor, which may raise every share),
  in containers, with ROS 2's default middleware (Fast DDS). Not on a
  robot's computer and not at a robot's message rates.
- **A real robot.** The lidar here sees all round and gives its scans in
  the world frame, the odometry is the simulator's, and the walking policy
  is the Lite3's. A robot with a Mid-360, a lidar SLAM and its vendor's
  gait is the next step, on a hardware branch ([HARDWARE.md](HARDWARE.md)).
- **ROS 2 Jazzy**: two runs of the test and three of the comparison. ROS 2
  on the host and other distributions: not run.
- **The T1's slowest walk** was not measured; it keeps `min_vel` 0.1 m/s.

It is slower than the CMU planner on the mission by about 17 s. Why was
not measured; it turns on the spot where its route leaves in another
direction, where the CMU planner walks a curve. Its own limits (a world that stands still, unknown space taken as free, a
map of fixed size) are in its README.

### ROS 1 and ROS 2 compared

The same three nodes under each ROS: `lite_sim_bridge.py`, the planner and
`lite_goto.py` with the 12 waypoints of `lite3_smoke.test`, in a container
of that ROS on four cores, the simulator on the host on four others. The
robot stands for 30 s, then walks the mission. Three runs each on
2026-12-08, with a script that is not in this repository: a stopwatch round
the planner's callbacks, and every process's CPU time and memory read from
`/proc`. Shares are of one core, means of the three runs, during the
mission unless the row says otherwise.

| | ROS 1 Noetic (Python 3.8) | ROS 2 Humble (Python 3.10) | ROS 2 Jazzy (Python 3.12) |
|---|---|---|---|
| Waypoints and contacts, 3 runs | 12/12, 0 | 12/12, 0 | 12/12, 0 |
| The 12 waypoints' times, summed | 153.5 to 154.0 s | 153.5 to 154.0 s | 153.0 to 154.2 s |
| Commands | 20.00 Hz | 20.00 Hz | 20.00 Hz |
| Time between two commands: 99 in 100 within, longest | 53 ms, 61 ms | 62 ms, 66 ms | 62 ms, 65 ms |
| Scans the planner took | all (10.00 Hz) | all | all |
| Planner, standing / mission | 12.3 % / 12.4 % | 33.2 % / 35.3 % | 29.7 % / 32.0 % |
| of it the planner's callbacks | 6.4 % | 6.7 % | 5.2 % |
| Bridge | 19.9 % | 13.7 % | 13.8 % |
| `lite_goto.py` | 4.9 % | 22.2 % | 21.1 % |
| The three together | 37.7 % (with `rosmaster` and `rosout`) | 71.2 % | 66.9 % |
| Memory: planner, bridge | 57 MB, 53 MB | 75 MB, 66 MB | 87 MB, 79 MB |

- **The robot does the same.** Each waypoint's time is within 1 s across
  the nine runs (`lite_goto.py` counts in steps of 0.5 s).
- **The planner's own code costs the same.** A scan takes 2.4 ms and a
  route 2.3 ms under Noetic and under Humble (1.5 ms and 1.7 ms under
  Jazzy, with its newer Python and numpy); the longest route took 22 ms.
- **What ROS 2 adds is the taking of a message in rclpy**: about 0.5 ms
  each on this computer. The simulator's odometry comes at about 245 Hz,
  and the bridge sends `/clock` as often. Under Humble with the robot
  standing (one run, 20 to 30 s each): a node that takes the odometry and
  does nothing with it, 13.9 % of a core, and 18.7 % on the simulator's
  clock; the planner 33.4 %, and 25.1 % off the simulator's clock.
  `lite_goto.py` takes the same two topics.
- **The bridge costs less under ROS 2.** It sends where the others take;
  why it is cheaper was not looked into.
- **On a robot** a lidar SLAM gives odometry at about 10 Hz and there is
  no `/clock`, so ROS 2 should cost much less there. That is not measured.
- Under ROS 1 the bridge needs `python3-zmq` as it does under ROS 2; this
  computer's ROS 1 has none, so ROS 1 ran in a container too
  (`ros:noetic-ros-core-focal`).

## The AS2 with an arm

Unitree's AS2 with AgileX's PiPER arm on its back is a second quadruped
(`exploration_as2.launch`), the first step towards a robot that fetches
things. It walks the same mission with the same planner. It only navigates so
far: the hand is carried closed, and nothing commands the arm.

**Control** (`mujoco_sim/star_nav_mujoco/robots/as2.py`). One policy, Light
Origins' whole-body controller
([lightmanip-deploy](https://github.com/lightorigins/lightmanip-deploy)),
moves the legs and the arm. It takes the path of the hand over the next
0.4 s, not a velocity, and walks as far as the hand needs it. `Carrot` makes
a base of it: a point on the floor moves at the planner's velocity, with
limited acceleration, and carries the hand ahead of the body. The body trails
the point; the hand is put farther ahead by that error, since otherwise the
arm alone follows it and the legs stand still in a turn.

Measured on flat ground (2026-12-29, one run of 8 s each; the mean from the
fourth second on):

| Command | Reached |
|---|---|
| forward 0.3, 0.5, 0.6 m/s | 0.30, 0.50, 0.60 m/s |
| turn 0.4, 0.8 rad/s | 0.41, 0.76 rad/s, and it slides 0.12 to 0.17 m/s |
| forward 0.4 m/s with turn 0.4 rad/s | 0.42 m/s, 0.40 rad/s |
| forward 0.5 m/s with turn 0.8 rad/s | 0.38 m/s, 0.79 rad/s |
| sideways 0.3 m/s | 0.16 m/s, and it turns 0.12 rad/s: it does not walk sideways well |

| What | Result |
|---|---|
| Full turns one way, then the other, with starts and stops | No fall in 30 runs of 9 reversals. Without the limited acceleration and with a longer leash it fell |
| 12° ramp | Up and down in every run that got to it |
| Steps of 2 cm | 10 of 10 down, 9 of 10 up (one was over them but not at the corridor's end after 40 s) |
| Steps of 3 cm | 10 of 10 down, 1 of 10 up |
| Steps of 5 cm and 7 cm | 0 of 40: it falls or stands in front of them |
| The house's mission, CMU planner, ROS 1 | 10 of 10: 12/12 waypoints, no contact, no fall, 0.11 m from an obstacle at the nearest, 182 to 193 s |
| The same under ROS 2 (`as2-ros2`) | 1 of 1 |
| The pillar forest | 1 of 1 |
| The lite planner | 0 of 2: a waypoint timed out in one, the hand touched a wall in the other |

**Settings.** With the arm it is longer than its box when it walks: the hand
goes up to 0.8 m ahead of the trunk. Its route keeps 0.4 m from obstacles
(`robot_radius`), a turn on the spot asks for 0.8 m (`turn_room`), and a
point 6 cm above the ground is an obstacle (`cmu_obstacle_height`), so it goes
round the corridor with the 7 cm steps. It starts at (0, 4): the middle of the
house is a passage of 1.1 m, where it cannot turn round without touching the
walls (5 of 5 runs did).

**Limits.**

- Steps between 3 and 6 cm are neither climbed nor seen as obstacles.
- The planner does not know where the hand is. The margins above are for the
  hand as it is carried; an arm that reaches out needs its own check.
- The lidar does not see the arm, which on a real robot hides part of the
  view ahead.
- Not walked: frontier exploration, generated houses, with something in the
  hand.
- Simulation only. The program that runs the policy on a real AS2 has
  not run on a robot yet either (`docs/as2.md` of lightmanip-deploy).

## Limitations

- **Lidar only.** The CMU planner's terrain analysis takes lidar scans;
  there is no depth-camera mode for the walking robots.
- **The planner does not know the gait's limits.** A point 15 cm above the
  ground is an obstacle (`cmu_obstacle_height`); the policy climbs 7 cm
  steps reliably. A step between 8 and 15 cm is not an obstacle to the
  planner and may stall the robot.
- **The walk into a turn can pass a wall's end within 0.1 m.** The turn
  guard gives a turn on the spot room; it does not change how near the
  local planner walks to an obstacle before the turn (0.052 m at the
  nearest in 335 runs, no contact;
  [A turn next to an obstacle](#a-turn-next-to-an-obstacle)). The guard
  takes its obstacles from the terrain map, so it does not see one lower
  than 15 cm (`cmu_obstacle_height`), and between obstacles where no step
  gives more room the turn is as it was.
- **A frontier was given up in one run; the cause is not known.** In 1 of 56
  runs of `frontier_smoke.test` the explorer gave up a frontier 6.3 m away
  in the open east room, 7 s after it chose it, with the Lite3 at
  (2.62, 2.33): for 6 s it had read a speed of 0.05 m/s or less
  (`stall_time`). The Lite3 walked to the next frontier, 0.9 m from the
  first, at once, mapped 98.6 %, came home and touched nothing; the test
  fails on any frontier given up. That run was not recorded, and 50 further
  runs with a bag did not show it.
  The explorer then read only the speed along the ground, twice a second,
  and a Lite3 that turns on the spot moves at 0.02 to 0.05 m/s: in the
  scripted runs above a turn of 85° to 126° (2.4 to 3.6 s) counted as up to
  3.5 s of standing still. Since 2026-11-27 a turn is not standing still
  (yaw rate above 0.1 rad/s). 250 runs since have given no frontier up (20,
  then 230 on 2026-11-30 with the turn guard), more than the 168 that
  [TESTING.md](TESTING.md#failures-that-do-not-happen-every-time) asks
  for, and the fault has left its table. The cause of that one run is
  still not known: half a turn takes 5.2 s, less than the 6 s.
- **It can fall on the corridor's steps under frontier exploration.** The
  waypoint mission goes through the fixed house's corridor along its axis,
  up the ramp and down the steps. The frontier explorer's routes are not
  bound to that: to the planner the steps are ground, so a route may go
  through the corridor from either end. In 2 of 26 runs in generated houses
  ([Measured](#measured)) the Lite3 fell, both times where it entered the
  corridor at the steps' end to go up them:
  - House 8 (2 steps): on the way home after the last frontier, 0.4 m off
    the corridor's axis. A front lower leg touched the side wall 0.3 s
    before the fall; the Lite3 lay on the first step.
  - House 10 (3 steps): on the way to a frontier 13 m away, 0.17 m off the
    axis. At t = 38.7 s a hind hip and thigh were down on the two lower
    steps; it fell at 42.4 s at the foot of them.

  Which of the two it is, the steps taken upwards or the place off the
  axis, has not been separated. In another run of house 10 it went through
  the corridor without a fall (peak torso z 0.54 m), and 80 runs in houses
  1 to 10 on 2026-11-30 had no fall.

  In the fixed house the same shows in `frontier_smoke.test`, when the last
  frontiers take the Lite3 south through the corridor, up the steps: in 10
  of 230 runs on 2026-11-30. In 1 of the 10 it pitched onto its nose 0.26 m
  onto the platform and lay there to the end of the run; the simulator
  reports no fall for a body on the platform, and the test fails with
  `did not get home`
  ([TESTING.md](TESTING.md#failures-that-do-not-happen-every-time)). The
  entry does not tell that run from the other nine: all ten climbed at the
  planner's 0.6 m/s, 0.06 to 0.26 m off the axis and up to 9° to 20°
  across it (that run 0.18 m and 20°). A run of 2026-11-28 ended the same
  way (1 of 228, on a branch that was not merged). On 2026-12-02, on the
  branch that added the operator's console (no manual command in that
  test), it fell on the steps themselves, next to the corridor's east wall,
  about 61 s into the mission on its way to a southern frontier: the hind
  legs touched the wall, the torso the upper step, and the simulator
  reported the fall; the 10 runs after it passed. The mission's waypoints
  take the corridor the other way, up the ramp and down the steps: 65 of 65
  runs without a fault on 2026-11-30. Its last leg ended at these steps
  twice, under ROS 2, without the repair of 2026-12-11
  ([The router's memory of walls](#the-routers-memory-of-walls)).
  `explore.py --no-terrain` measures a change in houses without the
  corridor.
- **On the mission's last leg the Lite3 walks to the corridor's mouth
  before it turns home.** The router's route leads down the strip beside
  the corridor from the leg's start, but the Lite3 comes round a wall's
  end at 0.6 m/s, arrives at the corridor's north end (the steps begin
  0.8 m further), is stepped away from the wall's end by the turn guard,
  turns for about 4 s and walks back. No contact and no fall in 68
  missions with the router's rule as it is now, under ROS 1 and ROS 2
  ([The router's memory of walls](#the-routers-memory-of-walls)); the walk
  there is the local planner's and is unchanged.
- **Static worlds only.** The terrain analysis is set up for a world that
  does not change (`clearDyObs` false), and the waypoint router keeps an
  obstacle in a place the lidar does not see.
- **Ground-truth pose.** No odometry or SLAM is in the loop.
- **Frontier exploration is tested with the Lite3 in the house only.** The
  T1 has done it there in 5 runs by hand ([HUMANOID.md](HUMANOID.md#measured));
  both robots have done it in generated houses ([Measured](#measured)),
  which no test step runs; neither has in the forest.
- **The frontier map is not checked or saved.** Coverage counts known cells;
  the map is not compared with the simulator's world, and it is not written
  to a file.
- **Blind policy.** It cannot see terrain, so higher steps need a
  terrain-aware policy.
- **Tested locally only.** The model and policy are downloaded;
  `scripts/run_local_tests.sh` runs `lite3_smoke.test` when they are there.

## Next Steps

1. **Odometry**: replace the ground-truth pose with lidar-inertial odometry
   (e.g. FAST-LIO) on simulated IMU and lidar.
2. **Gait limits**: tie the planner's obstacle height to the gait's
   measured limit.
3. **Dynamic worlds**: let the terrain analysis clear what has moved, and
   the waypoint router forget an obstacle that has gone from a place the
   lidar does not see
   ([The router's memory of walls](#the-routers-memory-of-walls)).
4. **Terrain-aware gait**: a policy that sees the terrain (height scan) for
   higher steps.
5. **Hardware**: a Lite3 hardware branch (`hardware/*`) once the above
   are done.
6. **The lite planner on a real quadruped**: a hardware branch with the
   robot's lidar SLAM and a driver from `/cmd_vel` to the vendor's motion
   interface ([HARDWARE.md](HARDWARE.md#a-walking-or-wheeled-robot)); then
   the same missions on the floor, starting at low speed.
