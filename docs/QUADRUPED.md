# Quadruped (Lite3): Development Status

Status of the walking-robot path on the `feature/quadruped` branch: what
works, how it fits together, what was measured, and what is missing. How to
run it: [SIMULATION.md](SIMULATION.md#mujoco-simulator) and
[mujoco_sim/README.md](../mujoco_sim/README.md#lite3-quadruped).

## Summary

| Area | Status |
|---|---|
| Lite3 in MuJoCo, upstream walking policy | Working |
| CMU local planner driving the robot | Working: terrain analysis, local planner, path follower; velocity commands |
| House with the lidar: furniture, 12° ramp, 0.21 m platform, 7 cm steps | 12/12 waypoints, no contacts (65 of 65 runs, 2026-11-30) |
| A turn on the spot next to an obstacle | A turn guard steps away first; no contact with an obstacle in 335 runs ([below](#a-turn-next-to-an-obstacle)) |
| Frontier exploration (`explore:=frontier`) | Working in the house |
| Depth camera | Not supported: the planner takes the lidar's scans |
| Localisation | Simulator ground truth |
| Steps above 8 cm | Not supported (blind policy) |
| Hardware | None |
| RViz (`use_rviz:=true`) | The robot and its track drawn from the odometry; no start panel (start the mission with the [console](CONSOLE.md) or `/exploration/trigger`). Nothing of the quadrotor's `utils/uav_simulator/` and `utils/rviz_gcs_plugin/` is used: the `launch` step checks it, and the legged missions passed with both hidden from ROS (2026-12-02) |
| Operator's console | Working in the house: mission, route, manual walking with the obstacle check, Stop, the front camera's image (`camera_rate:=10`) ([CONSOLE.md](CONSOLE.md)); `console_lite3_smoke.test` |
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
  | Every return | The cell's lowest return (the ground) and its highest within `robot_height` above that |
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
  reported the fall; the 10 runs after it passed. The mission takes the
  corridor the other way, up the ramp and down the steps: 65 of 65 runs
  without a fault. `explore.py --no-terrain` measures a change in houses
  without the corridor.
- **Static worlds only.** The terrain analysis is set up for a world that
  does not change (`clearDyObs` false).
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
3. **Dynamic worlds**: let the terrain analysis clear what has moved.
4. **Terrain-aware gait**: a policy that sees the terrain (height scan) for
   higher steps.
5. **Hardware**: a Lite3 hardware branch (`hardware/*`) once the above
   are done.
