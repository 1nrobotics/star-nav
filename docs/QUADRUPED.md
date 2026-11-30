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
| House with the lidar: furniture, 12° ramp, 0.21 m platform, 7 cm steps | 12/12 waypoints, no contacts |
| Frontier exploration (`explore:=frontier`) | Working in the house |
| Depth camera | Not supported: the planner takes the lidar's scans |
| Localisation | Simulator ground truth |
| Steps above 8 cm | Not supported (blind policy) |
| Hardware | None |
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
  ==== ZeroMQ bridge ==== MuJoCo
  -> tracking.Holonomic.limit: speed and turn-rate limits
  -> walking policy (ONNX, 83 Hz): command -> 12 joint targets
  -> PD (500 Hz): joint targets -> torques

lidar (world frame) -> terrainAnalysis: height above the ground -> localPlanner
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
([Limitations](#limitations)).

The forest test no longer compares a map with the pillars: that check read
EGO's map.

## Limitations

- **Lidar only.** The CMU planner's terrain analysis takes lidar scans;
  there is no depth-camera mode for the walking robots.
- **The planner does not know the gait's limits.** A point 15 cm above the
  ground is an obstacle (`cmu_obstacle_height`); the policy climbs 7 cm
  steps reliably. A step between 8 and 15 cm is not an obstacle to the
  planner and may stall the robot.
- **A turn next to an obstacle can touch it.** The path follower turns the
  robot round on the spot when its next point lies at its side or behind
  it. The Lite3 walks past an obstacle as near as 0.3 m from its own centre,
  and a turn on the spot takes a circle of 0.36 m round the centre, more
  with the legs. The planner does not check that room (`checkRotObstacle`
  is off). Seen in two tests
  ([TESTING.md](TESTING.md#failures-that-do-not-happen-every-time)) and
  once from a script:
  - On the way to the last waypoint of the house mission the Lite3 walks
    past the north end of the corridor's west wall, to about (1.0, 1.95),
    and turns round there, 0.35 m from the wall's end. In 1 of 21 runs of
    `lite3_smoke.test` it stood 7 cm nearer and its front right foot touched
    the wall for 0.09 s; it reached all 12 waypoints, and the test failed on
    the contact.
  - In 1 of 76 runs of `frontier_smoke.test` the frontier ahead was seen
    while the Lite3 walked south past the cabinet, 0.45 m from its east
    face, and the next frontier lay behind it. The local planner walks
    forwards only and takes a goal behind the robot for one at its side,
    here the cabinet's side: the Lite3 walked on for 1.6 s, went round the
    cabinet's corner and turned round 0.25 m from it. Its front right lower
    leg touched the corner at (3.7, -2.5) for 0.5 s. It mapped 98.7 % and
    came home; the test failed on the contact.
  - The same change of goal alone, from a script: the Lite3 starts at
    (3.3, 1.0) with the goal (3.75, -3.35), and while it passes the cabinet
    (at y between -1.0 and -1.7) the goal becomes (-4.55, 2.05). 1 contact
    in 54 runs of 35 s: it turned round 0.32 m from the cabinet's east face
    and a hind leg touched it. In the other 53 the box round the robot
    (0.61 m x 0.39 m) came within 0.07 to 0.20 m of the cabinet.

  - In generated houses, 3 contacts in 36 runs of `frontier_smoke.test`
    ([Measured](#measured)), each where the route turns round a corner. In
    houses 2 and 8 the Lite3 went through a door (1.5 m and 1.9 m wide)
    0.18 m and 0.28 m from the jamb on the inside of its turn, and a front
    leg touched the jamb for 1.3 s and 0.2 s. In house 2 without the
    corridor it came through a door and turned along the bed 0.19 m from
    its side; a front foot touched the bed's corner for 0.2 s. All three
    runs mapped the house and came home. These ten houses have 2 to 5
    doors each, so 4 to 10 jambs to turn round; the fixed house has one
    wall end on the route. Here the contact showed in 1 run in 12.

  It is not fixed. Two things were tried on 2026-11-28, on a branch that
  was not merged (their code is not in the repository):
  - **`checkRotObstacle`**, the local planner's own check, in the scripted
    change of goal. In 6 runs the Lite3 turned round no further from the
    cabinet, and in 1 of them it was left without a path half-way through
    the turn and stopped 4 cm from the cabinet.
  - **A rule in the waypoint router**: a new goal behind the Lite3 waited
    while the robot walked on to its old goal, until it had 0.7 m round
    its centre to turn in. In 228 runs of `frontier_smoke.test` the Lite3
    did not touch the cabinet; the goal waited next to it in 159 of them,
    2.1 s on average. The rule was dropped: in 1 of the 228, after such a
    wait at the corridor's north mouth, the Lite3 went through the
    corridor, came to lie with a thigh on the platform of its steps and
    stayed there to the end of the run. The cause is not known, and 40
    scripted runs of that change of goal did not show it again.
  - The rule did not act at the wall's end, where no goal changes: 1
    contact there in 22 runs of `lite3_smoke.test`, and 3 in the 228 runs
    of `frontier_smoke.test`, on the way home after the last frontier.
    `main` has not shown the contact on the way home (76 runs).

  A larger smallest path scale (`cmu_min_path_scale`) has not been tested.
- **A frontier given up in one run; the cause is not known.** In 1 of 56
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
  (yaw rate above 0.1 rad/s). 20 runs since have given no frontier up. That
  does not show the fault is gone: half a turn takes 5.2 s, less than the
  6 s, and 168 runs without it are needed
  ([TESTING.md](TESTING.md#failures-that-do-not-happen-every-time)).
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
  the corridor without a fall (peak torso z 0.54 m). The run in the fixed
  house that ended with the Lite3 lying on the steps' platform (above) may
  be the same fault. `explore.py --no-terrain` measures a change in houses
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
