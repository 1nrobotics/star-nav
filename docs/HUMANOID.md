# Humanoid (Booster T1): Development Status

The T1 runs the same exploration mission as the quadrotor and the Lite3
quadruped, with the Lite3's planner (CMU's local planner), in the MuJoCo
simulator only. This page records how it is
built, what was measured and what is still missing. The quadruped's page,
[QUADRUPED.md](QUADRUPED.md), covers the parts the two walking robots share
(the CMU planner's settings, the velocity command) in more detail.

A second humanoid, Unitree's G1 with grippers, has
[its own section](#the-g1-with-grippers); the rest of this page is the T1's.

## Summary

- **Robot**: Booster Robotics' T1 (1.16 m, 12 actuated leg joints, arms
  fixed), the model of their training framework
  [booster_gym](https://github.com/BoosterRobotics/booster_gym).
- **Walking**: booster_gym's trained velocity policy, run in NumPy (no
  PyTorch). Model and policy (Apache-2.0) are downloaded at a pinned commit by
  `./scripts/setup_mujoco_env.sh --t1`, not committed.
- **Planning**: CMU's local planner, as for the Lite3. It sends the policy
  a velocity; the lidar on the head feeds its terrain analysis, to which the
  house's ramp and steps are ground. It is the default planner of a legged
  robot ([PLANNER_INTERFACE.md](PLANNER_INTERFACE.md)); `planner:=lite`
  walks the T1 with the lite planner (one run so far,
  [below](#measured)), and `planner:=ego` stops the launch. Until November 2026 the T1 could also follow EGO at
  trunk height behind a terrain filter; results on this page that name EGO
  or the depth camera are from then.
- **Launch / test**: `exploration_t1.launch`, `t1_smoke.test` (house, lidar
  by default; `world:=forest`). It is part of the `legged` group of
  `scripts/run_local_tests.sh`; what must hold, and how a fall in a test run
  is judged: [TESTING.md](TESTING.md). The same mission passes under ROS 2
  Humble, in a container, from the same sources, launch file and test, and
  the T1 falls on the steps there as it does under ROS 1 (4 of 55 runs,
  [below](#measured); [ROS2.md](ROS2.md)).
- **Operator's console** ([CONSOLE.md](CONSOLE.md)): it drives the T1 as
  it drives the Lite3 (the same planner and turn guard), but has not been
  tested with the T1, under ROS 1 or ROS 2. `camera_rate:=10` renders the camera in its face for
  the console; one image was checked, the stream was not.
- **Quadrotor-only parts**: none. The T1 uses nothing of `utils/uav_simulator/`
  and `utils/rviz_gcs_plugin/` (as the Lite3: [QUADRUPED.md](QUADRUPED.md#summary));
  in RViz it is drawn from its odometry.

## Architecture

The chain is the Lite3's ([QUADRUPED.md](QUADRUPED.md#architecture),
[GROUND_PLANNING.md](GROUND_PLANNING.md#10-the-cmu-planner-in-star-nav)):

```
waypoints ─► waypoint router (A* on the terrain map) ─► local planner ─► path follower
                ▲                                        (0.5 m/s)           │
   terrain analysis (returns up to 1.25 m above the ground)          velocity (vx, ωz)
                ▲                                                            ▼
   lidar on the head (1.2 m, −50° … 30°)                    policy, 50 Hz (NumPy MLP)
                                                                             │
                                                            joint PD, 500 Hz ─► MuJoCo
```

### Control (`mujoco_sim/star_nav_mujoco/robots/t1.py`)

- **Model**: `T1_locomotion.xml` with its 24 meshes, attached to the scene with
  `MjSpec` under the `t1/` prefix. A depth camera goes in the face and a lidar
  housing on the head. The meshes move to geom group 2 and the collision geoms
  to group 3, so neither sensor sees the robot.
- **Policy**: `T1.pt` is a TorchScript actor (47 → 256 → 128 → 128 → 12, ELU).
  `extract_weights` reads its eight tensors straight from the archive's raw
  `data/<i>` files, checks their sizes, and saves `policy.npz`. Nothing is
  unpickled, so no code from the download runs.
- **Observation** (as `play_mujoco.py`): gravity in the body frame, body
  angular velocity, the velocity command, a gait clock (cos and sin of a
  1.5 Hz phase, zero and stopped on a zero command so the robot stands), joint
  positions minus the standing pose, 0.1 × joint velocities, and the last
  action.
- **Action**: joint targets = standing pose + action (clipped to ±1); PD with
  kp 200 and kd 5 on hips and knees, 50 and 1 on ankles, at every 2 ms step,
  clipped to the model's torque limits.
- **Steering**: the planner's velocity (forward speed and turn rate) is the
  policy's command. The simulator can also steer the T1 to position
  setpoints with the Lite3's tracker, `tracking.Holonomic` (setpoint
  velocity plus 1.5/s × position error, turn to the planner's yaw, stand on
  a resting setpoint); that was the EGO route, and no launch file uses it
  now.

### Planning

`exploration_t1.launch` sets the robot's type (`legged`) and sizes: the
walking height, the lidar mount, the height above which returns are
overhead, the clearance and the planner speed. Everything else is in
`exploration_ground.launch`, shared with the Lite3. The lidar's beam angles
are in `robots/t1.py`.

| | Lite3 | T1 |
|---|---|---|
| Planner | CMU | CMU |
| Body height (waypoints) | 0.34 m | 0.67 m |
| Lidar | back, 0.44 m, −30° … 52° | head, 1.2 m, −50° … 30° |
| Overhead above | 0.55 m | 1.25 m (the table is an obstacle) |
| Clearance (frontier goals) | 0.3 m | 0.35 m (arms reach 0.27 m) |
| Speed | 0.6 m/s | 0.5 m/s |
| House walls | 1.0 m | 1.6 m |

## Measured

Flat ground, policy command → speed reached:

| Command | Reached |
|---|---|
| forward 0.5 m/s | 0.42 m/s |
| sideways 0.3 m/s | 0.26 m/s |
| turn 0.5 rad/s | 0.51 rad/s |

Terrain (house corridor, setpoint moving at 0.2–0.6 m/s):

| Obstacle | Result |
|---|---|
| 12° ramp up, 7 cm steps down | 9 of 10 runs (one fall walking 0.3 rad off the corridor's axis) |
| 7 cm steps up | Falls in 11 of 12 runs |

Verification on 2026-11-26, with the CMU planner (one run each unless
noted; times are simulated):

| Check | Result |
|---|---|
| `t1_smoke.test` (house; the default) | 12/12, 0 contacts, 0 timeouts, reached the platform (peak trunk z 0.87 m), 183 s |
| `t1_smoke.test world:=forest` | 12/12, 0 contacts, 0 timeouts, 166 s |
| `t1_smoke.test planner:=lite` (house; the lite planner, [QUADRUPED.md](QUADRUPED.md#the-lite-planner)), 1 run on 2026-12-07 | 12/12, 0 contacts, 0 timeouts, reached the platform, 188 s. One run does not show how often the T1 falls on the steps with it; no test step runs it |
| `t1_smoke.test` (CMU planner), 2 runs on 2026-12-07 and 2 on 2026-12-08, on the branch that added the lite planner | 2 passed (181 s, 180 s); in 2 the T1 fell 75 s and 74 s into the mission, the known fall on the steps. The launch starts the same nodes with the same parameters as before that branch |
| `t1_smoke.test` (CMU planner), 11 runs on 2026-12-10 (one in the whole test script, then `--repeat 10`), on the branch that put the nodes on one source for ROS 1 and ROS 2; under ROS 1 | 8 passed; in 3 the T1 fell going down the steps, 78 s, 76 s and 75 s into the mission. 3 of 11 is not told apart from the 5 of 24 before it by so few runs |
| `t1_smoke.test` under ROS 2 Humble ([ROS2.md](ROS2.md)), 1 run on 2026-12-09 and 1 on 2026-12-10 | 2 passed: 12/12, 0 contacts, reached the platform (peak trunk z 0.88 m and 0.87 m), 184 s and 179 s |
| The same under ROS 2, 10 runs (`run_local_tests.sh --repeat 10 t1-ros2`, 2026-12-10), then 1 in the whole test script | 11 passed: 12/12, 0 contacts, reached the platform (peak trunk z 0.87 to 0.89 m), 177 to 190 s; no fall. With the 2 above: 13 of 13 under ROS 2, next to 8 falls in 36 runs under ROS 1 (the rows above, and `t1` in the same whole script, which passed: 12/12, 0 contacts, 181 s). The simulator and the policy are the same. If the T1 fell as often under ROS 2, 13 runs without a fall would come about once in 25 times (an exact test of the two counts: p = 0.07): a hint that it falls less often there, not a proof, and why it would was not looked for |
| `t1` and `t1-ros2` in two more runs of the whole test script (2026-12-10) | 4 passed: 12/12, 0 contacts, peak trunk z 0.87 m under ROS 1 and 0.88 m under ROS 2 both times. With them 15 of 15 under ROS 2, next to 8 falls in 38 runs under ROS 1. If the T1 fell as often under ROS 2, 15 runs without a fall would come about once in 35 times (an exact test of the two counts: p = 0.06): still a hint, not a proof |
| The mission under ROS 2 40 times on 2026-12-11, in the benches that compared the waypoint router's rule before and after ([QUADRUPED.md](QUADRUPED.md#the-routers-memory-of-walls); 10 runs of each rule, twice) | 36 passed; in 4 the T1 fell going down the steps, 75 to 78 s into the mission (3 with the rule before, 1 with the rule now). The same benches under ROS 1: 3 falls in 44 runs. So the 15 of 15 of the rows above were chance: the T1 falls on the steps under ROS 2 as well, 4 of 55 runs so far. With the rule now, its route on the last leg no longer leads through the corridor (0 of 20 runs; 19 of 19 before) and leg 7 goes through it as before (20 of 20) |
| `t1_smoke.test`, 10 runs (`run_local_tests.sh --repeat 10 t1`) | 8 passed; in 2 the T1 fell going down the steps, about 75 s into the mission |
| The same, 10 more runs (2026-11-27) | 9 passed; in 1 the T1 stumbled off the last step 73 s into the mission, leaned on the corridor's wall and fell 5 s later |
| `exploration_t1.launch explore:=frontier` (house), 5 runs (2026-11-27; the first with the T1) | In all 5 no frontier was left and the T1 came home: 16 to 17 frontiers, 99.7 % of the floor inside the walls known, 80 to 84 s, 29 to 30 m walked, home within 0.21 to 0.30 m, no fall, 0 contacts. 2 more runs after the explorer stopped taking a turn on the spot for standing still: 15 and 17 frontiers, none given up, no fall, 0 contacts. No test runs it ([QUADRUPED.md](QUADRUPED.md#frontier-exploration-explorefrontier) describes the mission) |

Generated houses (`world:=rooms seed:=N`;
[skills/room-worlds](../skills/room-worlds/SKILL.md)), 2026-11-30: one run
of `frontier_smoke.test robot:=t1` per house, by
`skills/room-worlds/scripts/explore.py --robot t1`; the coverage is that of
the floor without the furniture's footprints. No test step runs these:

| Check | Result |
|---|---|
| Houses 1 to 10 (`--seeds 1-10`) | 9 passed: 10 to 14 frontiers, 99.3 to 100 % known, 56 to 67 s, 19 to 26 m walked, home within 0.23 to 0.29 m, no fall, 0 contacts. House 10: fell going up the corridor's steps ([Limitations](#limitations)) |
| Houses 1 to 5 without the corridor (`--seeds 1-5 --no-terrain`) | 5 passed: 6 to 13 frontiers, 99.9 to 100 % known, 38 to 55 s, 14 to 20 m walked, no fall, 0 contacts |

When the T1 was added it followed EGO (`planner:=ego`, since removed; these
rows cannot be repeated from the launch files):

| Check | Result |
|---|---|
| `t1_smoke.test` (house, lidar; the default) | 12/12, 0 contacts, 0 timeouts, reached the platform (peak trunk z 0.88 m), 236 s |
| `t1_smoke.test world:=forest` | 12/12, 0 contacts, 0 timeouts, all 84 pillars mapped |
| `t1_smoke.test world:=forest sensor:=depth` | 12/12, but 36 contact steps (see Limitations) |
| `lite3_smoke.test`, `mujoco_smoke.test`, `sim_smoke.test` | pass (regression) |
| `pytest` in `mujoco_sim/` | 39 passed (with both robots downloaded) |

## Limitations

- **Cannot climb the house's steps.** The policy was trained on terrain with
  steps of about 2 cm. Going down 7 cm steps works in most runs (see
  [Measured](#measured)); going up does not. The mission goes up the
  ramp and down the steps, but nothing stops the planner from routing up
  the steps: to its terrain analysis anything lower than 0.15 m is ground.
  Frontier exploration in generated house 10 shows it: the corridor's
  steps face the south-east corner, the next frontier lay 13 m away to the
  north-west, and the route went into the corridor at the steps' end. The
  T1 fell there 40 s into the run, its trunk on the platform. The Lite3
  fell at the same place in 1 of its 4 runs of that house
  ([QUADRUPED.md](QUADRUPED.md#limitations)).
- **Lidar only.** The CMU planner's terrain analysis takes lidar scans;
  there is no depth-camera mode. (With EGO and the depth camera the T1
  brushed a stump in the forest: EGO planned over an obstacle lower than
  the robot.)
- **Arms have no collision geoms** in the upstream model, so a touch with
  an arm would not be counted. The CMU planner's paths keep 0.45 m clear
  (0.23 m where nothing else is free), which is less than the 0.27 m the
  arms reach. The waypoint router's route stays 0.27 m from an obstacle
  (`robot_radius` in `exploration_t1.launch`).
- **Turns next to an obstacle are not measured.** The Lite3's turn guard
  ([QUADRUPED.md](QUADRUPED.md#a-turn-next-to-an-obstacle)) is off for the
  T1 (`turn_room` 0 in `exploration_ground.launch`): how near its turns
  come has not been measured, and neither has a guard with its gait.
- **A fall ends the mission.** There is no get-up controller (see
  [Falls and getting up](#falls-and-getting-up)), and a fall is only logged:
  the smoke test fails later, on a waypoint timeout.
- Shared with the Lite3: static worlds only, ground-truth pose, a blind policy, and tests that run locally only (the
  assets are downloaded).

## The G1 with grippers

Unitree's G1 (29 joints) with a Dex1-1 gripper on each arm, in the MuJoCo
simulator:

- **It navigates**: the house's mission with the CMU planner, as the T1 and
  the quadrupeds do (`exploration_g1.launch`, `g1_smoke.test`).
- **It fetches in the house** (`explore:=fetch`, `fetch_smoke.test`): the
  planner walks it to a table, it takes a bottle with its right hand, the
  planner walks it to another table, and it puts the bottle down there
  ([below](#fetching-in-the-house)).
- **The motion alone** (`mujoco_sim/star_nav_mujoco/fetch.py`, no ROS): the
  same between two tables in an empty place, straight and without a planner.
  It is for measuring the grasp.

```bash
./scripts/setup_mujoco_env.sh --g1
./scripts/fetch_cmu_paths.sh
roslaunch star_nav_bringup exploration_g1.launch explore:=fetch seed:=1
rostopic pub -1 /exploration/trigger geometry_msgs/PoseStamped '{}'   # in another terminal: go
cd mujoco_sim && .venv/bin/python -m star_nav_mujoco.fetch --seeds 0-9  # the motion alone
```

**Control** (`mujoco_sim/star_nav_mujoco/robots/g1.py`). Two policies, both
from [lightmanip-deploy](https://github.com/lightorigins/lightmanip-deploy),
share the work as in upstream's program for the real robot:

| | Walking | Whole-body controller |
|---|---|---|
| From | Unitree (`unitree_rl_mjlab`) | Light Origins; how it was trained is not published |
| Takes | a velocity | the path of both palms, one second back and one ahead |
| Moves | the legs; the arms swing with them | everything; the body steps as far as the hands need it |
| Used | to walk, also with the bottle | to move the hands, and from half a metre in front of a table |

From walking to the hands the robot has to stand still, then the targets go
over within 1 s; back to walking within 0.2 s. Both are upstream's. With the
bottle it sometimes goes on rocking a little, above upstream's limit; after
2 s ours is looser.

**At a table** both hands go first, and the body steps after them. While one
hand works the feet stay (upstream's own mode for standing). With the steps
left on, the body sometimes came within 0.10 m of the table's edge and
touched it. The hand is also nearer to where it is sent, before the
correction that follows each move: 1.9 mm (median) instead of 5.4 mm, and
more than 10 mm in 4 % of the moves instead of 34 % (80 runs each). The
largest miss is as before, 48 mm: it still happens that a hand reaches short.

**Walking with something in its hands** is our addition. The arms keep their
joint angles, and the policy is told that they are at rest; told where they
are, it falls. It is also told that it leans forward a little, and more when
it drifts forward while it stands, so it leans back against the weight.
Without that it did not stop reliably and walked into the table. This works
with the hands at the body's sides, 0.26 m ahead and 0.85 m high; held up
in front it kept stepping forward.

Until 2026-12-29 the whole-body controller also walked, its palms carried by
a point that moved at the planner's velocity. The body turned 6.5° left and
right with each pair of steps, and correcting the heading passed that on to
the hands, which swayed by 6 cm.

Walking on flat ground (2026-12-29, one run each; at 0.5 m/s the body turns by
1.4° with the steps):

| Command | Reached |
|---|---|
| forward 0.1, 0.3, 0.6 m/s | 0.13, 0.32, 0.62 m/s |
| sideways 0.3 m/s | 0.24 m/s |
| backward 0.3 m/s | 0.26 m/s |
| turn 0.4, 0.8 rad/s | 0.42, 0.77 rad/s |
| forward 0.4 m/s with turn 0.4 rad/s | 0.42 m/s, 0.36 rad/s |
| less than 0.1 (m/s and rad/s together) | it stands |

| Mission (house, 12 waypoints) | Result |
|---|---|
| ROS 1 | 10 of 10 (2026-12-29): 12/12 waypoints, no contact, no fall, 177 to 187 s |
| ROS 2 (`g1-ros2`) | 1 of 1, no contact |

**The motion alone** (`fetch.py`, 2026-12-29). Seeds 40 to 79 with the
bottle's exact place, 40 to 59 with an error on it, none of them used before.
Each seed is another layout: the tables' places, headings (±23°) and heights (0.68 to 0.85 m), the
bottle's place, the robot's start.

| Error of the bottle's place (each axis, 1 sigma) | Done | From the goal: median, most | Touched a table |
|---|---|---|---|
| 0 | 40 of 40 | 2 mm, 8 mm | 0 runs |
| 10 mm | 19 of 20 | 8 mm, 25 mm | 0 runs |
| 20 mm | 12 of 20 | 11 mm, 38 mm | 0 runs |

In all nine failures the fingers closed beside the bottle or lost it at the
first table. A run takes 51 s (median). Seeds 0 to 39 were run before a last
fix: 39 of 40, 20 of 20 and 15 of 20; in the 40th the robot rocked on and the
hands never took over, which is what the fix is for. Only friction holds the bottle (0.3 kg, 6 cm
thick). Its contacts settle in 2 ms, a hard bottle; with MuJoCo's default of
20 ms it crept 3 cm through the fingers on the way, because every footfall
jerks the hand.

**Limits.**

- The bottle's and the tables' places come from the simulator: no camera sees
  them. A camera has to find the bottle to about 1 cm.
- After a grasp beside the bottle it gives up; it does not try again.
- One bottle, taken from the side with the right hand, on a table 0.68 to
  0.85 m high. It has not bent down to the floor or used both hands.
- Of the grippers only the fingers' pads collide, with the bottle as with
  tables and walls; the checks for contacts do not see the rest of them.
- Its hands can touch a wall when it turns next to one with something in them
  ([below](#fetching-in-the-house)).
- Not tried: steps, frontier exploration, generated houses.
- Simulation only.

### Fetching in the house

`fetch_mission.py` (`star_nav_bringup/scripts/`) takes the place of the
exploration manager. It uses the planner through its interface only, so any
planner that sends a velocity can walk the robot:

1. The planner is sent a place 0.8 m in front of the table
   (`/move_base_simple/goal`).
2. Within 0.4 m of it the mission steers the robot itself, on
   `/cmd_vel_manual`: to the table a planner does not go, since it is an
   obstacle. The planner gives way to these commands and stops them where an
   obstacle is in the way ([PLANNER_INTERFACE.md](PLANNER_INTERFACE.md)). It
   turns to the table and stands. From here the whole-body controller moves
   the robot: both hands go over the table, and the body follows.
3. With its feet in place it moves the hand: beside the bottle, forward,
   close, up. The distance between the fingers says whether they hold
   something.
4. Both hands go back and the body follows; then the planner is sent to the
   other table. The hands stay at the body's sides, the bottle upright.
5. Before it puts the bottle down it looks where the bottle is between the
   fingers, and aims so that the bottle, not the hand, gets to its place.

| Topic | Type | |
|---|---|---|
| `hands/goal` | `trajectory_msgs/MultiDOFJointTrajectory` | where the fingertips are to be and in how many seconds (the first point), by the hand's name (`left`, `right`). Frame `world`: the hand goes there and the robot does not walk; with both hands named the body steps after them, with one the feet stay. Frame `base` (the floor under the robot, along its heading): the hands are carried there and the robot can walk; a hand that is not named goes back beside the body |
| `hands/grip` | `sensor_msgs/JointState` | how far the fingers are to be apart (m) |
| `hands/state`, `hands/opening` | `sensor_msgs/MultiDOFJointState`, `sensor_msgs/JointState` | where the fingertips are (world), how far the fingers are apart |
| `objects/bottle`, `objects/source_table`, `objects/goal_table` | `geometry_msgs/PoseStamped` | true poses from the simulator (`--task fetch`): the bottle's middle; the middle of a table's front edge. A detector would publish the same topics |
| `/exploration/state` | `std_msgs/String` | `WAIT_TRIGGER`, `GO_TO_SOURCE`, `TAKE`, `GO_TO_GOAL`, `PUT`, `FINISH`; a failure is a log line with `FAILED` |

`seed:=` chooses two of five places at the walls for the tables, their
heights (0.68 to 0.85 m) and headings (±6° from the wall's), and where the
bottle stands. The onboard sensors see the tables and not the bottle: in the
hand it would be an obstacle 0.3 m in front of the robot, which a real robot
has to filter out of its scans as it does itself. The bottle touching
anything but the fingers and the tables counts as a contact.

**Results** (2026-12-29, ROS 1, CMU planner). Seeds 240 to 259, not used
before: 20 of 20 missions succeeded, the bottle 2 to 4 mm from its place and
upright, no contact, 65 to 128 s for 15 to 45 m of walking. Two missions ran
at a time. An earlier set (from seed 200) was stopped after eight: in two the
robot touched a table, once with the bottle on the floor. That is why the feet
now stay while a hand works, and why it stops 0.2 m farther from a table.
Under ROS 2 (`fetch-ros2`) 1 of 1 succeeded. The place of the bottle is the simulator's.

**Limits**, besides those above:

- The bottle creeps through the fingers while the robot walks
  (1 to 3 mm in 25 to 70 s of walking): MuJoCo's soft contacts under the footfalls. The mission
  corrects for it when it puts the bottle down, with the bottle's true pose.
  On a way of many minutes it would lose the bottle.
- With the lite planner (`planner:=lite`) the G1 walked onto the corridor's
  7 cm steps and fell in one of the first four layouts, though its `max_step` is
  0.05 m. The CMU planner, the default, walks round them.
- While it carries the bottle its fingers reach 0.45 m ahead of the body, and
  the planner turns it as if they did not: it knows the robot's length and
  width only. With the lite planner the fingers brushed a wall for 0.5 s in 1
  of 14 missions (layout 243; the bottle got to its place). With the CMU
  planner there was no contact in the 20 missions above, among them layout 243.
- When a step fails the mission ends: the robot stands where it is, with its
  hands where they are.

## Falls and getting up

**Today.** The simulator logs a fall when the trunk drops below half its
standing height (`sim.py`, `_step_legged`). The walking policy keeps running,
but it was trained for walking only and does not get up. A
robot lying on the ground plane counts no contacts, so the smoke test fails
only when the next waypoint times out.

**Why a get-up policy cannot simply be added.** `T1_locomotion.xml` actuates
the 12 leg joints only; the arms are fixed. Getting up needs the arms, so it
needs the full-body T1 model first, then a policy trained for it.

### Published work

Read in November 2026 from the papers' arXiv pages and repositories. The
numbers are each paper's own; trial counts and test conditions differ, so
they do not rank the methods.

| Work | Robot | Method | Reported results | Code |
|---|---|---|---|---|
| **HiFAR** (IROS 2025, [2502.20061](https://arxiv.org/abs/2502.20061)); Tsinghua and Booster Robotics | **Booster T1**, 23 DoF | PPO on booster_gym in two stages: lying on the back or front in the sagittal plane with loose limits, then 3D cases (crossed legs) with real joint, torque and speed limits. Episodes start from six key poses of a hand-made get-up motion. | Real robot: 20/20 from the back, 20/20 from the front, about 2.8 s. Simulation (Webots): 10 trials per condition. | [Hi-FAR/HiFAR](https://github.com/Hi-FAR/HiFAR): training code, T1 resources and a MuJoCo play script. No weights listed. |
| **FRASA** (preprint, 2024, [2410.08655](https://arxiv.org/abs/2410.08655)); Rhoban, Bordeaux | Sigmaban, a servo-driven RoboCup KidSize humanoid, 20 DoF | CrossQ, trained in MuJoCo. Five joints in the sagittal plane (elbow, shoulder, hip, knee and ankle pitch), mirrored left and right. From the back and the front. | Validated on the real robot; reported better than the team's hand-tuned keyframes. No numbers on the pages read. | [Rhoban/frasa](https://github.com/Rhoban/frasa), MIT, with the Sigmaban MuJoCo model. No weights listed. |
| **HoST** (RSS 2025, best systems paper finalist, [2502.08378](https://arxiv.org/abs/2502.08378)) | Unitree G1, 23 DoF; also H1, Mini Pi | PPO from scratch, no motion data, proprioception only. Four reward groups with a critic each; an upward pull that starts at 200 N and is reduced as it succeeds; an action bound that tightens; a smoothness regulariser (L2C2). | Simulation: 99.5 % ground, 99.8 % platform, 94.2 % wall, 98.5 % slope. Real: 20/20 over the four terrains. Without the pull curriculum or the separate critics: 0 %. | [OpenRobotLab/HoST](https://github.com/OpenRobotLab/HoST), MIT, Isaac Gym. No weights listed. |
| **HumanUP** (RSS 2025, [2502.12152](https://arxiv.org/abs/2502.12152)) | Unitree G1, 23 DoF controlled | Two stages. I: find a get-up (or roll-over) motion with a simplified model and weak limits. II: track that motion slowed 8×, with the full model, strong smoothness and torque limits, and randomised postures and terrain. No human motion data. | Simulation: 95.3 % from the back, 92.1 % from the front. Real, six outdoor surfaces: 78.3 % from the back, against 41.7 % for the manufacturer's controller; about 6 s. | [RunpeiDong/humanup](https://github.com/RunpeiDong/humanup), Isaac Gym |
| **FIRM** (ICRA 2026, [2511.07407](https://arxiv.org/abs/2511.07407)) | Unitree G1, 23 DoF | One policy for avoiding a fall, falling with less impact, and getting up. RL tracks 25 key frames from each of five human videos; the result is distilled into a diffusion policy. | Simulation: 96.3 % flat, 93.2 % uneven, 55.9 % wavy ground. Real: 10/10 on a mat, 8/10 on a slippery floor. | Not stated |
| **ReLoco** (preprint, November 2026, [2611.23916](https://arxiv.org/abs/2611.23916)) | Tiangong 3.0, 64.5 kg, 23 DoF controlled | One proprioceptive policy for walking, getting up and resuming the command. Adversarial motion priors with one discriminator and an output per behaviour; references are retargeted human motions replayed by a tracking policy in simulation; an upward pull from 400 N, reduced to zero. | Simulation: get-up 96.8 %, push recovery 96.96 %. Real: 30/30 get-ups in 2.64 ± 0.64 s; recovered from all 34 falls where control continued (47 kicks, 8 stopped by hardware protection). | Not stated |
| **ROOF** (preprint, October 2026, [2610.42097](https://arxiv.org/abs/2610.42097)) | Unitree G1, 29 DoF | Getting up under an overhead obstacle (a table). A reward for reducing the overlap between robot and obstacle, plus a diffusion motion prior from LAFAN1 get-up clips. The policy sees proprioception only. | Simulation: 88.5 % under plates it must lift (18.9 % without the guidance). Real: 95 of 150 over seven scenes. | Not stated |

Stubborn ([2606.12814](https://arxiv.org/abs/2606.12814), preprint, G1) is
about staying on, or returning to, a tracked motion after a 5 m/s push; it
does not describe getting up from the ground.

What the papers agree on:

- **Proprioception only.** None of the policies sees the terrain.
- **An assisting upward force during training** (HoST, ReLoco) or starting
  from key poses of a known motion (HiFAR). HoST without it reaches 0 %.
- **Smoothness has to be forced.** HoST without its smoothness term drops
  from 20/20 to 11/20 on the real robot; HumanUP's second stage exists for
  the same reason.
- **Arms are used.** FRASA drives shoulders and elbows; the others control
  23 or more joints.
- **Both lying postures in one policy are harder.** HoST reports that
  training on back and front together hurt; HumanUP rolls over first.

Where they disagree: FIRM and ReLoco both compare against HoST with their
own re-implementations. FIRM reports HoST at 23 % on uneven ground and 1/10
on the real robot, and says its HoST numbers differ from the HoST paper's.
ReLoco reports HoST slightly ahead on random fallen states (99.9 % against
98.3 %, and 1.57 s against 2.02 s). Treat cross-paper comparisons as weak.

### What HiFAR adds

HiFAR positions itself against FRASA, HoST and HumanUP:

1. **Two stages, 2D then 3D.** Stage 1 controls only the joints that move
   in the sagittal plane, from the back and the front, with loose limits
   (wider joint range, more torque). Stage 2 adds hip roll for 3D cases
   such as crossed legs, with the real position, torque and speed limits,
   pushes and terrain randomisation. FRASA stays in the plane throughout.
2. **The network grows instead of restarting.** Stage 2 adds
   zero-initialised layers at the input and output of the stage-1 network,
   so it starts out behaving exactly as stage 1 did.
3. **A mirror loss instead of forced symmetry.** Symmetry is encouraged,
   not built in as in FRASA, so sideways and crossed-leg falls are possible.
4. **Starting from key poses.** Each episode starts from one of six poses
   (three prone, three supine) of a hand-made get-up motion. This does the
   job of HoST's assisting pull, without an external force.

Its stated objections: FRASA is planar and symmetric; HoST's sub-tasks may
not suit prone and sideways falls; HumanUP tracks a motion slowed 8×, which
costs speed (HiFAR about 2.8 s on the T1, HumanUP about 6 s on the G1, not
measured against each other).

Weak points of the paper:

- No ablations, so the effect of each of the four parts is not shown.
- No quantitative comparison with any other method.
- It needs a hand-made get-up motion for the six poses; HoST needs none.
- Simulation tests use 10 trials per condition; on the real robot only the
  two lying postures have counts.

### For the T1

- **HiFAR is the direct match**: the same robot and the same training
  framework (booster_gym) as our walking policy, with a MuJoCo play script.
  It needs the 23-DoF T1 model, and a policy has to be trained (Isaac Gym,
  GPU); its licence and the model files were not checked.
- **FRASA is the lighter route**: it trains in MuJoCo, without Isaac Gym,
  but covers planar, symmetric get-ups only and would need a T1
  environment written for it.
- **The real T1 has a built-in get-up.** Booster's SDK
  ([booster_robotics_sdk](https://github.com/BoosterRobotics/booster_robotics_sdk),
  `b1_loco_api.hpp`) has `kGetUp` and `kGetUpWithMode` for the T1. That is a
  firmware action; it does not run in our simulator.

### Options, cheapest first

1. **Report the fall**: a flag in the state message (`protocol.py`,
   `protocol.h`, version bump) and an assertion in the smoke test.
2. **Reset in simulation**: put the robot back on its feet and continue.
   Keeps long missions running; it is not getting up.
3. **Train a get-up policy with HiFAR** on the 23-DoF T1 model, and switch
   between it and the walking policy on the fall flag. A separate training
   project; on hardware the SDK's `kGetUp` does this already.

Keeping the planner off steps the T1 cannot take (Next Steps 1) removes the
main cause of falls and comes before any of these.

## Next Steps

1. **Gait limits in the planner**: a per-direction step limit, or a terrain
   cost, so it never plans up steps the policy cannot climb.
2. **A terrain-aware policy** (height scan) for real stairs.
3. **Odometry** in place of the ground-truth pose, as for the Lite3.
4. **Falls**: report a fall in the state message and fail the smoke test
   on it (see [Falls and getting up](#falls-and-getting-up)).
5. **Hardware**: a T1 hardware branch (`hardware/*`) once the above are done.
