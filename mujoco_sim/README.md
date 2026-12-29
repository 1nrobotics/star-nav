# star_nav_mujoco

Standalone MuJoCo 4 quadrotor simulator for Star Nav. It replaces the
kinematic simulator (`poscmd_2_odom` + `pcl_render_node` + `random_forest`)
with rigid-body dynamics, a flight controller, a GPU/OSMesa depth camera or a
360° lidar, collision detection and a browser viewer. It does not use ROS.

```
 mujoco_sim (Python >= 3.11, no ROS)            ROS Noetic
 ┌────────────────────────────────────┐         ┌──────────────────────────┐
 │ forest world + quadrotor (MJCF)    │  state  │ mujoco_bridge (C++)      │
 │ physics 500 Hz, SE(3) controller   │ ──────► │  odom, depth, camera_pose│──► EGO planner
 │ depth camera 30 Hz (640x480)       │  depth  │  global_cloud, contacts  │    exploration
 │ collision counter                  │  world  │                          │
 │ web viewer  http://localhost:8080  │ ◄────── │  pos_cmd                 │◄── traj_server
 └────────────────────────────────────┘   cmd   └──────────────────────────┘
                 ZeroMQ tcp://127.0.0.1:5555 (sim → ROS), :5556 (ROS → sim)
```

The bridge publishes the same topics as the kinematic simulator, so the
planner, exploration manager and RViz configuration are unchanged.

ROS runs on the simulator's clock: the launch file sets `/use_sim_time` and
the bridge publishes `/clock` from the simulation time. If the machine cannot
keep up (`rt` below 1.00 in the simulator log), the whole stack slows down with
the physics instead of commanding the quadrotor faster than it can fly. Pass
`use_sim_time:=false` to `exploration_mujoco.launch` to use wall-clock time.

## Run

Ubuntu 20.04 with ROS Noetic, plus any Python >= 3.11:

```bash
./scripts/setup_mujoco_env.sh             # creates mujoco_sim/.venv
roslaunch star_nav_bringup exploration_mujoco.launch use_rviz:=true
./scripts/trigger_exploration.sh          # in a second terminal
rostest star_nav_bringup mujoco_smoke.test          # headless end-to-end test
```

Open http://localhost:8080 to watch the flight; the camera follows the
quadrotor. The launch file starts the simulator through
`star_nav_bringup/scripts/mujoco_sim.sh`; set `MUJOCO_SIM_PYTHON` to use
another interpreter, or `start_sim:=false` if the simulator already runs.

The simulator alone:

```bash
cd mujoco_sim && .venv/bin/python -m star_nav_mujoco --help
```

| Option | Default | Meaning |
| --- | --- | --- |
| `--robot` | quadrotor | `quadrotor`, `lite3` (quadruped), `t1` (humanoid), `as2` (quadruped with an arm) or `g1` (humanoid with grippers), see below |
| `--fetch NAME` | | Download the model and policy of `lite3`, `t1`, `as2` or `g1`, or the beam table of the `mid360` lidar model, then exit |
| `--describe ROBOT` | | Print the robot's description (size, lidar mount, standing height, speed limits) as the file the launch files load, `star_nav_bringup/config/robots/<robot>.yaml`, then exit |
| `--world` | forest | `forest`, `house` (rooms, ramp, platform, stairs; `house.py`) or `rooms` (a generated house, one per seed; `rooms.py`, see [Generated houses](#generated-houses)) |
| `--seed` | 1 | Forest layout, or which generated house |
| `--task fetch` | | Two tables and a bottle in the house, at places chosen by `--seed` (`g1`; `tabletop.py`) |
| `--rooms-size X Y`, `--rooms-count MIN MAX`, `--clutter C`, `--no-terrain` | 11 11, 2 4, 0.5, off | `--world rooms` only: plot (m), fewest and most rooms, furniture (0 none, 1 about a piece per 4 m2), no ramp and steps |
| `--map-size X Y` | 50 50 | Forest extent (m) |
| `--pillars`, `--rings` | 100, 50 (walking robots: 0 rings) | Obstacle counts |
| `--start X Y Z` | 0 0 1 (walking robots ignore Z) | Spawn and initial hover point |
| `--bind` | 127.0.0.1 | ZeroMQ address (`0.0.0.0` for a bridge on another host) |
| `--sensor` | depth | `depth`, `lidar` or `both` ([docs/SENSORS.md](../docs/SENSORS.md)) |
| `--depth-rate` | 30 | Depth camera rate (Hz) |
| `--camera-rate`, `--camera-size` | 0 (none), 320 240 | Colour images of the depth camera's view a second, and their size: for an operator ([docs/CONSOLE.md](../docs/CONSOLE.md)), not the planner. The launch files' `camera_rate` |
| `--lidar-model` | uniform | The lidar to imitate (`lidar_models.py`): `uniform` (ideal spinning lidar) or `mid360` (Livox Mid-360; fetch its beam table once with `--fetch mid360`) |
| `--lidar-range` | the model's (uniform: 10, mid360: 40) | Maximum range (m) |
| `--lidar-pitch` | the robot's for the model (T1 with `mid360`: 30, otherwise 0) | Tilt the lidar nose-down (deg) |
| `--lidar-rate`, `--lidar-noise` | 10 Hz, 0 | Scans per second, range noise (m) |
| `--lidar-beams`, `--lidar-columns`, `--lidar-vfov` | 32, 1024, the robot's | The `uniform` model only: beams, azimuth steps, lowest and highest elevation (deg) |
| `--realtime-factor` | 1.0 | Simulated seconds per wall-clock second |
| `--near M` | off | Log how near the robot passes each obstacle, when nearer than `M` (m): one `Near at t=...` line a pass, with the smallest distance, the robot's part, the place, the speed and the turn rate (`clearance.py`). Without it, contacts only |
| `--no-viewer`, `--viewer-port` | off, 8080 | Web viewer |
| `--record FILE` | off | Write an MP4 from the viewer's follow camera, with lidar returns as dots (needs `ffmpeg`) |

The viewer and the recording also show the planner's paths, which the bridge
forwards from ROS:

| Colour | Path | Source |
| --- | --- | --- |
| Red line | the path the robot follows now | CMU: `/path`; EGO: `optimal_list` (the trajectory's control points) |
| Green dots | the paths the planner chose from | CMU only: `/free_paths`, one dot per 0.08 m cell |
| Yellow line | the route the waypoints are taken from | CMU only: the waypoint router's `/cmu_route` |
| Pink spheres | the mission's waypoints, where the robot's body has to get to | `exploration_manager`'s waypoint markers |

For a ground robot the paths are drawn on the ground under it. The browser shows
only what is in the model, so they are drawn with a fixed set of marker
bodies (60 pieces per line, 400 dots, 40 waypoints; a longer line is drawn
dashed, more dots are thinned out). The markers are only in the model when
the viewer or
`--record` is on: they add 0.1 to 0.2 ms to a physics step (i7-12700H).
The lidar scans a copy of the scene without them.

The web viewer listens on all network interfaces (a MuJoCo Studio default
that cannot be changed yet); do not expose the port on untrusted networks.

## Lite3 quadruped

DeepRobotics' Lite3 walks with DeepRobotics' own velocity policy:

```bash
./scripts/setup_mujoco_env.sh --lite3     # onnxruntime + model + policy
./scripts/fetch_cmu_paths.sh              # the CMU planner's paths
roslaunch star_nav_bringup exploration_lite3.launch use_rviz:=true
rostest star_nav_bringup lite3_smoke.test                  # house, lidar
rostest star_nav_bringup lite3_smoke.test world:=forest
```

It walks with CMU's local planner on the lidar's scans, in the house (ramp,
stairs, furniture) and in the forest; there is no depth-camera mode for the
walking robots ([docs/QUADRUPED.md](../docs/QUADRUPED.md)).

- Model and policy are downloaded at pinned commits into
  `~/.cache/star_nav/lite3` (`STAR_NAV_LITE3_DIR` to change), not committed:
  MJCF and meshes from
  [deep_robotics_model](https://github.com/DeepRoboticsLab/deep_robotics_model),
  `policy.onnx` from
  [Lite3_rl_deploy](https://github.com/DeepRoboticsLab/Lite3_rl_deploy) (both
  BSD-3-Clause; the policy is checked by SHA-256).
- Walking: the policy runs at 83 Hz on body angular velocity, gravity
  direction, the velocity command, joint positions and velocities and its
  last action, as upstream's ONNX runner; joint PD (kp 30, kd 1, 30 N m) at
  every 2 ms physics step. Measured on flat ground: forward 0.5 → 0.49 m/s,
  sideways 0.3 → 0.24 m/s, turn 0.5 → 0.45 rad/s.
- Steering: the planner's body-frame velocity (`vel` message) goes to the
  policy within `tracking.Holonomic`'s limits (0.8 m/s, 0.8 rad/s); without
  one for 0.5 s the robot stands. Given position setpoints instead,
  `tracking.Holonomic` turns them into that command (setpoint velocity plus
  1.5/s × position error, turning towards the setpoint's yaw); no planner
  sends a walking robot setpoints now.
- Sensors: the depth camera at the front of the torso, the lidar 10 cm above
  the torso centre, seeing −30° … 52° (about what a Mid-360 tilted forward
  sees ahead). Neither sees the robot's own legs
  (geom group 3).
- Terrain: the CMU planner's terrain analysis measures each lidar return's
  height above the ground near it. Returns more than 0.15 m up are
  obstacles (walls, legs, boxes, the platform's edge); ramps and 7 cm steps
  are ground, and returns more than 0.55 m up (table tops) are overhead.
- What the policy can walk (measured, closed loop at 0.25–0.6 m/s): a 12°
  ramp, 7 cm steps up and down; 8 cm steps sometimes stall it, 10 cm steps
  make it fall. It is a blind flat-ground policy, so `house.py` uses 7 cm
  steps.
- Contacts with the floor, and lower legs or feet on ramps and steps
  (`walk/...` geoms), do not count; anything else does.
- The planner walks it at up to 0.6 m/s.

The house (`--world house`, 11 x 11 m) fits the default 9 m lawnmower
mission: a furnished room with a table to walk under, and a corridor on one
row with a ramp up to a 0.21 m platform and three steps down.

### Generated houses

`--world rooms --seed N` builds a house from the seed instead: 2 to 4 rooms
with doors between them, furniture by kind of room, and a corridor with a
ramp, a platform and 7 cm steps that the robot can also walk round. A seed
names one house for every robot; only the walls' height follows the robot.

```bash
.venv/bin/python -m star_nav_mujoco --robot lite3 --world rooms --seed 7
.venv/bin/python -m star_nav_mujoco.rooms --seed 7 --ascii      # draw it, no simulator
.venv/bin/python -m star_nav_mujoco.rooms --seeds 1-200         # generate and check a range
```

Each house is checked before it is used: on a grid made from its geoms, a
disc of the robot's clearance (0.45 m) starting at the robot's start must
reach every free cell, every room and every door without using the
corridor. `python -m star_nav_mujoco.rooms` prints the house and the check
as one line of JSON (`--full`: every footprint). They are for frontier
exploration (`explore:=frontier`); the waypoint mission's rows would cross
their walls. How to use and change them:
[skills/room-worlds](../skills/room-worlds/SKILL.md).

## T1 humanoid

Booster Robotics' T1 (1.2 m, 12 actuated leg joints) walks with Booster
Robotics' own velocity policy, through the same house and planner:

```bash
./scripts/setup_mujoco_env.sh --t1        # model + policy (no extra Python packages)
./scripts/fetch_cmu_paths.sh              # the CMU planner's paths
roslaunch star_nav_bringup exploration_t1.launch use_rviz:=true
rostest star_nav_bringup t1_smoke.test                     # house, lidar
rostest star_nav_bringup t1_smoke.test world:=forest
```

- Model and policy are downloaded at a pinned commit of
  [booster_gym](https://github.com/BoosterRobotics/booster_gym) (Apache-2.0)
  into `~/.cache/star_nav/t1` (`STAR_NAV_T1_DIR` to change), not committed:
  `T1_locomotion.xml` with its meshes, and the trained actor `T1.pt`
  (checked by SHA-256). `T1.pt` is a TorchScript MLP; `robots/t1.py` reads its
  weights from the archive's raw tensor files (no unpickling, no PyTorch) and
  runs it in NumPy.
- Walking: the policy runs at 50 Hz on gravity direction, body angular
  velocity, the velocity command, a 1.5 Hz gait clock (stopped on a zero
  command, so it stands), leg joint positions and velocities and its last
  action, as upstream's `play_mujoco.py`; joint PD (hips and knees kp 200,
  kd 5; ankles 50, 1) at every 2 ms physics step. Measured on flat ground:
  forward 0.5 → 0.42 m/s, sideways 0.3 → 0.26 m/s, turn 0.5 → 0.51 rad/s.
- Steering: as the Lite3. Sensors: the depth camera in the face
  (1.07 m), the lidar on top of the head (1.2 m, −50° … 30°); neither sees
  the robot (its meshes are in group 2, its collision geoms in group 3).
- The planner walks it at up to 0.5 m/s. The terrain analysis counts
  returns up to 1.25 m above the ground, so the table it cannot walk under
  is an obstacle.
- What the policy can walk (measured): the 12° ramp and the 7 cm steps
  down; climbing the 7 cm steps fails most of the time (it was trained on
  terrain with ~2 cm steps). The mission goes up the ramp and down the steps.
- In the house, its walls are 1.6 m high instead of 1 m.

## AS2 quadruped with an arm

Unitree's AS2 with AgileX's PiPER arm on its back. One policy, Light Origins'
whole-body controller, moves the 12 leg joints and the 6 arm joints:

```bash
./scripts/setup_mujoco_env.sh --as2       # onnxruntime + model + policy
./scripts/fetch_cmu_paths.sh              # the CMU planner's paths
roslaunch star_nav_bringup exploration_as2.launch use_rviz:=true
rostest star_nav_bringup as2_smoke.test                    # house, lidar
```

- Model and policy are downloaded at a pinned commit of
  [lightmanip-deploy](https://github.com/lightorigins/lightmanip-deploy) into
  `~/.cache/star_nav/as2` (`STAR_NAV_AS2_DIR` to change), not committed: the
  MJCF and `as2_policy.onnx` (Apache-2.0, checked by SHA-256), Unitree's
  meshes (BSD-3-Clause) and AgileX's (MIT).
- Walking: the policy follows the path of the hand over the next 0.4 s, not a
  velocity. `Carrot` in `carrot.py` moves a point on the floor at the
  velocity command and carries the hand ahead of it; the body follows. Policy
  at 50 Hz, physics at 1 ms, as upstream.
- The hand is carried closed. Nothing commands the arm or the gripper yet.
- Sensors: the depth camera at the front of the trunk, the lidar on the back,
  22 cm above the trunk's centre, −30° … 52°. Neither sees the robot, so the
  arm does not hide what is behind it, as it would on a real one.

Measurements and limits:
[docs/QUADRUPED.md](../docs/QUADRUPED.md#the-as2-with-an-arm).

## G1 humanoid with grippers

Unitree's G1 (29 joints) with two Dex1-1 grippers. Unitree's policy walks it;
Light Origins' whole-body controller, which follows the path of both palms,
does the work with the hands.

```bash
./scripts/setup_mujoco_env.sh --g1       # onnxruntime + model + policy
cd mujoco_sim
.venv/bin/python -m star_nav_mujoco.fetch --seeds 0-9              # the demo, no ROS
.venv/bin/python -m star_nav_mujoco.fetch --seeds 0 --record g1.mp4  # needs ffmpeg
```

The files (53 MB) go to `~/.cache/star_nav/g1` (`STAR_NAV_G1_DIR` to change),
not committed. `star_nav_mujoco/fetch.py` is the demo: the G1 takes a bottle
from one table and puts it on another; each seed is another layout, and
`--error 10` adds a random error of 10 mm (1 sigma) to the bottle's place.
In the simulator (`--robot g1`) it walks on a velocity as the others do.
With `--task fetch --seed N` two tables and a bottle stand in the house
(`tabletop.py`), for the mission that walks between them with the planner.
How it works, results and limits:
[docs/HUMANOID.md](../docs/HUMANOID.md#the-g1-with-grippers).

## Model

- World: pillars and tilted rings drawn from the same distributions as
  `map_generator/random_forest`, deterministic per seed, with the spawn point
  kept clear.
- Quadrotor: 1 kg, X configuration, four thrust actuators with a 20 ms
  first-order motor lag, yaw from rotor drag torque, linear body drag.
- Controller: geometric SE(3) tracking (Lee et al., 2010) of the planner's
  position, velocity, acceleration and yaw, with tilt limit and anti-windup.
  If commands stop for 0.5 s the quadrotor holds the last position.
- Depth camera: 640x480, fx = fy = 387.2, principal point at the image centre,
  mounted 0.14 m ahead of the centre, looking along body x. Depth is published
  in millimetres (16UC1, 0 = no return beyond 10 m).
- Lidar (`--sensor lidar`): 32 beams over −22.5° … +22.5°, 1024 columns,
  10 Hz, 0.3–10 m, mounted 6 cm above the body centre. Each revolution is
  cast at one instant with `mj_multiRay` in parallel threads; points are sent
  in the sensor frame with the sensor pose. With `--lidar-model mid360` the
  beams follow Livox's Mid-360 table instead (elevations −7.2° … 52.2°,
  20,000 beams per 10 Hz scan, each scan the next part of the 4 s table, so
  successive scans differ) and the range is 0.1–40 m; there is no motion
  distortion. A lidar model is one class in `lidar_models.py` (beam
  directions, beams per scan, range); where the sensor sits is the robot's
  `lidar_mount` and `lidar_pitch`. Sensors ignore visual-only
  markers (geom group 2), such as a robot's visual meshes.
- Unlike the kinematic simulator, both sensors also see the ground, so the
  planner's occupancy map contains the floor (below 0.35 m with inflation,
  well under the 1 m flight altitude), as it would with a real sensor. RViz
  hides map voxels below 0.35 m (`visualization_min_height`) so obstacles stay
  visible.
- Textures (`textures.py`): wooden floor, plaster walls, wood, fabric,
  concrete, grass and bark, generated with NumPy when the model is built.
  They are for show: sensors measure geometry, and the house floor is a
  visual-only geom. The Lite3's meshes, one flat grey upstream, get a dark
  shell, bare motor housings and rubber feet (`lite3.APPEARANCE`).
- Contacts: the number of physics steps in which the quadrotor touched
  anything, published by the bridge on `/mujoco/contacts`. The simulator log
  names the geoms and the position of each new contact.
- The quadrotor is 0.19 m from centre to prop tip, so
  `exploration_mujoco.launch` sets the planner's obstacle inflation to 0.2 m
  (`obstacles_inflation`) instead of the 0.1 m point-mass default used with the
  kinematic simulator, which has no collisions.

## Protocol

Two-frame ZeroMQ messages (`topic`, little-endian payload); layouts are in
[`star_nav_mujoco/protocol.py`](star_nav_mujoco/protocol.py) and mirrored in
[`mujoco_bridge/src/protocol.h`](../mujoco_bridge/src/protocol.h).

| Topic | Direction | Rate | Content |
| --- | --- | --- | --- |
| `state` | sim → bridge | 200 Hz | time, pose, velocity, angular rate, contacts |
| `depth` | sim → bridge | 30 Hz | time, optical-frame pose, intrinsics, uint16 mm image |
| `lidar` | sim → bridge | 10 Hz | time, sensor pose, float32 x y z per return (sensor frame) |
| `image` | sim → bridge | `--camera-rate` (0: none) | time, uint8 RGB image of the depth camera's view |
| `world` | sim → bridge | 1 Hz | obstacle primitives (RViz cloud, exact markers for tests) |
| `cmd` | bridge → sim | as published | position, velocity, acceleration, yaw, yaw rate |
| `vel` | bridge → sim | as published | body-frame velocity: forward, sideways, turn rate (ground robots; replaces `cmd` once received) |
| `hands` | sim → bridge | 50 Hz, a robot with hands | where the fingertips are (world), how far the fingers are apart, by the hand's name |
| `object` | sim → bridge | 50 Hz, with `--task` | name and pose of the bottle and of each table |
| `reach` | bridge → sim | as published | where hands are to be, in the world's or the body's frame, and in how many seconds |
| `grip` | bridge → sim | as published | how far the fingers are to be apart |
| `draw` | bridge → sim | as published | a path of the planner's to show: layer (plan, route, candidates, waypoints), float32 x y z per point (world frame) |

## Performance

Measured on a laptop (i7-12700H, RTX 3050) for the default 150-obstacle world:

| Item | EGL (GPU) | OSMesa (software) |
| --- | --- | --- |
| Physics + controller step | ~80 µs | ~80 µs |
| Depth frame 640x480 | ~6 ms | ~17 ms |
| Real-time factor at 500 Hz / 30 Hz | 1.00 | 1.00 |

The GL backend is chosen automatically (EGL if available, else OSMesa);
override with `MUJOCO_GL=egl|osmesa|glfw`.

## Tests

```bash
cd mujoco_sim && .venv/bin/python -m pytest
```

They cover world generation (the forest, and the generated houses with their
check), the wire protocol, hover, step response,
trajectory tracking, command timeout, collision detection and the depth
camera geometry (pixels back-projected through the published pose and
intrinsics must land on the ground plane and on the pillar surface).
