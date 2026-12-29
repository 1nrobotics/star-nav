# Planning on a SLAM's Odometry

A ground robot's planner (`cmu` or `lite`) can run without the simulator, on
odometry and scans from a lidar SLAM. This page has what the SLAM must give,
how to start it, and what was measured with
[Star SLAM](https://github.com/1nrobotics/star-slam) on recordings of a
walking robot. **It has not driven a robot yet**, neither a real one nor the
simulated ones: a recording's robot goes where it went, whatever the planner
commands. Written December 2026.

## What the planner needs

| | Default topic | Type | |
|---|---|---|---|
| in | `/star_slam/local_odometry` | `nav_msgs/Odometry` | The pose of the robot's **body**, z up, the floor at the start near z = 0. It must not jump: a correction from a closed loop belongs elsewhere. The twist is not used |
| in | `/star_slam/local_cloud` | `sensor_msgs/PointCloud2` | The scans, in the odometry's frame |
| in | `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | The goal, in the same frame |
| out | `/cmd_vel` | `geometry_msgs/TwistStamped` | Velocity in the body frame; what moves the robot by it is the robot's own ([HARDWARE.md](HARDWARE.md#a-walking-or-wheeled-robot)) |

Nothing here depends on Star SLAM: another SLAM is another `odom:=`,
`cloud:=` and `frame:=`. Its odometry is often the lidar's or the IMU's pose
in a frame that is tilted as the robot stood; that has to become the body's
in a level one first.

**When the SLAM fails, it has to stop publishing.** Without new odometry for
`odom_timeout` (0.5 s) both planners send zero. Before December 2026 the
`cmu` backend had no such check: its path follower went on with its last
speed. A SLAM that goes on with a wrong pose is not noticed here.

## Start

```bash
roslaunch star_nav_bringup navigation_ground.launch
```

| Argument | Default | |
|---|---|---|
| `odom`, `cloud`, `frame` | Star SLAM's | See above |
| `planner` | `auto` (`cmu`) | Or `lite` |
| `map_size_x`, `map_size_y`, `map_center_x`, `map_center_y` | 50, 50, 0, 0 | The map does not grow: the robot and its goals must stay inside |
| `robot_length`, `robot_width`, `robot_height`, `robot_radius`, `turn_room`, `max_step`, `max_vel`, `min_vel` | the Lite3's | Set them for another robot |
| `odom_timeout` | 0.5 | Seconds |
| `goal_ahead`, `goal_period` | 0 (off), 1.0 | Keeps the goal this many metres ahead of the robot, a new one every period |
| `check_file` | none | Records what the planner does, and prints a summary at the end |
| `use_rviz` | `false` | |

`goal_ahead` is for recordings. On a robot that follows the commands it
walks on until something is in the way.

### On a recording

All nodes must run on the recording's clock, set before they start:

```bash
roscore &
rosparam set /use_sim_time true
roslaunch --wait star_nav_bringup navigation_ground.launch \
    goal_ahead:=3.0 check_file:=/tmp/check.npz map_center_x:=11 map_center_y:=12
```

Then the SLAM, in another terminal. With Star SLAM, in its repository:

```bash
star run star --bag <recording>.bag --local-config configs/tudorun/local_output.yaml --host-ros
```

Ctrl-C on the launch prints the summary;
`python3 star_nav_bringup/scripts/replay_check.py /tmp/check.npz` prints it
again. A clock that has stopped stops the planners' timers too, so the end of
a recording says nothing about `odom_timeout`.

## Measured

TudoRun: a Unitree Go2 with a Mid-360, indoors, walking 0.6 to 1.4 m/s (08:
up to 3 m/s). Star SLAM at the recording's speed, the goal 3 m ahead every
second, the planner with the Lite3's sizes and its 0.6 m/s. ROS 1, one run
each, 2026-12-28.

| Recording | Planner | Walking / turning on the spot / standing (%) | Longest stand | Followed way through an obstacle | The way the robot went, taken for blocked |
|---|---|---|---|---|---|
| 01, 48 s | `cmu` | 77.3 / 21.9 / 0.8 | 0.02 s | 0 of 471 | 0 of 76 |
| | `lite` | 63.8 / 35.9 / 0.3 | 0.10 s | 0 of 85 | 9.5 % of 42 |
| 04, 208 s | `cmu` | 84.3 / 15.4 / 0.3 | 0.10 s | 1 of 414 | 5.5 % of 361 |
| | `lite` | 65.6 / 32.7 / 1.6 | 0.35 s | 1 of 336 | **37 %** of 200 |
| 08, 193 s | `cmu` | 86.5 / 13.3 / 0.2 | 0.02 s | 0 of 481 | 7.5 % of 346 |

- The followed way is the local planner's path (`cmu`) or the route (`lite`).
  An obstacle is a cell with points 0.15 to 0.55 m above the floor in three
  scans of the last 2 s. These are the same scans the planner has: an
  obstacle that is missing in them is not found.
- The last column is false obstacles: the robot did go there.
- The robot turns on the spot often because the goal moves with the heading
  of a robot that does not follow the commands. In a closed loop this will
  differ.
- The odometry came every 0.1 s (0.17 s at most), up to 92 ms after its
  scan's end, and was up to 0.18 s old when a command was sent: 11 cm at
  0.6 m/s.

**Stopping.** On 08 Star SLAM found its odometry failed (a gap in the IMU's
data) and stopped publishing: `/cmd_vel` was zero 0.49 s after the last
odometry. With odometry and scans cut off in mid-walk and the clock running
on, three runs each: 0.48 to 0.49 s with `cmu`, 0.45 s with `lite`.

**Use `cmu` indoors for now.** The recordings showed three faults of `lite`:

- The ceiling became an obstacle wherever the floor under it was not seen: on
  01 95 % of the robot's way was blocked. Repaired: returns more than
  `max_above` (1 m) above the body are left out. The simulated house has no
  ceiling, so no test had shown it.
- It stopped at every new goal until the route was there: 24 % of the time on
  01. Repaired: it walks on along the old route.
- **Not repaired:** on 04 the floor's height near the robot changes by up to
  0.26 m along the way, and `lite` takes a ledge of more than `max_step`
  (0.09 m) for an obstacle and never forgets one. Whether the floor or the
  odometry's height does this is not known. Computed again from the same
  scans, a `max_step` of 0.15 m and `forget` of 5 s bring the blocked share
  from 39 % (as computed there) to 14 %. The defaults were not changed for
  this: a higher `max_step` also lets it onto steps the robot cannot climb.

`frontier_map.py` judges obstacles much as `lite` did and probably takes a
ceiling for obstacles too. Not measured, not changed.

## Limits

- Recordings only: whether 10 Hz odometry is enough to follow a path has to
  be measured in a closed loop, in the simulator first.
- The odometry drifts, and the goal is in its frame. A goal at a place on a
  map has to be converted by whoever sends it.
- `navigation_ground.launch` is loaded under ROS 2 by the `launch-ros2` test;
  it was not run on a recording there.
