# star_nav_zsibot: Zhishen's dog, walked by Star Nav

A driver from `/cmd_vel` to a Zhishen (智身, `zsibot`) quadruped, through the
vendor's SDK. With the lite planner ([planner/lite](../planner/lite/README.md))
it makes the dog walk to a goal:

```
Mid-360 + lidar SLAM ──► odometry, scans ──► lite planner ──► /cmd_vel
                                                                  │
                    the dog ◄── UDP ◄── zsibot_link (SDK) ◄── zsibot_driver
```

- Robot type: `legged`. This package is on the branch `hardware/zsibot`
  only ([docs/HARDWARE.md](../docs/HARDWARE.md)); `main` has no vendor code.
- The SDK is Zhishen's **L1 SDK** ([zsibot/genisom_L1_sdk](https://github.com/zsibot/genisom_L1_sdk),
  MIT, headers and a prebuilt library, no source). It is downloaded by a
  script and is not in this repository.
- Original code here: MIT ([LICENSE](LICENSE)).

> **It has never run on a robot.** Everything below was tested against a
> stand-in for the robot (`test/fake_dog.py`) that speaks the SDK's protocol
> as far as it could be read off the SDK. What a real dog does with the
> SDK's packets is not known here. Go through
> [the first time on the robot](#the-first-time-on-the-robot) before you
> trust any of it.

## What the SDK gives, and what follows

Measured with the SDK of 2026-06-22 (commit `f7ccbf3`), the library running
against the fake dog:

| The SDK | So the driver |
|---|---|
| has no velocity command: it moves the robot with the remote's sticks, each −1 to 1 (`SetRemote`) | needs the speed a full stick gives, **measured on your robot** (`zsibot_calibrate.py`), and does not move the robot without it |
| does not say what speed a stick gives; it depends on the speed level | asks for one speed level and walks only at that one |
| is a static library that cannot go into a shared one | runs it as a program of its own, `zsibot_link`, which also stops the robot when the driver hangs or dies |
| does not link on Ubuntu 20.04 (it needs a newer C++ library); it links on 22.04 | runs where Ubuntu 22.04 or later is: in practice under **ROS 2** (Humble or later). The driver's Python is the same under ROS 1, but ROS 1 Noetic is Ubuntu 20.04 |
| sends sticks, and every command but the two for the control, only while the robot says that the SDK has the control. **The emergency stop too** | cannot stop a robot that a person drives with the remote. The driver's `estop` works while the driver has the control; otherwise the remote is the stop |
| waits in its constructor until the robot has said its model | says `no_robot` until then, and still ends on Ctrl-C |
| says "not connected" after 5 s without a word from the robot | sends zero sticks at once when the state says so; until then it does not know |

Zhishen has a second SDK, [zsibot/genisom_robot_sdk](https://github.com/zsibot/genisom_robot_sdk),
for its M1 and L2 robots, with a velocity command (`MoveVelocity`). For such
a robot that one is the SDK to use; this package does not. Which model your
dog is: the SDK's `GetModel()`, shown in the driver's status line (`XG` with
feet, `XGW`/`XGWHSPD` with wheels).

## The rules the driver keeps

- It asks for the control (the SDK's control right) and sends sticks only
  once the robot says that the SDK has it.
- When a person takes the remote, the robot gives the control to them and
  the driver does **not** ask for it again by itself: the order `go` does.
- Sticks other than 0 only while the robot stands in a mode it walks in, at
  the speed level the calibration is for, and with a velocity command not
  older than `cmd_timeout` (0.3 s).
- No stick further than `max_stick` (0.5). A velocity beyond that walks the
  same curve, slower. `zsibot_link` holds the same limit by itself.
- `zsibot_link` sets the sticks to 0 when the driver gives it none for
  `hold` (0.3 s), when the driver is gone (killed too), and on Ctrl-C,
  SIGTERM and SIGHUP. A line it cannot read is a stop.
- Only eleven of the SDK's commands can be asked for through `zsibot_link`:
  stop, stand, sit, move mode, balance stand, lock, the three speed levels
  and the two for the control. The stunts (jumps, flips) cannot.
- At its end the driver sets the sticks to 0 and gives the control back to
  the remote.
- The driver's timeouts run on the computer's clock, not on ROS time.

## Build

On the robot's computer (Ubuntu 22.04 or later, ROS 2), in a colcon
workspace with the two packages:

```bash
git clone -b hardware/zsibot https://github.com/1nrobotics/star-nav.git
mkdir -p ~/nav_ws/src
cp -r star-nav/planner/lite ~/nav_ws/src/star_nav_lite
cp -r star-nav/star_nav_zsibot ~/nav_ws/src/star_nav_zsibot
~/nav_ws/src/star_nav_zsibot/scripts/fetch_zsibot_sdk.sh   # the SDK, to ~/.cache/star_nav/zsibot_sdk
cd ~/nav_ws && colcon build && source install/setup.bash
```

`fetch_zsibot_sdk.sh` takes the SDK from the vendor's repository at a pinned
commit and checks its two libraries (x86_64, aarch64) against known
checksums. Without the SDK, or where it does not link, the package still
builds, with a warning and without `zsibot_link`; the driver's node then
ends at once and says why.

## The first time on the robot

Nothing here has been on a robot, so the first run is a test of the driver,
not of the navigation. In this order, and with the remote in a hand the
whole time (it is the only stop that works when the driver does not have
the control):

1. **The vendor's example first.** Build `example/sdk_control.cpp` of the
   SDK and drive the dog with its keys. Note: whether the dog walks right
   after standing up or needs the move mode first (`move_mode`); what it
   does when the keys stop; what it does when the program is killed while
   it walks; how it leaves an emergency stop.
2. **The driver without motion.** Start it with nothing set:
   `ros2 launch star_nav_zsibot zsibot_nav.launch.py planner:=false`. It
   takes the control and says `not_calibrated` or `not_standing`; it cannot
   move the robot. Read `/zsibot_driver/status`: the model, the mode, the
   speed level, the battery. Take the remote: the state must become
   `lost_control`. Ctrl-C: the control must be back with the remote.
3. **The stop.** With the dog on a stand, or on open floor at the slow
   level: `stand`, then `estop`, and see what the dog does (the SDK's
   emergency stop may let it drop). Then `go`.
4. **Calibrate** (below), at the slow level, with two metres free around
   the dog.
5. **Kill the driver while the dog walks slowly** (`kill -9` of
   `zsibot_driver_node.py`): the dog must stop within half a second. Then
   pull the network cable, or switch the computer's Wi-Fi off, while it
   walks: what the dog does then is its own affair, and you need to know it.
6. **A velocity by hand**, small, before any planner:
   `ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.15}}}"`.
7. Only then the planner, with a goal a metre ahead, at the slow level.

## Calibrate

```bash
ros2 run star_nav_zsibot zsibot_calibrate.py --stand     # the driver stopped
```

**The robot walks**: about a metre forward and back, to each side and back,
and it turns, each several times. It asks before it moves. It pushes each
stick both ways at two values (0.15 and 0.3), reads the robot's own
velocity, and prints the lines for the profile (these numbers are the fake
dog's, not a robot's):

```yaml
speed_level: slow
full_forward: 0.800   # m/s at a full stick
full_sideways: 0.400
full_turn: 1.200      # rad/s
```

Compare the distance it prints with the floor: the result is only as good
as the robot's own velocity. If it says that the speed is not in proportion
to the stick (a dead zone, a walk that does not follow small sticks), the
driver's straight line from velocity to stick is wrong for your robot, and
slow commands will not be followed: set the planner's `min_vel` to a speed
the dog does walk at.

## Run

Copy [config/zsibot.yaml](config/zsibot.yaml) (every setting, with its
default and what it means), put the calibration's lines in, and copy
[config/zsl1_lite.yaml](config/zsl1_lite.yaml), the planner's profile, and
put the dog's measured sizes in (the ones there are estimates from the
vendor's URDF).

```bash
ros2 launch star_nav_zsibot zsibot_nav.launch.py \
    driver_profile:=/path/to/zsibot.yaml profile:=/path/to/zsl1_lite.yaml \
    odom:=/Odometry cloud:=/cloud_registered frame:=camera_init
ros2 topic pub --once /zsibot_driver/command std_msgs/msg/String "{data: stand}"
ros2 run star_nav_lite lite_goto.py 1 0 --ros-args -r odom:=/Odometry -r goal:=/move_base_simple/goal
```

The defaults of `odom`, `cloud` and `frame` are FAST-LIO's. The lidar's
driver and the SLAM are not in this package: start them first.

`zsibot_nav.launch` is the same for ROS 1. On Ubuntu 20.04, where ROS 1
Noetic is, the package builds without `zsibot_link` (the SDK does not link
there) and the driver's node ends at once, saying so: of use for reading
the code and for `test_driver.py`, not for a robot.

| | Topic | Type | |
|---|---|---|---|
| in | `/cmd_vel` | `geometry_msgs/TwistStamped` (`Twist` with `cmd_stamped: false`) | m/s forward and to the left, rad/s, the robot's own frame |
| in | `~command` | `std_msgs/String` | `go`, `release`, `estop`, `stand`, `sit`, `hold`, `lock`, `move_mode` |
| out | `~state` | `std_msgs/String`, latched | one word, below |
| out | `~status` | `std_msgs/String` | the state, who has the control, the mode, the level, the model, the battery, the faults; a line a second |
| out | `~odom` | `nav_msgs/Odometry` | the robot's own odometry (legs and IMU), with `publish_odom: true`; for looking at |

| State | The driver |
|---|---|
| `no_link` | has no `zsibot_link` any more (it ended), or one that says nothing |
| `no_robot` | hears nothing from the robot |
| `waiting` | does not have the control and does not ask (`take_control: false`, or after `release`): `go` |
| `asking` | has asked for the control |
| `refused` | asked for `ask_timeout` and did not get it: `go` asks again |
| `lost_control` | had the control and the robot gave it to someone else: `go` asks again |
| `estop` | was told `estop`: `go` ends it |
| `standing_up`, `setting_speed`, `entering_move_mode` | waits for the robot to do so |
| `not_standing` | has the control of a robot that does not stand: `stand` |
| `not_calibrated` | has no `full_*` speeds: it does not move the robot |
| `ready` | would walk, and has no velocity command |
| `moving` | sends sticks |

## Tests

None of them talks to a robot; the fake dog is at 127.0.0.1 on ports of its
own.

```bash
python3 -B star_nav_zsibot/test/test_driver.py    # the driver's rules: no ROS, no SDK
python3 -B star_nav_zsibot/test/test_link.py      # with zsibot_link (the SDK) and the fake dog over UDP
star_nav_zsibot/test/ros2_zsibot.sh               # build, both of the above, the node under ROS 2
star_nav_zsibot/test/ros2_zsibot.sh --mission     # and a mission in MuJoCo through the SDK
```

In `scripts/run_local_tests.sh` these are the steps `zsibot-unit`,
`zsibot-ros2` and `lite3-zsibot-ros2` ([docs/TESTING.md](../docs/TESTING.md)).
The last one walks the simulated Lite3 through the house, 12 waypoints, with
the fake dog as the Lite3's motion controller: planner → `/cmd_vel` → driver
→ `zsibot_link` (the vendor's library) → UDP → fake dog → simulator. It
shows that the chain carries a mission; the robot in it is the Lite3, not
Zhishen's dog.

What the fake dog guesses, and a real dog may do otherwise: that it walks
in the mode `stand_up` without the move mode; that it keeps walking on the
last sticks for ever; that it leaves an emergency stop on `stand`; that its
speed is in proportion to the stick; the speeds themselves.

## Not known, not done

What is left to do, in order: [TODO.md](TODO.md).

- Anything about the real dog's behaviour (the list above).
- The dog's model, and the Ubuntu and ROS versions of its computer.
- The dog's box, step height and slowest walk (`config/zsl1_lite.yaml` says
  which numbers are estimates).
- The lidar SLAM (Mid-360 with FAST-LIO or the like) is not part of this
  package, and the planner has only run on the simulator's ground-truth
  odometry.
- The SDK's low-level interface (joint commands) is not used.
