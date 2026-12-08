# To do: Zhishen's dog

What is left between this branch and a dog that walks to a goal. The
driver has never run on a robot ([README](README.md)); the order below is
the order to do it in. Tick a line when it is done, and write what was
found where the line says.

## 1. Before the robot is switched on

- [ ] **Which dog it is.** The SDK's `GetModel()` (the driver's status line
      shows it), or the label: L1 with feet (`XG`), L1 with wheels (`XGW`,
      `XGWHSPD`), or an L2. For an L2 this package is the wrong one: its
      SDK is [zsibot/genisom_robot_sdk](https://github.com/zsibot/genisom_robot_sdk),
      which has a velocity command (`MoveVelocity`); the driver's rules
      (`driver.py`) stay, `zsibot_link` is written again for it.
- [ ] **The computer the driver runs on**: `lsb_release -a` and
      `echo $ROS_DISTRO` on the dog's own computer. The SDK needs Ubuntu
      22.04 or later. On an older one, the driver runs on a second computer
      on the dog's network (the dog is at 192.168.234.1).
- [ ] **Build on that computer.** `zsibot_link` has only been built on
      x86_64; the SDK's aarch64 library is fetched and checked, and has
      never been linked.
- [ ] **The Mid-360 and a lidar SLAM under ROS 2** (FAST-LIO2, Point-LIO or
      the like): not in this package. Needed from it: `nav_msgs/Odometry`
      and a `sensor_msgs/PointCloud2` in the same frame, and their names
      for `odom:=`, `cloud:=` and `frame:=`. Note how the lidar is mounted
      (height, tilt) and where the SLAM puts the ground: the planner takes
      the cloud as it comes, in the odometry's frame.
- [ ] **The dog's sizes** in a copy of `config/zsl1_lite.yaml`: length,
      width, the height with the lidar on its back, the step it climbs.
      The numbers there are estimates from the vendor's URDF.

## 2. The first time on the robot

The remote in a hand the whole time. Each step is in the README
([The first time on the robot](README.md#the-first-time-on-the-robot)).

- [ ] The vendor's `example/sdk_control.cpp` drives the dog. Written down:
      does it walk right after standing or need the move mode; what it does
      when the keys stop; when the program is killed; how it leaves an
      emergency stop.
- [ ] The driver with nothing set (`planner:=false`): it takes the control,
      the status line is right, the remote takes the control back
      (`lost_control`), Ctrl-C gives it back.
- [ ] `estop` with the dog on a stand: what the dog does, and `go` after it.
- [ ] `zsibot_calibrate.py --stand` at the slow level: `full_forward`,
      `full_sideways`, `full_turn` into a copy of `config/zsibot.yaml`.
      Whether the speed is in proportion to the stick, and the smallest
      stick the dog follows.
- [ ] `kill -9` of the driver while the dog walks slowly: it stops within
      half a second.
- [ ] The network cable pulled while it walks: what the dog does.
- [ ] A velocity by hand (`ros2 topic pub … /cmd_vel`), 0.15 m/s: the
      distance on the floor against the command.
- [ ] The planner, a goal a metre ahead, at the slow level. Then a goal
      behind an obstacle.

## 3. After the first run

- [ ] What the dog did goes into `test/fake_dog.py`, in place of the
      guesses (the README lists them), and into the tests that hold the
      driver to it.
- [ ] If the dog does not follow small sticks: the planner's `min_vel`, as
      for the Lite3.
- [ ] If the dog keeps walking when the sticks stop coming, or when the
      network is gone: this is a fault no code on this side can cover. Ask
      Zhishen for the robot's own timeout before any run without a person
      at the remote.
- [ ] The SDK sends no emergency stop while it does not have the control.
      Ask Zhishen whether that is meant; until then the remote is the stop.
- [ ] The results on the robot's page, [docs/QUADRUPED.md](../docs/QUADRUPED.md)
      ("A real quadruped: Zhishen's dog"), with the date, the number of
      runs and what failed.
- [ ] Speed levels above slow, each with a calibration of its own.

## 4. In the simulator, without the robot

- [ ] The lite planner has only run on the simulator's exact odometry. Run
      it on odometry with a lidar SLAM's noise and drift, or on the SLAM
      itself fed by the simulated Mid-360.
- [ ] A model of Zhishen's dog in MuJoCo (the vendor publishes a URDF) with
      a walking policy, in place of the Lite3 in `lite3-zsibot-ros2`.
- [ ] The dog's own odometry (`~odom`, legs and IMU) is published for
      looking at and used by nothing.
- [ ] Wheels (`XGW`): the fake dog and the planner's profile know feet only.

## 5. The repository

- [ ] This branch sits on `feature/nav-lite` (PR #77), which is not merged.
      After the merge: rebase on `main`.
- [ ] `docs/HARDWARE.md` on `main` has no row for `hardware/zsibot`; add it
      there (a line of text, no code).
- [ ] The step `console-lite3` is skipped on the computer these tests ran
      on (no gRPC there); it has not run with this branch. The branch
      changes nothing the console runs.
- [ ] ROS 2 Jazzy: the driver has run under Humble only.
