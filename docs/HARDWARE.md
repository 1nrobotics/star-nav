# Hardware Guide

`main` contains no sensor-specific hardware code. Real-flight integrations live
on dedicated branches:

| Branch | Hardware | Contents |
| --- | --- | --- |
| `hardware/vk180` | VK180 vision module + PX4 (Jetson or x86 onboard computer) | `vk180-ros` bridge, `px4ctrl` (the PX4 controller) with `utils/uav_utils` and `utils/cmake_utils`, real-flight launch files, Jetson Docker image and onboard setup scripts |
| `hardware/zsibot` | Zhishen (智身, `zsibot`) L1 quadruped, with a lidar SLAM of its own (Mid-360) | `star_nav_zsibot`: the driver from `/cmd_vel` to the dog through Zhishen's L1 SDK, its calibration, launch files with the lite planner ([star_nav_zsibot/README.md](../star_nav_zsibot/README.md)). **Not run on a robot yet**: tested against a stand-in for the dog |

Hardware branches depend on vendor SDKs that are not part of the
open-source release: proprietary ones, or, for `hardware/zsibot`, an MIT
SDK that comes as a prebuilt library without source and is downloaded by a
script.

The Lite3 quadruped and the T1 humanoid are simulation-only so far: there is
no hardware branch for them yet ([QUADRUPED.md](QUADRUPED.md) and
[HUMANOID.md](HUMANOID.md) list what a real robot still needs, such as
odometry in place of the simulator's ground truth).

## A walking or wheeled robot

For a robot on the floor, `main` has the part that needs no vendor code: the
lite planner ([planner/lite/README.md](../planner/lite/README.md)). It runs
under ROS 1 and ROS 2, takes `nav_msgs/Odometry` and
`sensor_msgs/PointCloud2` in one frame (what a lidar SLAM such as FAST-LIO
publishes) and gives a body-frame velocity on `/cmd_vel`. It has run in
simulation only.

A hardware branch for such a robot adds the two things that are the robot's
own, and nothing of the planner:

- the lidar's driver and the SLAM that gives the odometry and the scans;
- a driver from `/cmd_vel` to the robot's motion interface (the vendor's
  SDK), with the robot's stand-up, stop and emergency-stop commands, and a
  stop when `/cmd_vel` ends.

The robot's sizes and limits go into a profile, a copy of
`planner/lite/config/example.yaml`.

`hardware/zsibot` is the first such branch, and has the second of the two:
the driver. It brings no SLAM. Its package depends on the lite planner's
(`star_nav_lite`) and on nothing else of this repository, and its SDK links
on Ubuntu 22.04 or later only, so on the robot it runs under ROS 2.

## What a hardware branch adds to `main`

- `px4ctrl`: PX4 attitude/thrust controller over MAVROS. It consumes
  `quadrotor_msgs/PositionCommand` on `/drone_<id>_planning/pos_cmd` and
  odometry on `/mavros/local_position/odom`. No simulation on `main` runs
  it, so it lives on the hardware branches, with the two packages only it
  needs (`utils/uav_utils`, `utils/cmake_utils`).
- The planner expects odometry and a forward depth image
  (`sensor_msgs/Image`, 16UC1 in millimetres); any sensor that provides these
  can be integrated the same way the VK180 branch does.

## Working on a hardware branch

Keep hardware-only changes on the hardware branch and send generic planner or
simulation fixes to `main` first.

When you merge `main` into a hardware branch, keep what `main` removed and
the hardware branch still uses: `px4ctrl/`, `utils/uav_utils/`,
`utils/cmake_utils/`, and the Docker setup (`Dockerfile`, `.dockerignore`,
`docker/`; `main` has none at present). Git takes a removal into the merge
unless you restore the files before you commit it:

```bash
git merge --no-commit main
git checkout HEAD -- px4ctrl utils/uav_utils utils/cmake_utils Dockerfile .dockerignore docker
git commit
```
