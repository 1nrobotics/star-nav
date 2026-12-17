# planner/

The planners, one folder each, and the mission code that gives them goals.
Which robot gets which planner, and what every planner takes and gives:
[docs/PLANNER_INTERFACE.md](../docs/PLANNER_INTERFACE.md).

| Folder | What | Packages | License |
|---|---|---|---|
| `ego/` | EGO-Planner: 3D B-spline planner for the quadrotor | `plan_manage` (ROS package `ego_planner`), `plan_env`, `bspline_opt`, `path_searching`, `traj_utils` | GPLv3 |
| `cmu/` | CMU's local planner for the legged robots (Lite3, T1), unmodified | `local_planner`, `terrain_analysis` | BSD |
| `lite/` | The lite planner: one Python package for a robot on the floor, the same files under ROS 1 and ROS 2; a legged robot's planner when asked for (`planner:=lite`) | `star_nav_lite` | MIT |
| `exploration_manager/` | Waypoint missions: sends goals to whichever planner runs | `exploration_manager` | MIT |

Each planner's launch file is `star_nav_bringup/launch/planners/<name>.xml`
and its helper nodes, if it has any, are in
`star_nav_bringup/scripts/planners/<name>/` (today only `cmu/`).

`exploration_manager` depends on no planner, and `lite/` on nothing else of
this repository: it can be copied into a ROS 2 workspace by itself
([lite/README.md](lite/README.md)). Licenses in full:
[docs/LICENSES.md](../docs/LICENSES.md).
