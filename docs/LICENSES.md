# Licensing Notes

This repository is a mixed-license distribution.

## Repository-Level Summary

- The planning stack includes GPLv3 upstream components from
  EGO-Planner / Fast-Planner.
- Some utility and message packages remain BSD, LGPLv3, or MIT.
- As distributed in this repository, the overall branch should be treated
  conservatively as GPLv3-compatible software with per-package exceptions
  preserved where they already exist.

The root [LICENSE](../LICENSE) file therefore publishes the
repository under GPLv3 terms for redistribution of this combined codebase.

## Important Subpackage Notes

Every package declares its license in `package.xml` (or `pyproject.toml`);
packages with their own license file are marked.

| Package | License | Origin |
| --- | --- | --- |
| `planner/ego/bspline_opt`, `path_searching`, `plan_env`, `plan_manage`, `traj_utils` | GPLv3 | EGO-Planner / Fast-Planner |
| `planner/exploration_manager` | MIT (`LICENSE`) | original |
| `planner/cmu/local_planner`, `terrain_analysis` | BSD | CMU autonomous_exploration_development_environment |
| `uav_simulator/local_sensing`, `map_generator`, `fake_drone` | GPLv3 | EGO-Planner simulator |
| `uav_simulator/odom_visualization` | BSD | upstream simulator |
| `utils/quadrotor_msgs` | BSD | upstream |
| `utils/pose_utils` | LGPLv3 | upstream |
| `star_nav_bringup`, `rviz_gcs_plugin` | MIT (`LICENSE`) | original |
| `mujoco_sim`, `mujoco_bridge` | MIT (`LICENSE`) | original |

Notes:

- `mujoco_sim` and `mujoco_bridge` use these third-party libraries, installed
  as dependencies and not vendored: MuJoCo (Apache-2.0), NumPy
  (BSD-3-Clause), pyzmq (BSD-3-Clause) and libzmq (MPL-2.0).
- The Lite3 quadruped model (MJCF, meshes) and walking policy are
  DeepRoboticsLab's (BSD-3-Clause). They are downloaded on request
  (`--fetch lite3`) at pinned commits and not redistributed here;
  `star_nav_mujoco/robots/lite3.py` reimplements their policy runner's interface.
- The T1 humanoid model (MJCF, meshes) and walking policy (`T1.pt`) are
  Booster Robotics' booster_gym (Apache-2.0). They are downloaded on request
  (`--fetch t1`) at a pinned commit and not redistributed here;
  `star_nav_mujoco/robots/t1.py` reads the policy's weights and reimplements its
  observation and PD control from `play_mujoco.py`.
- The Mid-360 lidar pattern (`--lidar-model mid360`) uses the beam table
  `mid360.csv` of Livox's livox_laser_simulation (MIT). It is downloaded on
  request (`--fetch mid360`) at a pinned commit and not redistributed here.
- `planner/cmu/local_planner` and `planner/cmu/terrain_analysis` are unmodified
  sources of CMU's autonomous_exploration_development_environment (Ji Zhang;
  branch `noetic`, commit `bf0cba7`). Upstream declares BSD in each
  `package.xml` and ships no license file or copyright headers for them, so
  there is no license text to copy; each package's `README.md` records the
  origin. The local planner's pre-computed paths are downloaded
  (`scripts/fetch_cmu_paths.sh`) at that commit and not redistributed here.
  This is CMU's planner for ground vehicles. CMU's planner for aerial
  vehicles (aerial_navigation_development_environment) is under a CMU
  non-commercial license and is not in this repository.
- The scene textures (`star_nav_mujoco/textures.py`) are generated with
  NumPy at run time; no image files are used.
- The Docker image (`docker/Dockerfile`) is built on the user's machine from
  a checkout; this project publishes none. It holds the built GPLv3 packages
  next to their sources and license files, and while it builds it downloads
  the models, policies, beam table and paths named above. Whoever passes
  such an image on distributes all of these, under their licenses.
- The MuJoCo quadrotor controller implements the published geometric
  tracking controller of Lee, Leok and McClamroch (2010); no code was copied.
- Several imported packages inherited `TODO` license placeholders in
  `package.xml`. They are aligned with their upstream: GPLv3 for the
  EGO-Planner packages (`fake_drone` and the planning path).

## Practical Guidance

- Keep upstream `LICENSE` files in place when moving or reusing code.
- Preserve more permissive package licenses where they are explicitly declared.
- When importing new upstream code, copy its license file or license notice into
  the repository at the same time.
