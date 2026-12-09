#!/usr/bin/env bash
# Star Nav under ROS 2 on a computer without ROS 2: builds the workspace and
# runs a command in a container (scripts/ros2/Dockerfile), the repository
# read-only inside it.
#
#   scripts/ros2/run.sh build [colcon arguments]   colcon build
#   scripts/ros2/run.sh <command> [arguments]      a command in the built workspace
#   scripts/ros2/run.sh                            a shell in it
#
# STAR_NAV_ROS_DISTRO   humble (the default) or jazzy
# STAR_NAV_ROS2_WS      where build/ install/ log/ are kept
#                       (~/.cache/star_nav/ros2_<distro>)
# STAR_NAV_ROS2_DOCKER  more arguments for docker run
#
# The container is on the host's network, so that the nodes reach a
# simulator started on the host (star_nav_bringup/scripts/mujoco_sim.sh),
# and shares the host's memory segments (--ipc host): ROS 2's middleware
# sends between two programs of one computer through shared memory, and two
# containers that do not share it find each other's topics and get no
# messages (a launch in one terminal, "ros2 topic" in another).
set -euo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
distro="${STAR_NAV_ROS_DISTRO:-humble}"
image="star-nav-ros2:${distro}"
ws="${STAR_NAV_ROS2_WS:-${HOME}/.cache/star_nav/ros2_${distro}}"

if ! docker image inspect "${image}" >/dev/null 2>&1; then
  echo "== building the image ${image}"
  docker build -t "${image}" --build-arg "ROS_DISTRO=${distro}" "${repo}/scripts/ros2"
fi
# Made here: docker would make the mount points as root
mkdir -p "${ws}/home" "${ws}/src/star-nav"

tty=()
if [[ -t 0 && -t 1 ]]; then tty=(-it); fi
# shellcheck disable=SC2206
more=(${STAR_NAV_ROS2_DOCKER:-})

inside='source "/opt/ros/${ROS_DISTRO}/setup.bash"; cd /ws
if [[ "$1" == build ]]; then
  shift
  exec colcon build --base-paths /ws/src --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
fi
if [[ -f /ws/install/setup.bash ]]; then source /ws/install/setup.bash; fi
if [[ $# -eq 0 ]]; then exec bash; fi
exec "$@"'

exec docker run --rm --init "${tty[@]}" --network host --ipc host \
  -u "$(id -u):$(id -g)" -e HOME=/ws/home -e ROS_LOCALHOST_ONLY=1 \
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}" \
  -v "${repo}:/ws/src/star-nav:ro" -v "${ws}:/ws" \
  "${more[@]}" "${image}" bash -c "${inside}" bash "$@"
