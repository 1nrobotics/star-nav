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
# A window opened in the container (RViz: use_rviz:=true) is shown on the
# host's screen, when the host has one (DISPLAY), and drawn by the host's
# graphics card where Mesa drives it (/dev/dri: Intel, AMD); else by the
# processor.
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

# The image is built the first time, and again when its Dockerfile has
# changed since (the image carries the Dockerfile's checksum)
recipe="$(sha256sum "${repo}/scripts/ros2/Dockerfile" | cut -d " " -f 1)"
built="$(docker image inspect -f '{{index .Config.Labels "star_nav.dockerfile"}}' \
  "${image}" 2>/dev/null || true)"
if [[ "${built}" != "${recipe}" ]]; then
  echo "== building the image ${image}" >&2
  docker build -t "${image}" --build-arg "ROS_DISTRO=${distro}" \
    --label "star_nav.dockerfile=${recipe}" "${repo}/scripts/ros2" >&2
fi
# Made here: docker would make the mount points as root
mkdir -p "${ws}/home" "${ws}/src/star-nav"

tty=()
if [[ -t 0 && -t 1 ]]; then tty=(-it); fi
# shellcheck disable=SC2206
more=(${STAR_NAV_ROS2_DOCKER:-})

# The host's screen, for RViz: its socket, the key to it and the graphics
# card's devices with the groups that may open them
screen=()
if [[ -n "${DISPLAY:-}" && -d /tmp/.X11-unix ]]; then
  screen=(-e "DISPLAY=${DISPLAY}" -v /tmp/.X11-unix:/tmp/.X11-unix)
  key="${XAUTHORITY:-${HOME}/.Xauthority}"
  if [[ -r "${key}" ]]; then
    screen+=(-e XAUTHORITY=/tmp/.Xauthority -v "${key}:/tmp/.Xauthority:ro")
  fi
  if compgen -G "/dev/dri/renderD*" >/dev/null; then
    screen+=(--device /dev/dri)
    for group in $(stat -c %g /dev/dri/card* /dev/dri/renderD* | sort -u); do
      screen+=(--group-add "${group}")
    done
  fi
fi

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
  "${screen[@]}" "${more[@]}" "${image}" bash -c "${inside}" bash "$@"
