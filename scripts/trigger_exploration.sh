#!/usr/bin/env bash
# Starts the mission of a running simulation: publishes the trigger once, as
# the Start Exploration button of the RViz panel does.
#
#   ./scripts/trigger_exploration.sh

#
# Under ROS 2 (a shell with its workspace sourced) it publishes it three
# times, a second apart: there, one message sent as soon as the explorer is
# seen can be lost, and the explorer takes the first and ignores the rest.

set -eo pipefail

if [[ "${ROS_VERSION:-}" == 2 ]]; then
  exec ros2 topic pub --times 3 --rate 1 /exploration/trigger geometry_msgs/msg/PoseStamped "{}"
fi

if ! command -v rostopic >/dev/null; then
  # ROS is not set up in this shell: use the catkin workspace this
  # repository is the src/ of.
  ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
  if [[ -f "${ws}/devel/setup.bash" ]]; then
    source "${ws}/devel/setup.bash"
  else
    echo "Build the workspace first (catkin_make in ${ws}) or source ROS." >&2
    exit 1
  fi
fi

rostopic pub -1 /exploration/trigger geometry_msgs/PoseStamped "{}"
