#!/usr/bin/env bash
# Starts the mission of a running simulation: publishes the trigger once, as
# the Start Exploration button of the RViz panel does.
#
#   ./scripts/trigger_exploration.sh
#   ./scripts/trigger_exploration.sh --wait   # run it while the simulation
#                                             # starts: it waits until the
#                                             # explorer is ready

set -eo pipefail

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

trigger() {
  rostopic pub -1 /exploration/trigger geometry_msgs/PoseStamped "{}"
}

# state: what the explorer reports now; nothing when it does not run yet
state() {
  timeout 5 rostopic echo -n 1 /exploration/state 2>/dev/null |
    sed -n 's/^data: "\(.*\)"$/\1/p'
}

if [[ "${1:-}" != --wait ]]; then
  trigger
  exit
fi

echo "[trigger] waiting for the simulation"
until [[ "$(state)" == WAIT_TRIGGER ]]; do
  sleep 1
done
# As the mission tests: time for the planner to receive the map.
sleep 5
# The trigger is not latched: publish until the explorer has left the state.
while true; do
  trigger >/dev/null || true
  now="$(state || true)"
  if [[ -n "${now}" && "${now}" != WAIT_TRIGGER ]]; then
    break
  fi
done
echo "[trigger] the mission has started"
