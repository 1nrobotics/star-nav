#!/usr/bin/env bash
# The lite planner under ROS 2, from a build to a mission in MuJoCo.
#
#   planner/lite/test/ros2_mission.sh            build and tests
#   planner/lite/test/ros2_mission.sh --mission  and the Lite3 in the house
#
# Run it where ROS 2 is installed (/opt/ros/<distro>; Humble and later). On a
# ROS 1 computer a ROS 2 container does, on the host's network:
#
#   docker run --rm --network host -v "$PWD":/star-nav:ro ros:humble-ros-base \
#       /star-nav/planner/lite/test/ros2_mission.sh --mission
#
# (scripts/run_local_tests.sh does this as its steps lite-ros2 and
# lite3-lite-ros2, the simulator included.)
#
# Without --mission: it copies the package into a new workspace, builds it
# with colcon, runs the package's tests with ROS 2's Python and messages, and
# starts the planner alone from its launch file: it has to say that it has no
# odometry, and end cleanly on Ctrl-C.
#
# --mission then runs, with the Lite3 in the house and every node on the
# simulator's clock (use_sim_time):
#
#   1. lite_sim_bridge.py and the planner (lite_nav.launch.py, the Lite3's
#      settings as a profile)
#   2. test/ros2_live.py start: the topics and parameters as another node
#      sees them, a person's command, goals
#   3. lite_goto.py: the 12 waypoints of lite3_smoke.test
#   4. test/ros2_live.py end: a goal outside the house, and the planner's
#      watchdogs with the bridge stopped
#   5. the planner ended with Ctrl-C: cleanly, and no Python error in its log
#
# It passes when all of this did and the simulator counted no contact of the
# robot with an obstacle. It needs pyzmq (python3-zmq; installed with apt
# when missing and the script runs as root) and the simulator, started for
# this run where MuJoCo is (it does not use ROS):
#
#   star_nav_bringup/scripts/mujoco_sim.sh --robot lite3 --world house \
#       --map-size 50 50 --sensor lidar --no-viewer
#
# STAR_NAV_SIM_HOST: where the simulator is (default 127.0.0.1; start it
# with --bind 0.0.0.0 when that is another computer).
# ROS_LOCALHOST_ONLY is set to 1 unless it is set: the test's topics stay on
# this computer.

set -eo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
package="$(cd "${here}/.." && pwd)"
repo="$(cd "${package}/../.." && pwd)"
sim_host="${STAR_NAV_SIM_HOST:-127.0.0.1}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"

if [[ -z "${ROS_DISTRO:-}" ]]; then
  setup="$(ls /opt/ros/*/setup.bash 2>/dev/null | head -n 1)"
  if [[ -z "${setup}" ]]; then
    echo "No ROS in /opt/ros." >&2
    exit 1
  fi
  # shellcheck disable=SC1090
  source "${setup}"
fi
if [[ "${ROS_VERSION}" != 2 ]]; then
  echo "ROS ${ROS_DISTRO} is ROS ${ROS_VERSION}: this is the ROS 2 check." >&2
  exit 1
fi

ws="$(mktemp -d)"
pids=()
cleanup() {
  local pid i all=()
  # "ros2 launch" and the node it started
  for pid in "${pids[@]}"; do
    all+=("${pid}")
    while read -r i; do all+=("${i}"); done < <(pgrep -P "${pid}" 2>/dev/null || true)
  done
  for pid in "${pids[@]}"; do kill -INT "${pid}" 2>/dev/null || true; done
  for i in $(seq 20); do
    for pid in "${all[@]}"; do
      if kill -0 "${pid}" 2>/dev/null; then sleep 0.5; continue 2; fi
    done
    break
  done
  for pid in "${all[@]}"; do kill -KILL "${pid}" 2>/dev/null || true; done
  rm -rf "${ws}"
}
trap cleanup EXIT

# with_ctrl_c <command...>: a script's background job ignores Ctrl-C
# (SIGINT), and "ros2 launch" leaves it so; it would end on SIGTERM alone,
# which leaves its node running
with_ctrl_c() {
  exec python3 -c 'import os, signal, sys
signal.signal(signal.SIGINT, signal.SIG_DFL)
os.execvp(sys.argv[1], sys.argv[1:])' "$@"
}

# said <log> <text> <seconds>: waits until the log has the text
said() {
  local i
  for i in $(seq $(($3 * 5))); do
    if grep -q -- "$2" "$1" 2>/dev/null; then return 0; fi
    sleep 0.2
  done
  return 1
}

# ended_cleanly <pid of ros2 launch> <its log>: Ctrl-C, as in a terminal
ended_cleanly() {
  local status=0 i
  kill -INT "$1"
  for i in $(seq 100); do
    if ! kill -0 "$1" 2>/dev/null; then break; fi
    sleep 0.1
  done
  if kill -0 "$1" 2>/dev/null; then
    echo "The planner is still there 10 s after Ctrl-C:"
    tail -n 30 "$2"
    return 1
  fi
  wait "$1" || status=$?
  if [[ ${status} -ne 0 ]] || ! grep -q "process has finished cleanly" "$2" ||
     grep -q -E "Traceback|process has died" "$2"; then
    echo "The planner did not end cleanly on Ctrl-C (ros2 launch: ${status}):"
    tail -n 30 "$2"
    return 1
  fi
}

echo "== build (ROS 2 ${ROS_DISTRO}, $(python3 --version))"
mkdir -p "${ws}/src"
cp -r "${package}" "${ws}/src/star_nav_lite"
(cd "${ws}" && colcon build --event-handlers console_cohesion+ >"${ws}/build.log" 2>&1) || {
  cat "${ws}/build.log"
  exit 1
}
tail -n 2 "${ws}/build.log"
# shellcheck disable=SC1091
source "${ws}/install/setup.bash"
# The installed package, not the source tree's
cd "${ws}"
python3 -c 'import star_nav_lite; print("star_nav_lite from", star_nav_lite.__file__)'
ros2 pkg executables star_nav_lite
bin="${ws}/install/star_nav_lite/lib/star_nav_lite"
tests="${ws}/src/star_nav_lite/test"

echo "== tests"
for test in test_core test_node test_convert test_ros2_bus; do
  python3 -B "${tests}/${test}.py"
done

echo "== the planner alone, from its launch file with nothing set"
with_ctrl_c ros2 launch star_nav_lite lite_nav.launch.py >"${ws}/alone.log" 2>&1 &
alone=$!
pids+=("${alone}")
# A warning after a message: what the planner says with no robot there
if ! said "${ws}/alone.log" "no_odometry" 20; then
  echo "The planner did not start, or did not say that it has no odometry:"
  cat "${ws}/alone.log"
  exit 1
fi
grep -E "lite planner|no_odometry" "${ws}/alone.log"
sleep 1
ended_cleanly "${alone}" "${ws}/alone.log"
pids=()
echo "it ended cleanly on Ctrl-C"

if [[ "${1:-}" != "--mission" ]]; then
  exit 0
fi

echo "== mission (simulator at ${sim_host})"
if ! python3 -c 'import zmq' 2>/dev/null; then
  if [[ "$(id -u)" == 0 ]]; then
    apt-get update -qq && apt-get install -y -qq python3-zmq >/dev/null
  else
    echo "No pyzmq: sudo apt install python3-zmq" >&2
    exit 1
  fi
fi
# The Lite3 as star_nav_bringup's exploration_lite3.launch and
# planners/lite.xml give it to the planner
cat >"${ws}/lite3.yaml" <<PROFILE
robot_length: 0.61
robot_width: 0.39
robot_height: 0.55
robot_radius: 0.25
turn_room: 0.5
max_step: 0.09
max_vel: 0.6
min_vel: 0.25
clearance: 0.55
PROFILE

export PYTHONPATH="${repo}/mujoco_sim:${PYTHONPATH}"
# Started by their files, not by "ros2 run": that one does not pass a signal on
"${bin}/lite_sim_bridge.py" --ros-args -p sim_host:="${sim_host}" >"${ws}/bridge.log" 2>&1 &
bridge=$!
pids+=("${bridge}")
with_ctrl_c ros2 launch star_nav_lite lite_nav.launch.py profile:="${ws}/lite3.yaml" \
  use_sim_time:=true >"${ws}/planner.log" 2>&1 &
planner=$!
pids+=("${planner}")

failed=""
python3 -B "${tests}/ros2_live.py" start || failed="the checks at the start"

if [[ -z "${failed}" ]]; then
  # The time limit is the simulator's; the outer one is for a clock that stops
  timeout 1800 "${bin}/lite_goto.py" --timeout 60 \
    3 4.5  4 4.5  4.5 4  4.5 4.5  4.5 -4.5  1.5 -4.5  1.5 4.5  -1.5 4.5  -1.5 -4.5 \
    -4.5 -4.5  -4.5 4.5  0 0 --ros-args -r goal:=/move_base_simple/goal \
    -p use_sim_time:=true || failed="a waypoint was not reached"
fi
if [[ -z "${failed}" ]]; then
  python3 -B "${tests}/ros2_live.py" end --bridge-pid "${bridge}" || failed="the checks at the end"
fi
if [[ -z "${failed}" ]]; then
  # ros2_live.py stopped the bridge
  wait "${bridge}" || failed="the bridge ended with an error"
  ended_cleanly "${planner}" "${ws}/planner.log" || failed="the planner did not end cleanly"
  pids=()
fi

echo "== the planner said"
if [[ -n "${failed}" ]]; then
  tail -n 40 "${ws}/planner.log" | cut -c1-200
else
  grep -E "lite planner|unreachable|no_odometry|no_scan|plan:|Traceback|Error|process has" \
    "${ws}/planner.log" | cut -c1-200 | uniq -c -f 4 || true
fi
echo "== the bridge said"
cat "${ws}/bridge.log"
if grep -q "contacts with obstacles" "${ws}/bridge.log"; then
  failed="${failed:+${failed}; }the robot touched an obstacle"
fi
if grep -q "Traceback" "${ws}/planner.log" "${ws}/bridge.log"; then
  failed="${failed:+${failed}; }a Python error in a node's log"
fi
if [[ -n "${failed}" ]]; then
  echo "MISSION FAILED: ${failed}"
  exit 1
fi
echo "MISSION PASSED: the checks at the start, 12 waypoints, the checks at the end, no contact"
