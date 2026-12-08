#!/usr/bin/env bash
# The driver for Zhishen's dog under ROS 2, with the vendor's SDK and without
# the robot: from a build to a mission in MuJoCo.
#
#   star_nav_zsibot/test/ros2_zsibot.sh            build, tests, the driver's node
#   star_nav_zsibot/test/ros2_zsibot.sh --mission  and a mission through the SDK
#
# Run it where ROS 2 is installed (Ubuntu 22.04 and Humble, or later: the
# SDK's library does not link on Ubuntu 20.04), with the SDK fetched
# (scripts/fetch_zsibot_sdk.sh). On a ROS 1 computer a ROS 2 container does:
#
#   star_nav_zsibot/scripts/fetch_zsibot_sdk.sh
#   docker run --rm --network host -v "$PWD":/star-nav:ro \
#       -v ~/.cache/star_nav/zsibot_sdk:/zsibot_sdk:ro -e STAR_NAV_ZSIBOT_SDK_DIR=/zsibot_sdk \
#       ros:humble-ros-base /star-nav/star_nav_zsibot/test/ros2_zsibot.sh --mission
#
# (scripts/run_local_tests.sh does this as its steps zsibot-ros2 and
# lite3-zsibot-ros2, the simulator included.)
#
# NOTHING HERE TALKS TO A ROBOT. The robot's place is taken by
# test/fake_dog.py on this computer (127.0.0.1, ports of its own): it speaks
# the SDK's protocol as far as it was read off the SDK. So this shows that
# our side and the SDK do what is meant; what the real robot does with the
# SDK's packets it does not show.
#
# Without --mission: it copies the two packages (this one and the lite
# planner) into a new workspace and builds them with colcon, zsibot_link
# with the SDK included; runs test_driver.py (the driver's rules) and
# test_link.py (the driver, zsibot_link and the fake dog over UDP); starts
# the driver from its launch file without its settings: it has to say that
# the robot will not be moved; and then with them and the fake dog, checked
# by test/ros2_driver_live.py as another node sees it. Each has to end
# cleanly on Ctrl-C, with the control back with the remote.
#
# --mission then walks the Lite3 through the house, with the fake dog as the
# Lite3's motion controller:
#
#   lite planner -> /cmd_vel -> zsibot_driver -> zsibot_link (the SDK) -> UDP
#     -> fake_dog.py --sim -> the simulator's Lite3 -> lite_sim_bridge.py
#     -> odometry and scans -> lite planner
#
# the 12 waypoints of lite3_smoke.test. It passes when all were reached, the
# simulator counted no contact of the robot with an obstacle, no stunt was
# asked of the dog, and everything ended cleanly. It needs pyzmq
# (python3-zmq; installed with apt when missing and the script runs as root)
# and the simulator, started for this run where MuJoCo is:
#
#   star_nav_bringup/scripts/mujoco_sim.sh --robot lite3 --world house \
#       --map-size 50 50 --sensor lidar --no-viewer
#
# STAR_NAV_SIM_HOST: where the simulator is (default 127.0.0.1).
# STAR_NAV_ZSIBOT_SDK_DIR: the SDK (default ~/.cache/star_nav/zsibot_sdk).
# ROS_LOCALHOST_ONLY is set to 1 unless it is set: the test's topics stay on
# this computer.

set -eo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
package="$(cd "${here}/.." && pwd)"
repo="$(cd "${package}/.." && pwd)"
sim_host="${STAR_NAV_SIM_HOST:-127.0.0.1}"
export STAR_NAV_ZSIBOT_SDK_DIR="${STAR_NAV_ZSIBOT_SDK_DIR:-${HOME}/.cache/star_nav/zsibot_sdk}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
# The fake dog's ports: not the SDK's own (8081, 8080)
dog_port=28081
sdk_port=28080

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
if [[ ! -f "${STAR_NAV_ZSIBOT_SDK_DIR}/include/zsibot_sdk/zsibot_api.h" ]]; then
  echo "No SDK in ${STAR_NAV_ZSIBOT_SDK_DIR}: run star_nav_zsibot/scripts/fetch_zsibot_sdk.sh" >&2
  exit 1
fi

ws="$(mktemp -d)"
pids=()
cleanup() {
  local pid i all=()
  # "ros2 launch" and the nodes it started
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
  # zsibot_link has a session of its own, and ends when its driver has
  pkill -KILL -f "${ws}/install/star_nav_zsibot/lib/star_nav_zsibot/zsibot_link" 2>/dev/null || true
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
    echo "The nodes are still there 10 s after Ctrl-C:"
    tail -n 30 "$2"
    return 1
  fi
  wait "$1" || status=$?
  if [[ ${status} -ne 0 ]] || ! grep -q "process has finished cleanly" "$2" ||
     grep -q -E "Traceback|process has died" "$2"; then
    echo "The nodes did not end cleanly on Ctrl-C (ros2 launch: ${status}):"
    tail -n 30 "$2"
    return 1
  fi
  if pgrep -f "${ws}/install/star_nav_zsibot/lib/star_nav_zsibot/zsibot_link" >/dev/null; then
    echo "zsibot_link is still there after its driver ended."
    return 1
  fi
}

# fake_dog <log> [arguments]: the robot's stand-in; its pid in ${dog}
fake_dog() {
  local log="$1"
  shift
  python3 -B "${tests}/fake_dog.py" --port "${dog_port}" --sdk-port "${sdk_port}" --report 2 \
    "$@" >"${log}" 2>&1 &
  dog=$!
  pids+=("${dog}")
  if ! said "${log}" "fake dog on" 10; then
    echo "The fake dog did not start:"
    cat "${log}"
    return 1
  fi
}

# dog_ended <log>: stops the fake dog, which then says how it was left: it
# has to stand still, with the remote in control, and never asked for a stunt
dog_ended() {
  kill -TERM "${dog}"
  wait "${dog}" || true
  grep "fake dog at the end" "$1" || true
  if ! grep -q "at the end: control remote, mode [a-z_]*, sticks 0 0 0, .* 0 stunts" "$1"; then
    echo "The dog was not left standing still with the remote in control:"
    tail -n 5 "$1"
    return 1
  fi
}

echo "== build (ROS 2 ${ROS_DISTRO}, $(python3 --version), $(c++ --version | head -n 1))"
mkdir -p "${ws}/src"
cp -r "${repo}/planner/lite" "${ws}/src/star_nav_lite"
cp -r "${package}" "${ws}/src/star_nav_zsibot"
(cd "${ws}" && colcon build --event-handlers console_cohesion+ >"${ws}/build.log" 2>&1) || {
  cat "${ws}/build.log"
  exit 1
}
tail -n 2 "${ws}/build.log"
# shellcheck disable=SC1091
source "${ws}/install/setup.bash"
# The installed packages, not the source tree's
cd "${ws}"
bin="${ws}/install/star_nav_zsibot/lib/star_nav_zsibot"
lite_bin="${ws}/install/star_nav_lite/lib/star_nav_lite"
tests="${ws}/src/star_nav_zsibot/test"
if [[ ! -x "${bin}/zsibot_link" ]]; then
  echo "zsibot_link was not built:"
  grep -A 12 "star_nav_zsibot:" "${ws}/build.log" || cat "${ws}/build.log"
  exit 1
fi
python3 -c 'import star_nav_zsibot; print("star_nav_zsibot from", star_nav_zsibot.__file__)'
ros2 pkg executables star_nav_zsibot

echo "== tests"
python3 -B "${tests}/test_driver.py"
python3 -B "${tests}/test_link.py"

echo "== the driver from its launch file with nothing set (and no robot)"
with_ctrl_c ros2 launch star_nav_zsibot zsibot_nav.launch.py planner:=false robot_ip:=127.0.0.1 \
  >"${ws}/alone.log" 2>&1 &
alone=$!
pids+=("${alone}")
if ! said "${ws}/alone.log" "will not be moved" 20 || ! said "${ws}/alone.log" "no_robot" 20; then
  echo "The driver did not start, or did not say that it will not move the robot, or that" \
    "there is none:"
  cat "${ws}/alone.log"
  exit 1
fi
grep -E "will not be moved|no_robot" "${ws}/alone.log" | cut -c1-200
sleep 1
ended_cleanly "${alone}" "${ws}/alone.log"
pids=()
echo "it ended cleanly on Ctrl-C"

echo "== the driver with the fake dog, as another node sees it"
cat >"${ws}/driver.yaml" <<PROFILE
# The fake dog's speeds at its level "low" (test/fake_dog.py)
full_forward: 0.8
full_sideways: 0.4
full_turn: 1.2
send_port: ${dog_port}
recv_port: ${sdk_port}
PROFILE
fake_dog "${ws}/dog.log"
with_ctrl_c ros2 launch star_nav_zsibot zsibot_nav.launch.py planner:=false robot_ip:=127.0.0.1 \
  driver_profile:="${ws}/driver.yaml" >"${ws}/driver.log" 2>&1 &
driver=$!
pids+=("${driver}")
python3 -B "${tests}/ros2_driver_live.py" || {
  echo "== the driver said"
  tail -n 40 "${ws}/driver.log" | cut -c1-200
  exit 1
}
if ! grep -q "command refused: 'back_flip' is not an order" "${ws}/driver.log"; then
  echo "The driver did not say that it refused 'back_flip':"
  tail -n 40 "${ws}/driver.log" | cut -c1-200
  exit 1
fi
ended_cleanly "${driver}" "${ws}/driver.log"
sleep 0.5
dog_ended "${ws}/dog.log"
pids=()
echo "it ended cleanly on Ctrl-C, the control back with the remote"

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
# The fake dog's speeds at its level "mid". max_stick 1: the planner's
# velocity goes to the Lite3 as it is, as in lite3-lite-ros2
cat >"${ws}/driver.yaml" <<PROFILE
speed_level: normal
full_forward: 1.6
full_sideways: 0.6
full_turn: 2.0
max_stick: 1.0
stand_on_start: true
send_port: ${dog_port}
recv_port: ${sdk_port}
PROFILE

export PYTHONPATH="${repo}/mujoco_sim:${PYTHONPATH}"
fake_dog "${ws}/dog.log" --sim "${sim_host}"
# Started by its file, not by "ros2 run": that one does not pass a signal on.
# Odometry, scans and the clock only: the planner's velocity is the driver's
"${lite_bin}/lite_sim_bridge.py" --ros-args -p sim_host:="${sim_host}" \
  -r cmd_vel:=/zsibot_test/not_the_bridges >"${ws}/bridge.log" 2>&1 &
bridge=$!
pids+=("${bridge}")
with_ctrl_c ros2 launch star_nav_zsibot zsibot_nav.launch.py odom:=odom cloud:=cloud frame:=world \
  profile:="${ws}/lite3.yaml" driver_profile:="${ws}/driver.yaml" robot_ip:=127.0.0.1 \
  use_sim_time:=true >"${ws}/nav.log" 2>&1 &
nav=$!
pids+=("${nav}")

failed=""
if ! said "${ws}/nav.log" "state: ready" 30; then
  failed="the driver did not get the robot standing in its control"
fi
if [[ -z "${failed}" ]]; then
  # The time limit is the simulator's; the outer one is for a clock that stops
  timeout 1800 "${lite_bin}/lite_goto.py" --timeout 60 \
    3 4.5  4 4.5  4.5 4  4.5 4.5  4.5 -4.5  1.5 -4.5  1.5 4.5  -1.5 4.5  -1.5 -4.5 \
    -4.5 -4.5  -4.5 4.5  0 0 --ros-args -r goal:=/move_base_simple/goal \
    -p use_sim_time:=true || failed="a waypoint was not reached"
fi
if [[ -z "${failed}" ]]; then
  ended_cleanly "${nav}" "${ws}/nav.log" || failed="the nodes did not end cleanly"
  sleep 0.5
  dog_ended "${ws}/dog.log" || failed="${failed:+${failed}; }the dog was not left as it should be"
  kill -INT "${bridge}"
  wait "${bridge}" || failed="${failed:+${failed}; }the bridge ended with an error"
  pids=()
fi

echo "== the nodes said"
if [[ -n "${failed}" ]]; then
  tail -n 40 "${ws}/nav.log" | cut -c1-200
else
  # Not each "ready" and "moving" between two waypoints
  grep -E "zsibot driver|state:|command|lite planner|unreachable|no_odometry|no_scan|Traceback|Error|process has" \
    "${ws}/nav.log" | grep -v -E "state: (ready|moving)" | cut -c1-200 | head -n 40 || true
  echo "the driver's state became 'moving' $(grep -c "state: moving" "${ws}/nav.log") times"
fi
echo "== the fake dog said"
tail -n 4 "${ws}/dog.log"
echo "== the bridge said"
cat "${ws}/bridge.log"
if grep -q "contacts with obstacles" "${ws}/bridge.log"; then
  failed="${failed:+${failed}; }the robot touched an obstacle"
fi
if grep -q "Traceback" "${ws}/nav.log" "${ws}/bridge.log" "${ws}/dog.log"; then
  failed="${failed:+${failed}; }a Python error in a log"
fi
if [[ -n "${failed}" ]]; then
  echo "MISSION FAILED: ${failed}"
  exit 1
fi
echo "MISSION PASSED: 12 waypoints through the SDK and the fake dog, no contact, no stunt," \
  "the control back with the remote"
