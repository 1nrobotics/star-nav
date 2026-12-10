#!/usr/bin/env bash
# One run of a mission test under ROS 2, for bench.py --ros2: the simulator
# here, the nodes and the test in the ROS 2 container (scripts/ros2/run.sh),
# as the steps of scripts/run_local_tests.sh under ROS 2 run it.
#
#   ros2_test.sh <folder> <slot> <test file> [arguments of the test]
#
# <folder>  gets the simulator's log (sim.log); it is the same folder in the
#           container, so STAR_NAV_TRACE can name a file in it
# <slot>    runs side by side have each their own: its ROS domain is
#           60 + slot. The simulator's ports come with the test's arguments
#           (sim_args) and the bridge's with STAR_NAV_PARAMS
#
# Prints the test's output and then the simulator's log. Ends as the test did.
set -uo pipefail

folder="$1"
slot="$2"
shift 2
repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
cmu_paths="${STAR_NAV_CMU_PATHS_DIR:-${HOME}/.cache/star_nav/cmu_paths}"
name="star_nav_lab_$$"
sim=""

export ROS_DOMAIN_ID=$((60 + slot))
export STAR_NAV_ROS2_DOCKER="--name ${name} -v ${folder}:${folder} -e STAR_NAV_TRACE -e STAR_NAV_PARAMS"
if [[ -d "${cmu_paths}" ]]; then
  STAR_NAV_ROS2_DOCKER+=" -v ${cmu_paths}:/cmu_paths:ro -e STAR_NAV_CMU_PATHS_DIR=/cmu_paths"
fi

clean() {
  docker rm -f "${name}" >/dev/null 2>&1
  if [[ -n "${sim}" ]]; then
    kill "${sim}" 2>/dev/null
    wait "${sim}" 2>/dev/null
  fi
}
trap clean EXIT
trap 'exit 130' INT TERM

# The simulator the test's launch file would start
if ! sim_args="$("${repo}/scripts/ros2/run.sh" python3 -m star_nav_ros.rostest \
    --args-of mujoco_sim.sh star_nav_bringup "$@")"; then
  echo "ros2_test.sh: could not read the simulator's arguments from $1"
  exit 2
fi
docker rm -f "${name}" >/dev/null 2>&1
# shellcheck disable=SC2086
"${repo}/star_nav_bringup/scripts/mujoco_sim.sh" ${sim_args} >"${folder}/sim.log" 2>&1 &
sim=$!
for ((j = 0; j < 150; j++)); do
  if grep -q "ZeroMQ:" "${folder}/sim.log" || ! kill -0 "${sim}" 2>/dev/null; then break; fi
  sleep 0.2
done
if ! grep -q "ZeroMQ:" "${folder}/sim.log"; then
  echo "ros2_test.sh: the simulator did not start (is another one on its ports?)"
  tail -n 5 "${folder}/sim.log"
  exit 2
fi

timeout 1500 "${repo}/scripts/ros2/run.sh" python3 -m star_nav_ros.rostest \
  star_nav_bringup "$@" start_sim:=false
code=$?
clean
sim=""
cat "${folder}/sim.log"
exit ${code}
