#!/usr/bin/env bash
# Runs the project's tests on this machine (ROS Noetic). Nothing runs on
# GitHub. Run it before pushing; it exits non-zero when a step fails.
#
#   ./scripts/run_local_tests.sh                     # everything
#   ./scripts/run_local_tests.sh common aerial       # groups
#   ./scripts/run_local_tests.sh lint pytest         # only these steps
#   ./scripts/run_local_tests.sh --repeat 10 t1      # how often a mission fails
#
# The steps are grouped by the kind of robot they test (docs/TESTING.md has
# the procedure and what each step must show to pass):
#
# common: every robot
#   lint     bash -n on every shell script
#   build    catkin_make
#   launch   planner interface: the planner each robot's launch file starts
#   pytest   simulator unit tests (mujoco_sim/tests)
#   console-unit  unit tests of the web console (star_nav_console)
#   ros-unit the reader of the ROS 1 launch files that ROS 2 starts them
#            with (utils/star_nav_ros), held to roslaunch's own result; and
#            the rewriting of the ROS 1 RViz configurations for rviz2
#   build-ros2  colcon build under ROS 2, in a container (scripts/ros2/run.sh)
#   launch-ros2, console-unit-ros2  the tests of launch and console-unit
#            under ROS 2: the same files, in that container
#   rviz-ros2  rviz2 in that container, on a display without a screen: it
#            loads each RViz configuration and takes its topics
# aerial: the quadrotor, flying with EGO-Planner
#   unit     EGO's map unit tests (plan_env)
#   sim      sim_smoke.test: lightweight simulator
#   mujoco   mujoco_smoke.test in MuJoCo: depth camera (mujoco-depth), then
#            lidar (mujoco-lidar); either name runs that one alone
#   mujoco-frontier  mujoco_frontier_smoke.test: the quadrotor maps the
#            area around its start without waypoints
#   console-sim  console_sim_smoke.test: the quadrotor flown through the
#            console, lightweight simulator
#   sim-ros2, mujoco-ros2, mujoco-frontier-ros2, console-sim-ros2  the
#            missions of sim, mujoco (mujoco-depth-ros2, then
#            mujoco-lidar-ros2), mujoco-frontier and console-sim under
#            ROS 2, as the walking robots' below
#   unit-ros2  the tests of unit under ROS 2 (colcon test)
# legged: the Lite3, the T1 and the AS2, walking with the CMU planner (and, by name,
# with the lite planner)
#   cmu-unit unit tests of our nodes round the CMU planner (the turn guard,
#            the waypoint router's grid), of the goal ahead of the robot and
#            of the check on a recording
#   lite-unit  unit tests of the lite planner (planner/lite/test): without
#            ROS, then its messages under ROS 1
#   lite-ros2  the lite planner built and tested under ROS 2, in a container
#            (planner/lite/test/ros2_mission.sh)
#   lite3-lite-ros2  the Lite3 in the house with the lite planner under
#            ROS 2: the simulator here, the nodes in that container
#            (ros2_mission.sh --mission)
#   lite3    lite3_smoke.test: Lite3 in the house
#   lite3-lite  lite3_smoke.test planner:=lite: the same mission with the
#            lite planner
#   t1       t1_smoke.test: T1 in the house
#   as2      as2_smoke.test: the AS2 with its arm in the house, round
#            the steps
#   g1       g1_smoke.test: the G1 with its grippers in the house, round
#            the steps
#   fetch    fetch mission unit tests, then fetch_smoke.test: the G1 takes a
#            bottle from one table in the house to another
#   frontier frontier map unit tests, then frontier_smoke.test: the Lite3
#            maps the house without waypoints
#   console-lite3  console_lite3_smoke.test: the Lite3 walked through the
#            console
#   lite3-ros2, t1-ros2, as2-ros2, g1-ros2, fetch-ros2, frontier-ros2,
#   console-lite3-ros2  the missions of lite3, t1, as2, g1, fetch, frontier
#            and console-lite3 under ROS 2: the same .test files, run by
#            star_nav_ros.rostest; the simulator here, the nodes and the
#            test in the container of build-ros2. frontier-ros2 runs the
#            frontier map unit tests there first
#   lite3-lite-smoke-ros2  the mission of lite3-lite under ROS 2 in the same
#            way (lite3-lite-ros2 above is the lite planner's own test)
#   cmu-unit-ros2  the tests of cmu-unit under ROS 2
#
# --repeat N runs each mission test N times and counts the passes, to measure
# a failure that does not happen in every run. The other steps run once.
#
# Needs: the catkin workspace this repository is the src/ of, and
# ./scripts/setup_mujoco_env.sh (pytest, mujoco, legged). The legged missions
# are skipped when the robot is not downloaded (setup_mujoco_env.sh --lite3
# --t1 --as2 --g1) or the CMU planner's paths are not (fetch_cmu_paths.sh; the lite
# planner needs none), the console's missions under ROS 1 when gRPC for
# Python is not installed (docs/CONSOLE.md; the ROS 2 image has it), lite-ros2 and lite3-lite-ros2 when Docker or
# the ROS 2 image (${STAR_NAV_ROS2_IMAGE:-ros:humble-ros-base}) is not there.
# lite3-lite-ros2 needs python3-zmq in the container: it installs it with
# apt in each run (network), unless the image has it. build-ros2 and the
# other -ros2 steps are skipped without Docker; they build their image
# (star-nav-ros2:humble, scripts/ros2/Dockerfile) the first time and when
# the Dockerfile has changed (network).
# Logs: ${STAR_NAV_TEST_LOG_DIR:-/tmp/star_nav_tests}.

set -uo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ws="$(cd "${repo}/.." && pwd)"
logs="${STAR_NAV_TEST_LOG_DIR:-/tmp/star_nav_tests}"
cache="${HOME}/.cache/star_nav"
cmu_paths="${STAR_NAV_CMU_PATHS_DIR:-${cache}/cmu_paths}"
python="${MUJOCO_SIM_PYTHON:-${repo}/mujoco_sim/.venv/bin/python}"
mkdir -p "${logs}"

common=(lint build launch pytest console-unit ros-unit build-ros2 launch-ros2 console-unit-ros2
  rviz-ros2)
aerial=(unit sim mujoco mujoco-frontier console-sim unit-ros2 sim-ros2 mujoco-ros2
  mujoco-frontier-ros2 console-sim-ros2)
legged=(cmu-unit lite-unit lite-ros2 lite3 lite3-lite lite3-lite-ros2 t1 as2 g1 fetch frontier
  console-lite3 cmu-unit-ros2 lite3-ros2 lite3-lite-smoke-ros2 t1-ros2 as2-ros2 g1-ros2 fetch-ros2 frontier-ros2
  console-lite3-ros2)
ros2_image="${STAR_NAV_ROS2_IMAGE:-ros:humble-ros-base}"
# What is built under ROS 2: star_nav_bringup, the console and the packages
# they name,
# which are all that fly or walk a robot. The others build with catkin only
ros2_packages=(--packages-up-to star_nav_bringup star_nav_console)

repeat=1
steps=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --repeat)
      repeat="${2:-}"
      if [[ ! "${repeat}" =~ ^[1-9][0-9]*$ ]]; then
        echo "--repeat needs a number of runs." >&2
        exit 2
      fi
      shift
      ;;
    -h|--help)
      sed -n '2,/^$/p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    common) steps+=("${common[@]}") ;;
    aerial) steps+=("${aerial[@]}") ;;
    legged) steps+=("${legged[@]}") ;;
    *) steps+=("$1") ;;
  esac
  shift
done
if [[ ${#steps[@]} -eq 0 ]]; then
  steps=("${common[@]}" "${aerial[@]}" "${legged[@]}")
fi

# group_of <step>: the kind of robot it tests
group_of() {
  case "$1" in
    unit|sim|mujoco|mujoco-depth|mujoco-lidar|mujoco-frontier|console-sim) echo aerial ;;
    sim-ros2|mujoco-ros2|mujoco-depth-ros2|mujoco-lidar-ros2|mujoco-frontier-ros2) echo aerial ;;
    console-sim-ros2|unit-ros2) echo aerial ;;
    cmu-unit|lite-unit|lite-ros2|lite3|lite3-lite|lite3-lite-ros2|t1|as2|g1|fetch|frontier|console-lite3)
      echo legged ;;
    lite3-ros2|t1-ros2|as2-ros2|g1-ros2|fetch-ros2|frontier-ros2|console-lite3-ros2) echo legged ;;
    cmu-unit-ros2|lite3-lite-smoke-ros2) echo legged ;;
    *) echo common ;;
  esac
}

group=common
results=()
result_groups=()
failed=0

# What a ROS 2 mission step has running next to this script: its container
# and its simulator. They are stopped when the step ends and when the script
# does, by Ctrl-C too
active_container=""
active_sim=""
stop_active() {
  if [[ -n "${active_container}" ]]; then
    docker rm -f "${active_container}" >/dev/null 2>&1
    active_container=""
  fi
  if [[ -n "${active_sim}" ]]; then
    kill "${active_sim}" 2>/dev/null
    wait "${active_sim}" 2>/dev/null
    active_sim=""
  fi
}
trap stop_active EXIT
trap 'echo; echo "Stopped."; exit 130' INT HUP
trap 'exit 143' TERM

# waited <log> <command...>: runs the command, which prints to the log, and
# waits for it, with its status. Ctrl-C ends the wait at once, where a
# command in the foreground would be waited for to its end (a container's
# first process does not take Ctrl-C), and the script's end stops the
# container
waited() {
  local log="$1"
  shift
  "$@" >"${log}" 2>&1 &
  wait $!
}

# record <name> <status> [note]
record() {
  results+=("$(printf '%-22s %s %s' "$1" "$2" "${3:-}")")
  result_groups+=("${group}")
  if [[ "$2" == FAIL ]]; then failed=1; fi
}

# run <name> <command...>: runs it with its output in ${logs}/<name>.log
run() {
  local name="$1"
  shift
  echo "== ${name}: $*"
  if "$@" >"${logs}/${name}.log" 2>&1; then
    record "${name}" PASS
  else
    record "${name}" FAIL "(${logs}/${name}.log)"
    tail -n 30 "${logs}/${name}.log"
  fi
}

lint() {
  local f status=0
  while IFS= read -r f; do
    bash -n "${repo}/${f}" || status=1
  done < <(git -C "${repo}" ls-files --cached --others --exclude-standard '*.sh')
  return ${status}
}

ros_ready=0
ros_setup() {
  if [[ ${ros_ready} -eq 1 ]]; then return 0; fi
  if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
    echo "ROS Noetic not found (/opt/ros/noetic)." >&2
    return 1
  fi
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
  if [[ -f "${ws}/devel/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${ws}/devel/setup.bash"
  fi
  set -u
  if ! python3 -c 'import rospkg' 2>/dev/null; then
    echo "python3 ($(command -v python3)) cannot import rospkg: ROS needs the" >&2
    echo "system Python. Leave the conda or virtual environment first." >&2
    return 1
  fi
  ros_ready=1
}

# fall_in <log>: the simulator's line about a walking robot's fall, if any
fall_in() {
  grep -m1 -o '[a-z0-9]* fell at t=[0-9.]*' "$1" 2>/dev/null
}

# smoke <name> <test file> [args...]: a mission test, ${repeat} times.
# SMOKE_PKG: the package of the test file, when not star_nav_bringup
smoke() {
  local name="$1" i log passed=0 falls=0 fall note pkg="${SMOKE_PKG:-star_nav_bringup}"
  shift
  ros_setup || { record "${name}" FAIL "(ROS environment)"; return; }
  for ((i = 1; i <= repeat; i++)); do
    log="${logs}/${name}.log"
    if [[ ${repeat} -gt 1 ]]; then
      log="${logs}/${name}.${i}.log"
      echo "== ${name}, run ${i} of ${repeat}: rostest ${pkg} $*"
    else
      echo "== ${name}: rostest ${pkg} $*"
    fi
    if ROS_LOG_DIR="${logs}/${name}.ros" rostest "${pkg}" "$@" >"${log}" 2>&1; then
      passed=$((passed + 1))
    else
      tail -n 30 "${log}"
      fall="$(fall_in "${log}")"
      if [[ -n "${fall}" ]]; then falls=$((falls + 1)); fi
    fi
  done
  if [[ ${repeat} -gt 1 ]]; then
    note="${passed}/${repeat} passed"
    if [[ ${falls} -gt 0 ]]; then note+=", ${falls} with a fall"; fi
    if [[ ${passed} -eq ${repeat} ]]; then
      record "${name}" PASS "(${note})"
    else
      record "${name}" FAIL "(${note}; ${logs}/${name}.*.log)"
    fi
  elif [[ ${passed} -eq 1 ]]; then
    record "${name}" PASS
  else
    record "${name}" FAIL "(${fall:+${fall}; }${log})"
  fi
}

# downloaded <name> <robot> [planner]: whether a legged mission can run; if
# not, it is recorded as skipped. The planner is cmu when not given
downloaded() {
  if [[ ! -d "${cache}/$2" ]]; then
    record "$1" SKIP "(not downloaded: ./scripts/setup_mujoco_env.sh --$2)"
    return 1
  fi
  if [[ "${3:-cmu}" != cmu ]]; then return 0; fi
  if [[ ! -f "${STAR_NAV_CMU_PATHS_DIR:-${cache}/cmu_paths}/correspondences.txt" ]]; then
    record "$1" SKIP "(no paths: ./scripts/fetch_cmu_paths.sh)"
    return 1
  fi
}

# ros2_ready <name>: whether a step in the ROS 2 container can run; if not,
# it is recorded as skipped
ros2_ready() {
  if ! docker image inspect "${ros2_image}" >/dev/null 2>&1; then
    record "$1" SKIP "(no ROS 2: docker pull ${ros2_image})"
    return 1
  fi
}

# ros2_mission <name>: the Lite3's mission with the lite planner under ROS 2,
# ${repeat} times. The simulator runs here and is new for each run; the
# nodes run in the ROS 2 container, on this computer's network, in the ROS
# domain of the other mission steps (47, unless ROS_DOMAIN_ID is set)
ros2_mission() {
  local name="$1" i j log sim container="star_nav_${1}_$$" passed=0 note
  for ((i = 1; i <= repeat; i++)); do
    log="${logs}/${name}.log"
    if [[ ${repeat} -gt 1 ]]; then
      log="${logs}/${name}.${i}.log"
      echo "== ${name}, run ${i} of ${repeat}: ros2_mission.sh --mission in ${ros2_image}"
    else
      echo "== ${name}: ros2_mission.sh --mission in ${ros2_image}"
    fi
    "${repo}/star_nav_bringup/scripts/mujoco_sim.sh" --robot lite3 --world house \
      --map-size 50 50 --sensor lidar --no-viewer >"${log%.log}.sim.log" 2>&1 &
    sim=$!
    active_sim="${sim}"
    active_container="${container}"
    for ((j = 0; j < 150; j++)); do
      if grep -q "ZeroMQ:" "${log%.log}.sim.log" || ! kill -0 "${sim}" 2>/dev/null; then break; fi
      sleep 0.2
    done
    if ! grep -q "ZeroMQ:" "${log%.log}.sim.log"; then
      echo "The simulator did not start (is another one running?):"
      tail -n 5 "${log%.log}.sim.log"
    elif waited "${log}" timeout -k 10 1200 docker run --rm --name "${container}" \
        --network host -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-47}" \
        -v "${repo}:/star-nav:ro" "${ros2_image}" \
        /star-nav/planner/lite/test/ros2_mission.sh --mission; then
      passed=$((passed + 1))
    else
      tail -n 30 "${log}"
    fi
    stop_active
  done
  if [[ ${repeat} -gt 1 ]]; then
    note="${passed}/${repeat} passed"
    if [[ ${passed} -eq ${repeat} ]]; then
      record "${name}" PASS "(${note})"
    else
      record "${name}" FAIL "(${note}; ${logs}/${name}.*.log)"
    fi
  elif [[ ${passed} -eq 1 ]]; then
    record "${name}" PASS
  else
    record "${name}" FAIL "(${log})"
  fi
}

# ros2_build <name>: the workspace built under ROS 2, once in a run of this
# script: a later step runs what the first one built. Not built: <name> is
# recorded as skipped (no Docker) or failed
ros2_built=0
ros2_build() {
  if [[ ${ros2_built} -eq 1 ]]; then return 0; fi
  if ! docker info >/dev/null 2>&1; then
    record "$1" SKIP "(no ROS 2: Docker is not there)"
    return 1
  fi
  echo "== build-ros2: scripts/ros2/run.sh build ${ros2_packages[*]}"
  if "${repo}/scripts/ros2/run.sh" build "${ros2_packages[@]}" >"${logs}/build-ros2.log" 2>&1; then
    ros2_built=1
  else
    tail -n 30 "${logs}/build-ros2.log"
    record "$1" FAIL "(the ROS 2 build: ${logs}/build-ros2.log)"
    return 1
  fi
}

# ros2_run <name> <command...>: a command in the ROS 2 container, in the
# built workspace (/ws; the repository is /ws/src/star-nav there)
ros2_run() {
  local name="$1"
  shift
  ros2_build "${name}" || return
  run "${name}" "${repo}/scripts/ros2/run.sh" "$@"
}

# ros2_smoke <name> <test file> [args...]: a mission test under ROS 2,
# ${repeat} times. The simulator is the one the test's launch file would
# start; it runs here and is new for each run. The nodes and the test run in
# the ROS 2 container, on this computer's network, in a ROS domain of their
# own (47, unless ROS_DOMAIN_ID is set): ROS 2 nodes that run here for
# another reason do not reach the test.
# ROS2_SIM=nodes: the test's simulator is ROS nodes of its launch file (the
# lightweight simulator), and nothing is started here
# SMOKE_PKG: the package of the test file, when not star_nav_bringup
ros2_smoke() {
  local name="$1" i j log sim="" sim_args passed=0 falls=0 fall note
  local pkg="${SMOKE_PKG:-star_nav_bringup}"
  local here="${ROS2_SIM:-here}" given=(start_sim:=false) docker_args="--name star_nav_${name}_$$"
  shift
  ros2_build "${name}" || return
  # The CMU planner's paths, where they are (Docker would make the folder)
  if [[ -d "${cmu_paths}" ]]; then
    docker_args+=" -v ${cmu_paths}:/cmu_paths:ro -e STAR_NAV_CMU_PATHS_DIR=/cmu_paths"
  fi
  if [[ "${here}" == nodes ]]; then
    given=()
  elif ! sim_args="$("${repo}/scripts/ros2/run.sh" python3 -m star_nav_ros.rostest \
      --args-of mujoco_sim.sh "${pkg}" "$@" 2>"${logs}/${name}.log")"; then
    record "${name}" FAIL "(${logs}/${name}.log)"
    return
  fi
  for ((i = 1; i <= repeat; i++)); do
    log="${logs}/${name}.log"
    if [[ ${repeat} -gt 1 ]]; then
      log="${logs}/${name}.${i}.log"
      echo "== ${name}, run ${i} of ${repeat}: star_nav_ros.rostest ${pkg} $* (ROS 2)"
    else
      echo "== ${name}: star_nav_ros.rostest ${pkg} $* (ROS 2)"
    fi
    if [[ "${here}" != nodes ]]; then
      # shellcheck disable=SC2086
      "${repo}/star_nav_bringup/scripts/mujoco_sim.sh" ${sim_args} >"${log%.log}.sim.log" 2>&1 &
      sim=$!
      active_sim="${sim}"
      for ((j = 0; j < 150; j++)); do
        if grep -q "ZeroMQ:" "${log%.log}.sim.log" || ! kill -0 "${sim}" 2>/dev/null; then break; fi
        sleep 0.2
      done
    fi
    active_container="star_nav_${name}_$$"
    if [[ "${here}" != nodes ]] && ! grep -q "ZeroMQ:" "${log%.log}.sim.log"; then
      echo "The simulator did not start (is another one running?):"
      tail -n 5 "${log%.log}.sim.log"
    elif STAR_NAV_ROS2_DOCKER="${docker_args}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-47}" \
        waited "${log}" timeout -k 10 1500 "${repo}/scripts/ros2/run.sh" \
        python3 -m star_nav_ros.rostest "${pkg}" "$@" "${given[@]}"; then
      passed=$((passed + 1))
    else
      tail -n 30 "${log}"
      # The robot's fall is in the simulator's log here
      fall="$(fall_in "${log%.log}.sim.log")"
      if [[ -n "${fall}" ]]; then falls=$((falls + 1)); fi
    fi
    stop_active
  done
  if [[ ${repeat} -gt 1 ]]; then
    note="${passed}/${repeat} passed"
    if [[ ${falls} -gt 0 ]]; then note+=", ${falls} with a fall"; fi
    if [[ ${passed} -eq ${repeat} ]]; then
      record "${name}" PASS "(${note})"
    else
      record "${name}" FAIL "(${note}; ${logs}/${name}.*.log)"
    fi
  elif [[ ${passed} -eq 1 ]]; then
    record "${name}" PASS
  else
    record "${name}" FAIL "(${fall:+${fall}; }${log})"
  fi
}

# grpc_ready <name>: whether a mission of the console can run; if not, it is
# recorded as skipped
grpc_ready() {
  if ! ros_setup; then
    record "$1" FAIL "(ROS environment)"
    return 1
  fi
  if ! python3 -c 'import grpc, grpc_tools' 2>/dev/null; then
    record "$1" SKIP "(no gRPC: sudo apt install python3-grpcio python3-grpc-tools)"
    return 1
  fi
}

for step in "${steps[@]}"; do
  group="$(group_of "${step}")"
  case "${step}" in
    lint)
      run lint lint
      ;;
    build)
      if ros_setup; then
        run build bash -c "cd '${ws}' && catkin_make"
        ros_ready=0
      else
        record build FAIL "(ROS environment)"
      fi
      ;;
    unit)
      if ros_setup; then
        run unit bash -c "cd '${ws}' && catkin_make run_tests_plan_env && catkin_test_results build/test_results/plan_env"
      else
        record unit FAIL "(ROS environment)"
      fi
      ;;
    launch)
      if ros_setup; then
        run launch python3 -B "${repo}/star_nav_bringup/test/test_planner_interface.py"
      else
        record launch FAIL "(ROS environment)"
      fi
      ;;
    pytest)
      if [[ -x "${python}" ]]; then
        run pytest "${python}" -m pytest "${repo}/mujoco_sim/tests" -q
      else
        record pytest FAIL "(no ${python}: ./scripts/setup_mujoco_env.sh)"
      fi
      ;;
    console-unit)
      # Without gRPC for Python, or without Node, it skips the tests that need it
      if ros_setup; then
        run console-unit python3 -B "${repo}/star_nav_console/test/test_console.py"
      else
        record console-unit FAIL "(ROS environment)"
      fi
      ;;
    ros-unit)
      if ros_setup; then
        run ros-unit bash -c "python3 -B '${repo}/utils/star_nav_ros/test/test_roslaunch.py' \
          && python3 -B '${repo}/utils/star_nav_ros/test/test_rviz.py'"
      else
        record ros-unit FAIL "(ROS environment)"
      fi
      ;;
    build-ros2)
      if ros2_build build-ros2; then record build-ros2 PASS; fi
      ;;
    launch-ros2)
      ros2_run launch-ros2 python3 -B /ws/src/star-nav/star_nav_bringup/test/test_planner_interface.py
      ;;
    console-unit-ros2)
      # The image has gRPC for Python and no Node: the test of the page's
      # codec is skipped there
      ros2_run console-unit-ros2 python3 -B /ws/src/star-nav/star_nav_console/test/test_console.py
      ;;
    rviz-ros2)
      ros2_run rviz-ros2 python3 -B /ws/src/star-nav/utils/star_nav_ros/test/test_rviz2.py
      ;;
    unit-ros2)
      ros2_run unit-ros2 bash -c "colcon test --packages-select plan_env --event-handlers console_direct+ && colcon test-result --test-result-base build/plan_env --verbose"
      ;;
    cmu-unit-ros2)
      ros2_run cmu-unit-ros2 bash -c "python3 -B /ws/src/star-nav/star_nav_bringup/test/test_turn_guard.py && python3 -B /ws/src/star-nav/star_nav_bringup/test/test_waypoint_router.py && python3 -B /ws/src/star-nav/star_nav_bringup/test/test_goal_ahead.py && python3 -B /ws/src/star-nav/star_nav_bringup/test/test_replay_check.py"
      ;;
    lite3-lite-smoke-ros2)
      if downloaded lite3-lite-smoke-ros2 lite3 lite; then
        ros2_smoke lite3-lite-smoke-ros2 lite3_smoke.test planner:=lite
      fi
      ;;
    lite3-ros2|t1-ros2|as2-ros2|g1-ros2)
      if downloaded "${step}" "${step%-ros2}"; then
        ros2_smoke "${step}" "${step%-ros2}_smoke.test"
      fi
      ;;
    fetch-ros2)
      ros2_run fetch-unit-ros2 python3 -B /ws/src/star-nav/star_nav_bringup/test/test_fetch_mission.py
      if downloaded fetch-ros2 g1; then
        ros2_smoke fetch-ros2 fetch_smoke.test
      fi
      ;;
    frontier-ros2)
      ros2_run frontier-unit-ros2 python3 -B /ws/src/star-nav/star_nav_bringup/test/test_frontier_map.py
      if downloaded frontier-ros2 lite3; then
        ros2_smoke frontier-ros2 frontier_smoke.test
      fi
      ;;
    sim)
      smoke sim sim_smoke.test
      ;;
    sim-ros2)
      ROS2_SIM=nodes ros2_smoke sim-ros2 sim_smoke.test
      ;;
    mujoco-ros2)
      ros2_smoke mujoco-depth-ros2 mujoco_smoke.test
      ros2_smoke mujoco-lidar-ros2 mujoco_smoke.test sensor:=lidar
      ;;
    mujoco-depth-ros2)
      ros2_smoke mujoco-depth-ros2 mujoco_smoke.test
      ;;
    mujoco-lidar-ros2)
      ros2_smoke mujoco-lidar-ros2 mujoco_smoke.test sensor:=lidar
      ;;
    mujoco-frontier-ros2)
      ros2_smoke mujoco-frontier-ros2 mujoco_frontier_smoke.test
      ;;
    console-sim)
      if grpc_ready console-sim; then
        SMOKE_PKG=star_nav_console smoke console-sim console_sim_smoke.test
      fi
      ;;
    console-lite3)
      if downloaded console-lite3 lite3 && grpc_ready console-lite3; then
        SMOKE_PKG=star_nav_console smoke console-lite3 console_lite3_smoke.test
      fi
      ;;
    console-sim-ros2)
      SMOKE_PKG=star_nav_console ROS2_SIM=nodes ros2_smoke console-sim-ros2 console_sim_smoke.test
      ;;
    console-lite3-ros2)
      if downloaded console-lite3-ros2 lite3; then
        SMOKE_PKG=star_nav_console ros2_smoke console-lite3-ros2 console_lite3_smoke.test
      fi
      ;;
    mujoco)
      smoke mujoco-depth mujoco_smoke.test
      smoke mujoco-lidar mujoco_smoke.test sensor:=lidar
      ;;
    mujoco-depth)
      smoke mujoco-depth mujoco_smoke.test
      ;;
    mujoco-lidar)
      smoke mujoco-lidar mujoco_smoke.test sensor:=lidar
      ;;
    mujoco-frontier)
      smoke mujoco-frontier mujoco_frontier_smoke.test
      ;;
    cmu-unit)
      if ros_setup; then
        run cmu-unit bash -c "python3 -B '${repo}/star_nav_bringup/test/test_turn_guard.py' && python3 -B '${repo}/star_nav_bringup/test/test_waypoint_router.py' && python3 -B '${repo}/star_nav_bringup/test/test_goal_ahead.py' && python3 -B '${repo}/star_nav_bringup/test/test_replay_check.py'"
      else
        record cmu-unit FAIL "(ROS environment)"
      fi
      ;;
    lite-unit)
      # test_convert.py needs ROS's messages; the other two nothing of ROS
      if ros_setup; then
        run lite-unit bash -c "set -e; for t in test_core test_node test_convert; do python3 -B '${repo}'/planner/lite/test/\$t.py; done"
      else
        record lite-unit FAIL "(ROS environment)"
      fi
      ;;
    lite-ros2)
      if ros2_ready lite-ros2; then
        run lite-ros2 docker run --rm -v "${repo}:/star-nav:ro" "${ros2_image}" \
          /star-nav/planner/lite/test/ros2_mission.sh
      fi
      ;;
    lite3-lite-ros2)
      if downloaded lite3-lite-ros2 lite3 lite && ros2_ready lite3-lite-ros2; then
        ros2_mission lite3-lite-ros2
      fi
      ;;
    lite3|t1|as2|g1)
      if downloaded "${step}" "${step}"; then
        smoke "${step}" "${step}_smoke.test"
      fi
      ;;
    lite3-lite)
      if downloaded lite3-lite lite3 lite; then
        smoke lite3-lite lite3_smoke.test planner:=lite
      fi
      ;;
    fetch)
      run fetch-unit python3 -B "${repo}/star_nav_bringup/test/test_fetch_mission.py"
      if downloaded fetch g1; then
        smoke fetch fetch_smoke.test
      fi
      ;;
    frontier)
      run frontier-unit python3 -B "${repo}/star_nav_bringup/test/test_frontier_map.py"
      if downloaded frontier lite3; then
        smoke frontier frontier_smoke.test
      fi
      ;;
    *)
      echo "Unknown step: ${step}" >&2
      record "${step}" FAIL "(unknown step)"
      ;;
  esac
done

echo
echo "== Summary"
for group in common aerial legged; do
  shown=0
  for i in "${!results[@]}"; do
    if [[ "${result_groups[$i]}" != "${group}" ]]; then continue; fi
    if [[ ${shown} -eq 0 ]]; then echo "${group}"; shown=1; fi
    echo "  ${results[$i]}"
  done
done
exit ${failed}
