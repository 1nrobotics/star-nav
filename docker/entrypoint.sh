#!/usr/bin/env bash
# Entry point of the Star Nav image. docker-compose.yml has a service for
# each use.
#
#   entrypoint.sh <robot> [roslaunch arguments]   a simulation
#   entrypoint.sh test [arguments]                ./scripts/run_local_tests.sh
#   entrypoint.sh [command...]                    a command with ROS set up
#                                                 (default: bash)
#
# <robot> is lite3, t1, quadrotor (MuJoCo) or quadrotor-kinematic. A
# simulation shows itself in a browser on the host: the MuJoCo simulator's
# viewer on port 8080, and RViz on port 6080 (a desktop inside the
# container, served by noVNC). The mission starts by itself.
#
#   RVIZ=1         RViz as well; RVIZ=0: no RViz. Default: only for
#                  quadrotor-kinematic, which has no viewer of its own.
#                  RViz is drawn without a GPU: two to three processor
#                  cores.
#   START=manual   wait with the mission: start it with RViz's Start
#                  Exploration button or ./scripts/trigger_exploration.sh

set -eo pipefail

source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
cd /catkin_ws/src

viewer=1
case "${1:-}" in
  lite3) launch=exploration_lite3.launch ;;
  t1) launch=exploration_t1.launch ;;
  quadrotor) launch=exploration_mujoco.launch ;;
  quadrotor-kinematic) launch=exploration_sim.launch; viewer=0 ;;
  test)
    shift
    exec ./scripts/run_local_tests.sh "$@"
    ;;
  "") exec bash ;;
  *) exec "$@" ;;
esac
robot="$1"
shift

rviz="${RVIZ:-auto}"
if [[ "${rviz}" == auto ]]; then
  rviz=$((1 - viewer))
fi
if [[ "${rviz}" == 1 ]]; then
  # Software rendering takes every core it finds: four threads are enough.
  export LP_NUM_THREADS="${LP_NUM_THREADS:-4}"
  # An X server that is a VNC server, reachable only inside the container;
  # websockify serves noVNC's page and passes the connection on.
  export DISPLAY=:1
  Xvnc "${DISPLAY}" -geometry "${RVIZ_SIZE:-1600x900}" -depth 24 \
    -SecurityTypes None -localhost -AlwaysShared >/tmp/xvnc.log 2>&1 &
  for _ in $(seq 50); do
    [[ -S /tmp/.X11-unix/X1 ]] && break
    sleep 0.1
  done
  openbox >/tmp/openbox.log 2>&1 &
  websockify --web /usr/share/novnc 6080 localhost:5901 >/tmp/novnc.log 2>&1 &
  use_rviz=true
else
  use_rviz=false
fi

# where_to_look: the addresses on the host, after roslaunch's long list of
# parameters
where_to_look() {
  echo "============================================================"
  echo " Star Nav: ${robot}"
  if [[ ${viewer} -eq 1 ]]; then
    echo "   simulator   http://localhost:${VIEWER_PORT:-8080}"
  fi
  if [[ "${rviz}" == 1 ]]; then
    echo "   RViz        http://localhost:${RVIZ_PORT:-6080}"
  fi
  if [[ "${START:-auto}" == auto ]]; then
    echo "   The mission has started."
  else
    echo "   Start the mission, from a second terminal:"
    echo "   docker compose exec ${robot} ./scripts/trigger_exploration.sh"
    if [[ "${rviz}" == 1 ]]; then
      echo "   or with RViz's Start Exploration button."
    fi
  fi
  echo "============================================================"
}

(
  if [[ "${START:-auto}" == auto ]]; then
    ./scripts/trigger_exploration.sh --wait >/dev/null
  else
    until timeout 5 rostopic echo -n 1 /exploration/state >/dev/null 2>&1; do
      sleep 1
    done
  fi
  where_to_look
) &

# The nodes' messages line by line: the output is not a terminal.
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1
exec roslaunch star_nav_bringup "${launch}" use_rviz:="${use_rviz}" "$@"
