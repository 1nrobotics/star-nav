#!/usr/bin/env bash
# Generates a house for the walking robots (--world rooms) and prints it as
# one line of JSON; exits non-zero when a house does not pass its check.
#
#   skills/room-worlds/scripts/generate.sh --seed 7            # one house
#   skills/room-worlds/scripts/generate.sh --seed 7 --ascii    # drawn as text
#   skills/room-worlds/scripts/generate.sh --seed 7 --png /tmp/house7.png
#   skills/room-worlds/scripts/generate.sh --seeds 1-200       # a range
#
# The options are those of python -m star_nav_mujoco.rooms (--help lists
# them). Needs ./scripts/setup_mujoco_env.sh; no ROS, no robot download.

set -euo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
python="${MUJOCO_SIM_PYTHON:-${repo}/mujoco_sim/.venv/bin/python}"
if [[ ! -x "${python}" ]]; then
  echo "{\"error\": \"no ${python}: run ./scripts/setup_mujoco_env.sh\"}"
  exit 2
fi
cd "${repo}/mujoco_sim"
exec "${python}" -m star_nav_mujoco.rooms "$@"
