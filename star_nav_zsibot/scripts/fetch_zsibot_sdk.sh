#!/usr/bin/env bash
# Downloads Zhishen's L1 SDK (zsibot/genisom_L1_sdk, MIT): headers and a
# static library for x86_64 and for aarch64, no source.
#
# zsibot_link (../src/zsibot_link.cpp) is built with it. It comes from the
# vendor's repository at a pinned commit, the libraries are checked against
# known checksums, and it is not part of this repository.
#
#   star_nav_zsibot/scripts/fetch_zsibot_sdk.sh
#   STAR_NAV_ZSIBOT_SDK_DIR=/some/dir star_nav_zsibot/scripts/fetch_zsibot_sdk.sh
#
# Then build the workspace again: CMake looks for the SDK in the same place.

set -euo pipefail

commit="f7ccbf393e96f1205af8cce8070c5886f9641428"
url="https://github.com/zsibot/genisom_L1_sdk.git"
dest="${STAR_NAV_ZSIBOT_SDK_DIR:-${HOME}/.cache/star_nav/zsibot_sdk}"

files=(
  "lib/x86_64/libzsibot.a 6986ff8ab9dcf628a03972bbe986167dda8f3be7bf5478b70aa2b39dbbc23eaa"
  "lib/aarch64/libzsibot.a 54dad5ca1cf1202e355d8d907687b1424ac1f2f17a9692a6c0c8cd26066be1c6"
)

checked() {
  local entry name sum
  for entry in "${files[@]}"; do
    read -r name sum <<<"${entry}"
    if [[ ! -f "$1/${name}" ]] ||
       ! echo "${sum}  $1/${name}" | sha256sum --check --status; then
      echo "${name}: missing or unexpected checksum" >&2
      return 1
    fi
  done
  [[ -f "$1/include/zsibot_sdk/zsibot_api.h" ]]
}

if [[ -d "${dest}" ]] && checked "${dest}" 2>/dev/null; then
  echo "Already there: ${dest}"
  exit 0
fi
if [[ -e "${dest}" ]]; then
  echo "${dest} exists and is not this SDK: move it away first." >&2
  exit 1
fi

part="${dest}.part"
if [[ -e "${part}" ]]; then
  echo "${part} is left from an earlier run: remove it first." >&2
  exit 1
fi
mkdir -p "${part}"
git -C "${part}" init --quiet
git -C "${part}" fetch --quiet --depth 1 "${url}" "${commit}"
git -C "${part}" -c advice.detachedHead=false checkout --quiet FETCH_HEAD
if [[ "$(git -C "${part}" rev-parse HEAD)" != "${commit}" ]] || ! checked "${part}"; then
  echo "Not the expected SDK; not kept (${part})" >&2
  exit 1
fi
mv "${part}" "${dest}"
echo "Ready: ${dest}"
