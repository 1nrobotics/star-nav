#!/usr/bin/env bash
# Downloads the videos the project pages use from the "site-assets" release.
#
#   site/tools/fetch_videos.sh [DIR]      # default: site/assets
#
# The videos are not in git (see site/README.md). The release holds other
# media too (pull requests' videos); only the files that a page of site/
# names (assets/<name>.mp4) are fetched. A missing one is a warning: the page
# then shows the video's poster. Needs gh, logged in or with GH_TOKEN.

set -uo pipefail

site="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
dir="${1:-${site}/assets}"
mkdir -p "${dir}"

names=$(grep -ohE 'assets/[A-Za-z0-9._-]+\.(mp4|webm)' "${site}"/*.html | sed 's#^assets/##' | sort -u)
if [[ -z "${names}" ]]; then
  echo "no video is named by the pages"
  exit 0
fi
status=0
for name in ${names}; do
  if gh release download site-assets --pattern "${name}" --dir "${dir}" --clobber; then
    echo "fetched ${name}"
  else
    echo "::warning::${name} is not in the site-assets release; its page shows the poster"
    status=1
  fi
done
exit ${status}
