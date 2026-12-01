"""Robot models and policies that are downloaded, not committed.

Each robot's files come from its upstream repository at a pinned commit and
live in ``~/.cache/star_nav/<robot>`` (or ``$STAR_NAV_<ROBOT>_DIR``).
"""

from __future__ import annotations

import hashlib
import os
import pathlib
import time
import urllib.error
import urllib.request


class MissingAssets(RuntimeError):
  pass


def directory(robot: str) -> pathlib.Path:
  env = os.environ.get(f'STAR_NAV_{robot.upper()}_DIR')
  if env:
    return pathlib.Path(env).expanduser()
  return pathlib.Path('~/.cache/star_nav', robot).expanduser()


def github(repo: str, commit: str) -> str:
  """Base URL of the files of ``repo`` at ``commit``."""
  return f'https://raw.githubusercontent.com/{repo}/{commit}'


def download(url: str, dest: pathlib.Path, sha256: str | None = None,
             tries: int = 3, pause: float = 2.0) -> None:
  """Downloads ``url`` to ``dest``; with ``sha256``, checks the file.

  A connection that fails is tried again, ``tries`` times in all; an answer
  that the file is not there (HTTP 4xx) is not.
  """
  dest.parent.mkdir(parents=True, exist_ok=True)
  tmp = dest.with_suffix(dest.suffix + '.part')
  for attempt in range(1, tries + 1):
    try:
      with urllib.request.urlopen(url, timeout=60) as r, open(tmp, 'wb') as f:
        while chunk := r.read(1 << 20):
          f.write(chunk)
      break
    except OSError as e:
      refused = isinstance(e, urllib.error.HTTPError) and e.code < 500
      if refused or attempt == tries:
        raise
      time.sleep(pause * attempt)
  if sha256 is not None:
    digest = hashlib.sha256(tmp.read_bytes()).hexdigest()
    if digest != sha256:
      tmp.unlink()
      raise RuntimeError(f'{dest.name}: unexpected sha256 {digest}')
  tmp.replace(dest)
