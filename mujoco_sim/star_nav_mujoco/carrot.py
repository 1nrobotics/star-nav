"""A base for a robot whose policy follows its hands, not a velocity.

A whole-body controller takes the path of the hands and walks as far as they
need it. ``Carrot`` turns a velocity into such a path: it carries the hands
along, always at the same place in front of the body
(``robots/as2.py``, ``robots/g1.py``).
"""

from __future__ import annotations

import math

import numpy as np


class Carrot:
  """A point on the floor that moves at the commanded velocity.

  The body trails it, and trails more the harder a command is to follow; a
  hand carried exactly above the point would be reached with the arm alone.
  So the hand is put farther ahead by the error, times ``PULL`` in place
  and ``LEAD`` in heading. The point waits for a body that falls behind
  more than ``LEASH``.
  """

  PULL = 2.0
  LEAD = 2.0
  LEASH = 0.15  # m
  LEASH_YAW = 0.8  # rad
  SPEED_UP = (1.0, 1.0, 2.0)  # m/s^2, m/s^2, rad/s^2
  RISE_TIME = 0.3  # s, over which the ground's height is averaged

  def __init__(self, base, ground: float):
    self.x, self.y, self.yaw = base
    self.ground = ground
    self._twist = np.zeros(3)
    self._error = (0.0, 0.0, 0.0)

  def step(self, twist, base, ground: float, dt: float) -> None:
    """Moves on by ``dt``; ``base`` is the body's x, y and heading."""
    most = np.array(self.SPEED_UP) * dt
    self._twist = self._twist + np.clip(twist - self._twist, -most, most)
    here = self._pose(dt)
    away = np.array(here[:2]) - base[:2]
    away *= min(1.0, self.LEASH / max(float(np.hypot(*away)), 1e-9))
    turn = math.remainder(here[2] - base[2], 2.0 * math.pi)
    turn = min(max(turn, -self.LEASH_YAW), self.LEASH_YAW)
    self.x, self.y = base[0] + away[0], base[1] + away[1]
    self.yaw = base[2] + turn
    self._error = (*away, turn)
    self.ground += (ground - self.ground) * dt / self.RISE_TIME

  def _pose(self, t: float):
    fwd, side, turn = self._twist
    mid = self.yaw + 0.5 * turn * t
    c, s = math.cos(mid), math.sin(mid)
    return (self.x + (c * fwd - s * side) * t,
            self.y + (s * fwd + c * side) * t, self.yaw + turn * t)

  def frame(self, t: float) -> np.ndarray:
    """The level frame (4 x 4) that carries the hand, ``t`` seconds on."""
    x, y, yaw = self._pose(t)
    x += self.PULL * self._error[0]
    y += self.PULL * self._error[1]
    yaw += self.LEAD * self._error[2]
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, self.ground],
                     [0, 0, 0, 1.0]])
