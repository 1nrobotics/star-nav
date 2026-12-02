"""What the tests of the walking robots share (test_lite3.py, test_t1.py)."""

import math

import numpy as np
import pytest

from star_nav_mujoco import commands
from star_nav_mujoco import sim
from star_nav_mujoco import world


class Walker:
  """Simulations of one walking robot; ``module`` is robots.lite3 or robots.t1."""

  def __init__(self, module):
    self.module = module
    self.name = module.__name__.rsplit('.', 1)[-1]
    try:
      module.check_assets()
      missing = False
    except module.MissingAssets:
      missing = True
    self.needs_assets = pytest.mark.skipif(
        missing,
        reason=f'{self.name} not downloaded (star-nav-mujoco --fetch {self.name})')

  def robot(self, obstacles, **kw):
    """The robot at the centre of a 10 m world with ``obstacles``."""
    cfg = sim.SimConfig(world=world.WorldConfig(size_x=10, size_y=10),
                        start=(0.0, 0.0, self.module.STAND_HEIGHT),
                        robot=self.name, **kw)
    return sim.Simulator(cfg, obstacles=obstacles, render_depth=False)

  def go(self, s, x, y, yaw, seconds):
    cmd = commands.Setpoint(np.array([x, y, self.module.STAND_HEIGHT]),
                            np.zeros(3), np.zeros(3), yaw, 0.0)
    for _ in range(int(seconds / 0.1)):
      s.set_command(cmd)  # keep it fresh (cmd_timeout)
      s.step(int(0.1 / self.module.TIMESTEP))

  def house(self, start, yaw):
    """The robot in the house at ``start`` (x, y), facing ``yaw``."""
    cfg = sim.SimConfig(start=(start[0], start[1], self.module.STAND_HEIGHT),
                        robot=self.name, house=True)
    s = sim.Simulator(cfg, render_depth=False)
    s.data.qpos[3:7] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
    s.step(int(1.0 / self.module.TIMESTEP))
    return s

  def walk_y(self, s, y0, y1, speed, yaw):
    """Moves the setpoint along x = 1.5 (the terrain corridor) at ``speed``.

    Returns the greatest height the robot reached.
    """
    d = 1.0 if y1 > y0 else -1.0
    y, peak = y0, 0.0
    for _ in range(int(abs(y1 - y0) / speed / 0.02) + 300):
      y = min(y + d * speed * 0.02, y1) if d > 0 else max(y + d * speed * 0.02, y1)
      vel = np.array([0.0, d * speed if y != y1 else 0.0, 0.0])
      s.set_command(commands.Setpoint(
          np.array([1.5, y, self.module.STAND_HEIGHT]), vel, np.zeros(3), yaw,
          0.0))
      s.step(int(0.02 / self.module.TIMESTEP))
      peak = max(peak, s.pos[2])
    return peak
