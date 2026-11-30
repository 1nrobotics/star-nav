"""Tests for the closest-approach log (clearance.py; no ROS required)."""

import logging
import os

import mujoco

os.environ.setdefault('MUJOCO_GL', 'egl')

import numpy as np
import pytest

from star_nav_mujoco import clearance
from star_nav_mujoco import commands
from star_nav_mujoco import sim
from star_nav_mujoco import world

# A ball of 0.1 m that can be put anywhere, a pillar 0.2 m thick at x = 1 and
# a wall at y = 2.
_XML = """
<mujoco>
  <worldbody>
    <geom name="pillar" type="box" size="0.1 0.1 0.5" pos="1 0 0.5"/>
    <geom name="wall" type="box" size="3 0.05 0.5" pos="0 2 0.5"/>
    <body name="ball" mocap="true" pos="0 0 0.5">
      <geom name="ball" type="sphere" size="0.1"/>
    </body>
  </worldbody>
</mujoco>
"""


def _scene(limit=0.3, quiet=0.5):
  m = mujoco.MjModel.from_xml_string(_XML)
  d = mujoco.MjData(m)
  c = clearance.Clearance(m, [m.geom('ball').id],
                          [m.geom('pillar').id, m.geom('wall').id], limit,
                          rate=100.0, quiet=quiet)
  return m, d, c


def _put(m, d, c, t, x, y):
  d.time = t
  d.mocap_pos[0] = [x, y, 0.5]
  mujoco.mj_forward(m, d)
  return c.update(d, [x, y, 0.5], 0.0, 0.5, 0.0)


def test_a_pass_is_the_closest_moment_of_an_approach():
  m, d, c = _scene(quiet=3.0)
  ended = []
  # Past the pillar along y = 0.25: its face is at y = 0.1, the ball's
  # surface at 0.15, so 0.05 m at the closest.
  for i, x in enumerate(np.linspace(0.0, 2.0, 201)):
    ended += _put(m, d, c, 0.01 * i, x, 0.25)
  assert not ended  # still within the quiet time
  ended = _put(m, d, c, 5.0, 2.0, 0.25)  # 0.9 m from it
  assert [m.geom(p.obstacle).name for p in ended] == ['pillar']
  p = ended[0]
  assert p.distance == pytest.approx(0.05, abs=1e-3)
  assert p.pos[0] == pytest.approx(1.0, abs=0.11)  # anywhere along its face
  assert p.point[1] == pytest.approx(0.1, abs=1e-3)
  assert p.start < p.time < p.end


def test_nothing_beyond_the_limit():
  m, d, c = _scene(limit=0.3)
  for i, x in enumerate(np.linspace(0.0, 2.0, 21)):
    assert not _put(m, d, c, 0.1 * i, x, 0.6)  # 0.4 m from the pillar
  assert not c.flush()


def test_two_approaches_are_two_passes():
  m, d, c = _scene(quiet=0.5)
  _put(m, d, c, 0.0, 1.0, 0.30)
  _put(m, d, c, 0.1, 1.0, 1.00)  # away
  first = _put(m, d, c, 1.0, 1.0, 1.00)
  _put(m, d, c, 1.1, 1.0, 0.25)
  second = c.flush()
  assert [round(p.distance, 3) for p in first + second] == [0.1, 0.05]


def test_touching_is_a_distance_of_zero_or_less():
  m, d, c = _scene()
  _put(m, d, c, 0.0, 1.0, 0.15)
  assert c.flush()[0].distance <= 1e-6


def test_each_obstacle_has_its_own_pass():
  m, d, c = _scene(limit=2.0)
  _put(m, d, c, 0.0, 1.0, 1.0)
  assert sorted(m.geom(p.obstacle).name for p in c.flush()) == ['pillar', 'wall']


def test_simulator_logs_a_pass_by_a_pillar(caplog):
  pillar = world.Obstacle(world.PILLAR, 1.0, 0.8, 0.0, 0.4, 3.0, 0.0)
  s = sim.Simulator(sim.SimConfig(start=(0.0, 0.0, 1.0), near=0.5),
                    render_depth=False, obstacles=[pillar])
  try:
    assert s.model.geom('ground').id not in s._clearance.obstacle_geoms
    with caplog.at_level(logging.INFO, logger='star_nav_mujoco'):
      for i in range(1500):
        t = i * s.model.opt.timestep
        x = min(0.7 * t, 2.0)
        s.set_command(commands.Setpoint(np.array([x, 0.0, 1.0]),
                                        np.array([0.7 if x < 2.0 else 0.0, 0.0, 0.0])))
        s.step()
      s.close()
    near = [r.getMessage() for r in caplog.records if r.getMessage().startswith('Near at')]
    assert len(near) == 1
    distance = float(near[0].split(': ')[1].split(' m')[0])
    assert 0.0 < distance < 0.5
    assert s.contact_steps == 0
  finally:
    s.close()


def test_simulator_logs_nothing_unless_asked(caplog):
  s = sim.Simulator(sim.SimConfig(), render_depth=False, obstacles=[])
  assert s._clearance is None
  s.close()


def test_footprints_are_the_obstacles_from_above():
  m, d, c = _scene()
  mujoco.mj_forward(m, d)
  pillar, wall = clearance.footprints(m, d, c.obstacle_geoms)
  assert pillar == {'id': m.geom('pillar').id, 'type': 'box', 'xy': [1.0, 0.0],
                    'half': [0.1, 0.1], 'yaw': 0.0, 'z': [0.0, 1.0]}
  assert wall['xy'] == [0.0, 2.0] and wall['half'] == [3.0, 0.05]
