"""Tests for the G1 humanoid with grippers and for the fetch demo.

They need the downloaded model and policy (``star-nav-mujoco --fetch g1``)
and onnxruntime, and are skipped without them.
"""

import math
import os

os.environ.setdefault('MUJOCO_GL', 'egl')

import numpy as np
import pytest

from star_nav_mujoco import fetch
from star_nav_mujoco import lidar
from star_nav_mujoco import sim
from star_nav_mujoco import world
from star_nav_mujoco.robots import g1

import walkers


_walker = walkers.Walker(g1)
needs_g1 = _walker.needs_assets
_robot = _walker.robot


def _drive(s, twist, seconds):
  """Sends ``twist``; returns how far the robot turned (rad)."""
  base = s.controller.locomotion.base
  turned, last = 0.0, base()[2]
  for _ in range(round(seconds / 0.1)):
    assert s.set_velocity(twist)  # keep it fresh (cmd_timeout)
    s.step(int(0.1 / g1.TIMESTEP))
    yaw = base()[2]
    turned += math.remainder(yaw - last, 2 * math.pi)
    last = yaw
  return turned


# -- no robot needed ------------------------------------------------------------


def test_a_glide_starts_and_ends_at_its_poses():
  a = np.stack([np.eye(4)] * 2)
  b = a.copy()
  b[:, :3, 3] = [0.3, 0.1, 0.2]
  glide = g1.Glide(1.0, a, b, 2.0)
  np.testing.assert_allclose(glide.at(0.0), a, atol=1e-12)
  np.testing.assert_allclose(glide.at(9.0), b, atol=1e-12)
  half = glide.at(2.0)
  np.testing.assert_allclose(half[:, :3, 3], b[:, :3, 3] / 2, atol=1e-12)


def test_the_carried_palms_mirror_each_other():
  left, right = g1.carried()
  for palm in left, right:
    np.testing.assert_allclose(palm[:3, :3] @ palm[:3, :3].T, np.eye(3), atol=1e-9)
    assert np.linalg.det(palm[:3, :3]) == pytest.approx(1.0)
  np.testing.assert_allclose(left[:3, 3] * [1, -1, 1], right[:3, 3])


def test_layouts_repeat_and_differ():
  assert fetch.layout(3) == fetch.layout(3) != fetch.layout(4)


# -- simulation -----------------------------------------------------------------


@needs_g1
def test_stands_on_a_zero_command():
  s = _robot([])
  s.step(int(4.0 / g1.TIMESTEP))
  assert s.pos[2] == pytest.approx(g1.STAND_HEIGHT, abs=0.05)
  assert np.hypot(*s.pos[:2]) < 0.1
  assert not s.fallen and s.contact_steps == 0
  s.close()


@needs_g1
@pytest.mark.parametrize('twist', [(0.5, 0.0, 0.0), (0.0, 0.3, 0.0)])
def test_follows_a_velocity_command_and_stands_when_it_stops(twist):
  s = _robot([])
  _drive(s, twist, 4.0)
  before = s.pos
  _drive(s, twist, 4.0)
  assert np.hypot(*(s.pos - before)[:2]) == pytest.approx(
      4.0 * np.linalg.norm(twist), rel=0.15)
  s.step(int(2.0 / g1.TIMESTEP))  # no more commands
  rest = s.pos
  s.step(int(2.0 / g1.TIMESTEP))
  assert np.hypot(*(s.pos - rest)[:2]) < 0.06
  assert not s.fallen and s.contact_steps == 0
  s.close()


@needs_g1
@pytest.mark.parametrize('turn', [0.6, -0.6])
def test_turns_on_the_spot(turn):
  # Without Carrot's lead the waist and the arms alone turn.
  s = _robot([])
  _drive(s, [0.0, 0.0, turn], 4.0)
  assert _drive(s, [0.0, 0.0, turn], 4.0) == pytest.approx(4.0 * turn, rel=0.2)
  assert not s.fallen
  s.close()


@needs_g1
def test_sensors_do_not_see_the_robot():
  s = sim.Simulator(sim.SimConfig(
      world=world.WorldConfig(size_x=10, size_y=10),
      start=(0.0, 0.0, g1.STAND_HEIGHT), robot='g1',
      lidar=lidar.LidarConfig()), obstacles=[])
  s.step(int(1.0 / g1.TIMESTEP))
  scan = s.scan_lidar()
  nearest = np.linalg.norm(scan.points, axis=1).min()
  assert nearest > 0.9 * scan.pos[2] / math.sin(math.radians(50))
  s.close()


@needs_g1
def test_takes_the_bottle_from_table_to_table():
  result = fetch.Fetch(100).do()
  assert result['problem'] is None
  assert result['off_mm'] < 30
  assert not result['touched']  # neither table, nor the bottle but the pads


@needs_g1
def test_a_grasp_beside_the_bottle_is_a_failure():
  run = fetch.Fetch(100)
  run.noise = np.array([0.0, 0.0, 0.25])  # sees it above where it is
  result = run.do()
  assert result['problem'].startswith('take:')
