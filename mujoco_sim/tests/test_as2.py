"""Tests for the AS2 quadruped with its arm.

The tests of the point that leads the hand always run. The walking and sensor
tests need the downloaded model and policy (``star-nav-mujoco --fetch as2``)
and onnxruntime; they are skipped without them.
"""

import math
import os

os.environ.setdefault('MUJOCO_GL', 'egl')

import numpy as np
import pytest

from star_nav_mujoco import carrot
from star_nav_mujoco import lidar
from star_nav_mujoco import sim
from star_nav_mujoco import world
from star_nav_mujoco.robots import as2

import walkers


# -- the point that leads the hand (no assets needed) ---------------------------


def _lead(twist, seconds, base=(0.0, 0.0, 0.0), ground=0.0):
  """A carrot after ``seconds`` of ``twist`` with a body that stands still."""
  c = carrot.Carrot(base, 0.0)
  for _ in range(round(seconds / 0.02)):
    c.step(np.array(twist), base, ground, 0.02)
  return c


def test_carrot_stays_over_a_body_at_rest():
  base = (1.0, 2.0, 0.5)
  frame = _lead([0.0, 0.0, 0.0], 1.0, base).frame(0.4)
  np.testing.assert_allclose(frame[:3, 3], [1.0, 2.0, 0.0], atol=1e-9)
  assert math.atan2(frame[1, 0], frame[0, 0]) == pytest.approx(0.5)


def test_carrot_waits_for_a_body_that_is_stuck():
  c = _lead([0.5, 0.0, 0.5], 20.0)
  assert math.hypot(c.x, c.y) == pytest.approx(c.LEASH)
  assert c.yaw == pytest.approx(c.LEASH_YAW)


def test_carrot_starts_gently():
  # A sudden full command made the robot fall.
  c = _lead([0.6, 0.0, 0.0], 0.1)
  assert 0.0 < c.x < 0.6 * 0.1 / 2


def test_carrot_turns_the_short_way_across_half_a_turn():
  base = (0.0, 0.0, math.pi - 0.01)
  c = _lead([0.0, 0.0, 0.5], 1.0, base)
  assert 0.0 < math.remainder(c.yaw - base[2], 2 * math.pi) <= c.LEASH_YAW


def test_carrot_follows_the_ground():
  assert _lead([0.0, 0.0, 0.0], 3.0, ground=0.2).frame(0.0)[2, 3] == (
      pytest.approx(0.2, abs=1e-3))


# -- simulation (needs the downloaded robot) ------------------------------------


_walker = walkers.Walker(as2)
needs_as2 = _walker.needs_assets
_robot = _walker.robot


def _drive(s, twist, seconds):
  """Sends ``twist``; returns how far the robot turned (rad)."""
  base = s.controller.locomotion.base
  turned, last = 0.0, base()[2]
  for _ in range(round(seconds / 0.1)):
    assert s.set_velocity(twist)  # keep it fresh (cmd_timeout)
    s.step(int(0.1 / as2.TIMESTEP))
    yaw = base()[2]
    turned += math.remainder(yaw - last, 2 * math.pi)
    last = yaw
  return turned


@needs_as2
def test_stands_on_a_zero_command():
  s = _robot([])
  s.step(int(3.0 / as2.TIMESTEP))
  assert s.pos[2] == pytest.approx(as2.STAND_HEIGHT, abs=0.03)
  assert np.hypot(*s.pos[:2]) < 0.05
  assert not s.fallen and s.contact_steps == 0
  s.close()


@needs_as2
def test_follows_a_velocity_command_and_stands_when_it_stops():
  s = _robot([])
  assert not s.set_velocity([float('nan'), 0.0, 0.0])
  _drive(s, [0.5, 0.0, 0.0], 2.0)
  before = s.pos
  _drive(s, [0.5, 0.0, 0.0], 4.0)
  assert np.hypot(*(s.pos - before)[:2]) == pytest.approx(2.0, abs=0.2)
  # No more commands: it stands where it is.
  s.step(int(2.0 / as2.TIMESTEP))
  rest = s.pos
  s.step(int(2.0 / as2.TIMESTEP))
  assert np.hypot(*(s.pos - rest)[:2]) < 0.05
  assert not s.fallen and s.contact_steps == 0
  s.close()


@needs_as2
@pytest.mark.parametrize('turn', [0.6, -0.6])
def test_turns_on_the_spot(turn):
  # Without Carrot's lead the arm alone follows the hand.
  s = _robot([])
  _drive(s, [0.0, 0.0, turn], 2.0)
  start = s.pos
  assert _drive(s, [0.0, 0.0, turn], 5.0) == pytest.approx(5.0 * turn, rel=0.2)
  assert np.hypot(*(s.pos - start)[:2]) < 0.8  # it slides about 0.15 m/s
  assert not s.fallen
  s.close()


@needs_as2
def test_keeps_its_feet_when_the_turn_is_reversed():
  s = _robot([])
  for i in range(8):
    _drive(s, [0.6 * (i % 2), 0.0, 0.8 * (-1) ** i], 1.5)
  assert not s.fallen
  s.close()


@needs_as2
def test_obstacle_contact_is_counted_but_not_the_floor():
  pillar = world.Obstacle(world.PILLAR, 1.2, 0.0, 0.0, 0.15, 1.0, 0.0)
  s = _robot([pillar])
  _drive(s, [0.4, 0.0, 0.0], 5.0)
  assert s.contact_steps > 0
  s.close()


@needs_as2
def test_sensors_do_not_see_the_robot():
  s = sim.Simulator(sim.SimConfig(
      world=world.WorldConfig(size_x=10, size_y=10),
      start=(0.0, 0.0, as2.STAND_HEIGHT), robot='as2',
      lidar=lidar.LidarConfig()), obstacles=[])
  s.step(int(1.0 / as2.TIMESTEP))
  scan = s.scan_lidar()
  # Only the floor: the nearest return is the floor at -22.5 deg.
  nearest = np.linalg.norm(scan.points, axis=1).min()
  assert nearest > 0.9 * scan.pos[2] / math.sin(math.radians(22.5))
  depth = s.render_depth()
  assert depth.image_mm[depth.image_mm > 0].min() > 300
  s.close()
