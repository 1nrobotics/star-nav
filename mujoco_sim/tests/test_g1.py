"""Tests for the G1 humanoid with grippers and for the fetch demo.

They need the downloaded model and policy (``star-nav-mujoco --fetch g1``)
and onnxruntime, and are skipped without them.
"""

import math
import os

os.environ.setdefault('MUJOCO_GL', 'egl')

import mujoco
import numpy as np
import pytest

from star_nav_mujoco import fetch
from star_nav_mujoco import house
from star_nav_mujoco import lidar
from star_nav_mujoco import protocol
from star_nav_mujoco import sim
from star_nav_mujoco import tabletop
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


def test_the_resting_palms_mirror_each_other():
  left, right = g1.at_rest()
  for palm in left, right:
    np.testing.assert_allclose(palm[:3, :3] @ palm[:3, :3].T, np.eye(3), atol=1e-9)
    assert np.linalg.det(palm[:3, :3]) == pytest.approx(1.0)
  np.testing.assert_allclose(left[:3, 3] * [1, -1, 1], right[:3, 3])


def test_layouts_repeat_and_differ():
  assert fetch.layout(3) == fetch.layout(3) != fetch.layout(4)


def test_the_tables_in_the_house_stand_free():
  """Neither a table nor the place where the robot turns in front of it is in
  the furniture (house.py), and the two tables are apart."""
  furniture = [(c[0], c[1], max(h[0], h[-2] if kind == 'box' else h[0]))
               for kind, name, c, h, *_ in house.geoms()
               if not name and max(h[:2]) < 1.5]
  assert len(furniture) > 10
  for seed in range(200):
    task = tabletop.in_house(seed)
    assert task == tabletop.in_house(seed)
    for t in task.tables().values():
      assert tabletop.HEIGHTS[0] <= t.height <= tabletop.HEIGHTS[1]
      for deep in (0.0, 2 * tabletop.TOP[0]):
        for wide in (-tabletop.TOP[1], tabletop.TOP[1]):
          assert np.abs(t.point(deep, wide)[:2]).max() < 5.45  # the walls
      for x, y, reach in furniture:
        for place in t.point(tabletop.TOP[0], 0), t.point(-0.81, 0.17):
          assert math.dist(place[:2], (x, y)) > 0.6 + reach
    assert math.dist(task.source.point(0, 0)[:2], task.goal.point(0, 0)[:2]) > 1.5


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
@pytest.mark.parametrize('twist, reached', [
    ((0.5, 0.0, 0.0), 0.5),
    ((0.0, 0.3, 0.0), 0.24),  # Unitree's policy is slower to the side
])
def test_follows_a_velocity_command_and_stands_when_it_stops(twist, reached):
  s = _robot([])
  _drive(s, twist, 4.0)
  before = s.pos
  _drive(s, twist, 4.0)
  assert np.hypot(*(s.pos - before)[:2]) == pytest.approx(
      4.0 * reached, rel=0.15)
  s.step(int(2.0 / g1.TIMESTEP))  # no more commands
  rest = s.pos
  s.step(int(2.0 / g1.TIMESTEP))
  assert np.hypot(*(s.pos - rest)[:2]) < 0.06
  assert not s.fallen and s.contact_steps == 0
  s.close()


@needs_g1
@pytest.mark.parametrize('turn', [0.6, -0.6])
def test_turns_on_the_spot(turn):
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
def test_stands_and_walks_with_its_hands_held():
  s = _robot([])
  loco = s.controller.locomotion
  s.step(int(1.0 / g1.TIMESTEP))
  level = (1.0, 0.0, 0.0, 0.0)
  assert s.move_hands(False, 1.5, [
      protocol.Hand('left', np.array([0.263, 0.237, 0.85]), np.array(level)),
      protocol.Hand('right', np.array([0.263, -0.237, 0.85]), np.array(level))])
  s.step(int(5.0 / g1.TIMESTEP))
  assert loco.walks and loco.walking.carrying
  before = s.pos
  s.step(int(5.0 / g1.TIMESTEP))
  assert np.hypot(*(s.pos - before)[:2]) < 0.05  # it stands
  turned = _drive(s, [0.4, 0.0, 0.0], 5.0)
  assert np.hypot(*(s.pos - before)[:2]) > 1.5 and abs(turned) < 0.3
  held = loco.tips()[:, 2, 2]
  assert held.min() > math.cos(math.radians(8))  # a bottle stays upright
  _drive(s, [0.0, 0.0, 0.0], 3.0)
  # Beside the body again, and then the arms swing
  assert s.move_hands(False, 1.5, [])
  s.step(int(6.0 / g1.TIMESTEP))
  assert loco.walks and loco.walking.held is None
  _drive(s, [0.4, 0.0, 0.0], 3.0)
  assert not s.fallen and s.contact_steps == 0
  s.close()


@needs_g1
def test_the_arms_do_not_sway_with_the_body():
  """The hands swing along the way it walks, not from side to side."""
  s = _robot([])
  loco = s.controller.locomotion
  _drive(s, [0.5, 0.0, 0.0], 3.0)
  side, yaw = [], []
  for _ in range(100):
    s.set_velocity([0.5, 0.0, 0.0])
    s.step(int(0.04 / g1.TIMESTEP))
    x, y, heading = loco.base()
    off = loco.palms()[1, :2, 3] - [x, y]
    side.append(-math.sin(heading) * off[0] + math.cos(heading) * off[1])
    yaw.append(heading)
  assert np.ptp(side) < 0.03
  assert np.ptp(np.unwrap(yaw)) < math.radians(6)
  s.close()


def _fetch_sim():
  return sim.Simulator(sim.SimConfig(
      start=(0.0, 0.0, g1.STAND_HEIGHT), robot='g1', house=True,
      task=tabletop.in_house(1), lidar=lidar.LidarConfig()), render_depth=False)


@needs_g1
def test_moves_a_hand_to_a_goal_and_back():
  s = _fetch_sim()
  s.step(int(2.5 / g1.TIMESTEP))
  at_rest = {h.name: h.pos for h in s.hands()}
  goal = np.array([0.35, -0.2, 1.0])
  assert s.move_hands(True, 1.5, [protocol.Hand('right', goal)])
  s.step(int(2.5 / g1.TIMESTEP))
  left, right = s.hands()
  assert np.linalg.norm(right.pos - goal) < 0.03
  assert np.linalg.norm(left.pos - at_rest['left']) < 0.05
  # No hand named, in the body's frame: back beside the body, and it walks
  assert s.move_hands(False, 1.5, [])
  s.step(int(2.5 / g1.TIMESTEP))
  assert np.linalg.norm(s.hands()[1].pos - at_rest['right']) < 0.05
  _drive(s, [0.0, 0.3, 0.0], 3.0)
  assert s.pos[1] > 0.5
  assert not s.fallen and s.contact_steps == 0
  s.close()


@needs_g1
def test_opens_and_closes_a_gripper():
  s = _fetch_sim()
  s.step(int(0.5 / g1.TIMESTEP))
  assert s.hands()[1].opening == pytest.approx(0.095, abs=0.003)
  assert s.grip([protocol.Hand('right', opening=0.05)])
  s.step(int(1.0 / g1.TIMESTEP))
  left, right = s.hands()
  assert right.opening == pytest.approx(0.05, abs=0.003)
  assert left.opening == pytest.approx(0.095, abs=0.003)
  s.close()


@needs_g1
def test_refuses_a_bad_goal_for_the_hands():
  s = _fetch_sim()
  assert not s.move_hands(True, 1.0, [protocol.Hand('tail')])
  assert not s.move_hands(True, 1.0, [protocol.Hand('right', np.array([np.nan, 0, 1]))])
  assert not s.move_hands(True, 1.0, [protocol.Hand('right', quat=np.zeros(4))])
  assert not s.move_hands(True, math.inf, [protocol.Hand('right')])
  assert not s.grip([protocol.Hand('right', opening=math.nan)])
  s.close()


@needs_g1
def test_a_bottle_may_touch_the_tables_and_the_fingers_only():
  s = _fetch_sim()
  s.step(int(0.5 / g1.TIMESTEP))
  assert s.contact_steps == 0  # it stands on its table
  joint = s.model.jnt_qposadr[s.model.joint(s.model.body('bottle').jntadr[0]).id]
  s.data.qpos[joint:joint + 3] = [2.0, 3.0, tabletop.BOTTLE[1] + 0.02]
  s.step(int(0.5 / g1.TIMESTEP))
  assert s.contact_steps > 0  # on the floor
  s.close()


@needs_g1
def test_the_lidar_sees_the_tables_and_not_the_bottle():
  s = _fetch_sim()
  s.step(int(0.5 / g1.TIMESTEP))
  bottle = {g for g in range(s.model.ngeom)
            if s.model.geom_bodyid[g] == s.model.body('bottle').id}
  tables = {g for g in range(s.model.ngeom)
            if s.model.geom_bodyid[g] in (s.model.body('source_table').id,
                                          s.model.body('goal_table').id)}
  table = s.cfg.task.source
  s.data.qpos[:2] = table.point(-0.8, 0.0)[:2]
  mujoco.mj_forward(s.model, s.data)
  s.scan_lidar()
  hit = set(s.lidar._geom[s.lidar._geom >= 0])
  assert hit & tables and not hit & bottle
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
