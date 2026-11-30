"""Tests for the generated houses (``--world rooms``; no ROS required)."""

import dataclasses
import json
import math
import os

import mujoco

os.environ.setdefault('MUJOCO_GL', 'egl')

import numpy as np
import pytest

from star_nav_mujoco import house
from star_nav_mujoco import rooms
from star_nav_mujoco import scene
from star_nav_mujoco import sim

SEEDS = range(1, 61)


@pytest.fixture(scope='module')
def plans():
  return [rooms.generate(rooms.Config(seed=seed)) for seed in SEEDS]


def test_a_seed_always_gives_the_same_house():
  a, b = rooms.generate(rooms.Config(seed=7)), rooms.generate(rooms.Config(seed=7))
  assert a.describe(full=True) == b.describe(full=True)
  assert a.xml() == b.xml()
  assert a.xml() != rooms.generate(rooms.Config(seed=8)).xml()


def test_only_the_walls_differ_between_robots():
  plan = rooms.generate(rooms.Config(seed=7))
  low, high = plan.geoms(1.0), plan.geoms(1.6)
  assert len(low) == len(high)
  for a, b in zip(low, high):
    if a[4] != house.WALL:
      assert a == b
    else:
      assert a[2][:2] == b[2][:2] and a[3][:2] == b[3][:2]
      assert b[3][2] == pytest.approx(0.8)


def test_every_house_passes_the_check(plans):
  for plan in plans:
    report = plan.report
    assert report['ok'], plan.cfg.seed
    assert report['unreached_m2'] == 0.0
    assert report['rooms'] == f'{len(plan.rooms)}/{len(plan.rooms)}'
    assert 2 <= len(plan.rooms) <= 4
    assert sum(r.rect.area for r in plan.rooms) == pytest.approx(121.0)
  # The rule places furniture so that the check has nothing to take out.
  assert sum(plan.removed + plan.attempt for plan in plans) == 0
  assert sum(plan.terrain is not None for plan in plans) >= 0.9 * len(plans)
  assert {len(plan.rooms) for plan in plans} == {2, 3, 4}


def test_doors_are_wide_and_no_wall_ends_in_one(plans):
  for plan in plans:
    cfg = plan.cfg
    for wall in plan.walls:
      assert wall.doors
      assert math.hypot(*cfg.start) == 0.0
      assert rooms._near(cfg.start, wall.axis, wall.c, wall.lo, wall.hi) >= cfg.start_clear
      for door in wall.doors:
        assert cfg.door[0] - 1e-6 <= door.hi - door.lo <= cfg.door[1] + 1e-6
        assert door.lo >= wall.lo + 0.5 - 1e-6 and door.hi <= wall.hi - 0.5 + 1e-6
      # Where another wall ends on this one.
      for other in plan.walls:
        if other.axis != wall.axis and wall.lo <= other.c <= wall.hi and \
            min(abs(other.lo - wall.c), abs(other.hi - wall.c)) < 1e-6:
          assert all(not d.lo - 0.4 < other.c < d.hi + 0.4 for d in wall.doors)


def test_furniture_keeps_the_gap_rule(plans):
  kinds = set()
  for plan in plans:
    cfg = plan.cfg
    gap = cfg.min_gap - 1e-6
    keep = [d.zone(1.0) for d in plan.doors]
    keep.append(rooms.Rect(-cfg.start_clear, -cfg.start_clear,
                           cfg.start_clear, cfg.start_clear))
    solid = [[] for _ in plan.rooms]
    if plan.terrain is not None:
      solid[plan.terrain.room].append(plan.terrain.rect)
      keep += plan.terrain.ends(1.0)
      floor = plan.rooms[plan.terrain.room].floor
      r = plan.terrain.rect
      assert floor.x0 <= r.x0 and r.x1 <= floor.x1 and floor.y0 <= r.y0 and r.y1 <= floor.y1
    for item in plan.items:
      kinds.add(item.kind)
      r, floor = item.rect, plan.rooms[item.room].floor
      for g in (r.x0 - floor.x0, floor.x1 - r.x1, r.y0 - floor.y0, floor.y1 - r.y1):
        assert abs(g) < 1e-6 or g >= gap, (plan.cfg.seed, item)
      assert not any(r.overlaps(k) for k in keep), (plan.cfg.seed, item)
      assert all(r.gap(s) >= gap for s in solid[item.room]), (plan.cfg.seed, item)
      solid[item.room].append(r)
  assert kinds == set(rooms.FURNITURE)


def test_the_check_finds_a_closed_door_and_a_closed_corner():
  plan = rooms.generate(rooms.Config(seed=3))
  door = plan.doors[0]
  # A cabinet across the doorway.
  across = dataclasses.replace(plan, items=plan.items + [rooms.Item(
      'cabinet', 0, door.zone(0.3, 0.0), rooms.WEST, 0.9)])
  report = rooms.check(across)
  assert not report['ok']
  assert report['doors'] != f'{len(plan.doors)}/{len(plan.doors)}'
  # Two cabinets that shut a corner of a room in.
  f = plan.rooms[0].floor
  corner = [rooms.Item('cabinet', 0, rooms.Rect(f.x0, f.y0 + 1.2, f.x0 + 1.6, f.y0 + 1.6),
                       rooms.WEST, 0.9),
            rooms.Item('cabinet', 0, rooms.Rect(f.x0 + 1.2, f.y0, f.x0 + 1.6, f.y0 + 1.2),
                       rooms.SOUTH, 0.9)]
  empty = dataclasses.replace(plan, items=[], terrain=None)
  assert rooms.check(empty)['ok']
  shut = rooms.check(dataclasses.replace(empty, items=corner))
  assert not shut['ok'] and shut['unreached_m2'] > 0.0


def test_options_shape_the_house():
  bare = rooms.generate(rooms.Config(seed=5, clutter=0.0, terrain=False))
  assert not bare.items and bare.terrain is None
  full = rooms.generate(rooms.Config(seed=5, clutter=1.0))
  assert len(full.items) > len(rooms.generate(rooms.Config(seed=5)).items)
  for size in ((8.0, 14.0), (14.0, 9.0), (7.0, 7.0)):
    for seed in range(1, 11):
      plan = rooms.generate(rooms.Config(seed=seed, size=size))
      assert plan.report['ok'], (size, seed)
      assert plan.half == (size[0] / 2, size[1] / 2)
      # A wall keeps clear of the start in the middle: no room to split 7 m.
      assert (len(plan.rooms) == 1) == (size == (7.0, 7.0))
  moved = rooms.generate(rooms.Config(seed=5, start=(3.0, -2.0)))
  assert moved.report['ok']
  with pytest.raises(ValueError):
    rooms.generate(rooms.Config(min_gap=1.0))
  with pytest.raises(ValueError):
    rooms.generate(rooms.Config(size=(5.0, 11.0)))


def _height(model, data, x, y):
  geom = np.zeros(1, dtype=np.int32)
  d = mujoco.mj_ray(model, data, np.array([x, y, 2.0]), np.array([0.0, 0.0, -1.0]),
                    None, 1, -1, geom)
  return 2.0 - d


def test_the_corridor_is_a_ramp_a_platform_and_steps_in_all_four_directions(plans):
  seen = set()
  for plan in plans:
    t = plan.terrain
    if t is None or (t.axis, t.up) in seen:
      continue
    seen.add((t.axis, t.up))
    model = mujoco.MjModel.from_xml_string(
        scene.build_xml([], (0.0, 0.0, 1.0), extra=plan.xml()))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    names = [model.geom(g).name for g in range(model.ngeom)]
    walk = sorted(n for n in names if n.startswith(house.WALKABLE))
    assert walk == sorted(['walk/ramp', 'walk/platform'] +
                          [f'walk/step{i}' for i in range(t.risers - 1)])
    assert t.step <= 0.07 and t.rise == pytest.approx(t.risers * t.step)

    r = t.rect
    lo, hi = (r.x0, r.x1) if t.axis == 0 else (r.y0, r.y1)
    mid = (r.y0 + r.y1) / 2 if t.axis == 0 else (r.x0 + r.x1) / 2
    length = hi - lo

    def height(u, off=0.0):
      at = lo + u if t.up > 0 else hi - u
      return _height(model, data, *((at, mid + off) if t.axis == 0 else (mid + off, at)))

    # From the lower end: floor, ramp, platform, steps down, floor.
    assert height(t.lead_in / 2) == pytest.approx(0.0, abs=0.005)
    for f in (0.1, 0.5, 0.9):
      assert height(t.lead_in + f * t.run) == pytest.approx(f * t.rise, abs=0.005)
      assert height(t.lead_in + f * t.run, 0.8) == pytest.approx(f * t.rise, abs=0.005)
    u = t.lead_in + t.run
    assert height(u + 0.05) == pytest.approx(t.rise, abs=0.005)
    assert height(u + t.platform - 0.05) == pytest.approx(t.rise, abs=0.005)
    u += t.platform
    for i in range(t.risers - 1):
      assert height(u + rooms.TREAD / 2) == pytest.approx(t.rise - (i + 1) * t.step, abs=0.005)
      u += rooms.TREAD
    assert height(u + 0.05) == pytest.approx(0.0, abs=0.005)
    assert u + t.lead_out == pytest.approx(length, abs=0.011)
    # Its walls stand to both sides, as high as the house's.
    assert height(length / 2, rooms.CORRIDOR / 2 + 0.05) == pytest.approx(1.0, abs=0.005)
    assert height(length / 2, -rooms.CORRIDOR / 2 - 0.05) == pytest.approx(1.0, abs=0.005)
  assert seen == {(0, 1), (0, -1), (1, 1), (1, -1)}


def test_the_grid_is_made_from_the_geoms():
  plan = rooms.generate(rooms.Config(seed=11))
  tall = rooms.occupancy(plan)
  low = rooms.occupancy(plan, robot_height=0.55)
  # A low robot fits under table tops: it has no less room than a tall one.
  assert not (low & ~tall).any()
  assert any(i.kind in ('dining', 'table', 'desk') for i in plan.items)
  assert low.sum() < tall.sum()
  # The grid against rays in the compiled scene, at the cells' centres.
  model = mujoco.MjModel.from_xml_string(
      scene.build_xml([], (0.0, 0.0, 1.0), extra=plan.xml()))
  data = mujoco.MjData(model)
  mujoco.mj_forward(model, data)
  rng = np.random.default_rng(0)
  hx, hy = plan.half
  blocked = 0
  for _ in range(400):
    x, y = rng.uniform(-hx + 0.3, hx - 0.3), rng.uniform(-hy + 0.3, hy - 0.3)
    t = plan.terrain
    if t is not None and t.rect.grow(0.05).overlaps(rooms.Rect(x, y, x + 0.01, y + 0.01)):
      continue
    if _height(model, data, x, y) > 0.09:
      blocked += 1
      assert tall[rooms._cell(plan, x, y)], (x, y)
  assert blocked > 10


def test_simulator_builds_a_generated_house():
  cfg = sim.SimConfig(rooms=rooms.Config(seed=3))
  s = sim.Simulator(cfg, render_depth=False)
  assert s.plan is not None and s.obstacles == []
  assert s.plan.describe() == rooms.generate(rooms.Config(seed=3)).describe()
  names = {s.model.geom(g).name for g in s._walkable}
  assert {'ground', 'walk/ramp', 'walk/platform'} <= names
  s.step(50)
  assert not s.fallen and s.contact_steps == 0
  s.close()


def test_command_line_prints_one_line_of_json(capsys, tmp_path):
  assert rooms.main(['--seed', '5']) == 0
  out = capsys.readouterr().out
  assert out.count('\n') == 1
  plan = json.loads(out)
  assert plan['seed'] == 5 and plan['check']['ok'] and 'items' not in plan

  assert rooms.main(['--seed', '5', '--full', '--png', str(tmp_path / 'a.png')]) == 0
  full = json.loads(capsys.readouterr().out)
  assert len(full['items']) == sum(plan['furniture'].values())
  assert (tmp_path / 'a.png').read_bytes().startswith(b'\x89PNG')

  assert rooms.main(['--seeds', '1-5,9', '--clutter', '1', '--no-terrain']) == 0
  sweep = json.loads(capsys.readouterr().out)
  assert sweep['seeds'] == sweep['ok'] == 6 and sweep['with_terrain'] == 0

  assert rooms.main(['--seed', '5', '--ascii']) == 0
  text = capsys.readouterr().out
  assert '@' in text and '#' in text and '=' in text
