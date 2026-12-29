"""The G1 with grippers takes a bottle from one table to another.

    python -m star_nav_mujoco.fetch --seeds 0-9
    python -m star_nav_mujoco.fetch --seeds 3 --record fetch.mp4

It walks to the first table, takes the bottle with its right hand, carries
it to the second table, puts it down and steps back. Only the fingers' pads
and friction hold the bottle. Each seed is another layout: places, headings
and heights of the tables, the bottle's place and the robot's start.

The tables' and the bottle's places come from the simulator (``--error``
adds a random error to the bottle's), and the robot walks straight from
table to table: this shows the motion, neither seeing nor planning.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math

import mujoco
import numpy as np

from star_nav_mujoco import scene
from star_nav_mujoco import tracking
from star_nav_mujoco.robots import g1

RIGHT = 1
TABLE = (0.30, 0.50, 0.03)  # half depth, half width, thickness of the top (m)
BOTTLE = (0.03, 0.10, 0.30)  # radius, half height (m), mass (kg)
# Contacts of the bottle settle in 4 ms, a hard bottle. With MuJoCo's 20 ms it
# creeps 3 cm through the fingers on the way: each footfall jerks the hand.
HARD = (0.004, 1.0)
PAD_FRICTION = (1.2, 0.03, 0.001)  # of the fingers' pads (robots/g1.py)
EDGE = 0.12  # m from the table's front edge to the bottle

STAND = (0.48, 0.17)  # the pelvis behind and to the left of the bottle (m)
CARRY_SPEED = 0.4  # m/s, with the bottle in the hand
# Near enough to a place (m, rad): over the last few centimetres it does not
# step, for its arms reach that far without.
THERE = 0.10, 0.12
AWAY = 0.45  # m behind there it turns to the table and away from it
DEEPER = 0.04  # m the fingertips go past the bottle's middle line
BACK = 0.13  # m the hand comes from, and goes back
LIFT = 0.12  # m
NEAR, BLOCKED = 0.004, 0.04  # m: a miss in between is corrected
GAP = 0.004  # m above the table at which the bottle is let go
# The palms at a table and with the bottle: level, so that the bottle stands
# upright, close to the body, and this far above the table (m).
CARRY = (0.24, -0.20)
ABOVE = 0.26


@dataclasses.dataclass
class Table:
  x: float  # the middle of its front edge
  y: float
  yaw: float  # which way a robot in front of it looks
  height: float
  spot: float  # where the bottle is, or goes, along the edge (left: +)

  @property
  def frame(self) -> np.ndarray:
    c, s = math.cos(self.yaw), math.sin(self.yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])

  def point(self, deep: float, left: float, up: float = 0.0) -> np.ndarray:
    return np.array([self.x, self.y, self.height]) + self.frame @ [deep, left, up]

  @property
  def bottle(self) -> np.ndarray:
    return self.point(EDGE, self.spot, BOTTLE[1])


@dataclasses.dataclass
class Layout:
  start: tuple[float, float, float]
  source: Table
  goal: Table


def layout(seed: int) -> Layout:
  r = np.random.default_rng(seed)

  def table(x, y, yaw):
    return Table(x + r.uniform(-.3, .3), y + r.uniform(-.3, .3),
                 yaw + r.uniform(-.4, .4), r.uniform(0.68, 0.85),
                 r.uniform(-.25, .25))

  return Layout((r.uniform(-.3, .3), r.uniform(-.3, .3), r.uniform(-3.1, 3.1)),
                table(2.0, 1.0, 0.0), table(0.3, -2.2, -math.pi / 2))


def build(plan: Layout) -> mujoco.MjModel:
  root = g1.check_assets()
  spec = mujoco.MjSpec.from_string(
      scene.build_xml([], (*plan.start[:2], g1.STAND_HEIGHT), g1.TIMESTEP))
  for name, t in ('source', plan.source), ('goal', plan.goal):
    body = spec.worldbody.add_body(
        name=f'{name}_table', pos=[t.x, t.y, 0],
        quat=[math.cos(t.yaw / 2), 0, 0, math.sin(t.yaw / 2)])
    deep, wide, thick = TABLE
    boxes = [([deep, 0, t.height - thick / 2], [deep, wide, thick / 2])]
    leg = (t.height - thick) / 2
    boxes += [([x, y, leg], [0.025, 0.025, leg])
              for x in (0.03, 2 * deep - 0.03) for y in (0.03 - wide, wide - 0.03)]
    for pos, size in boxes:
      body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=pos, size=size,
                    material='wood')
  g1.attach(spec, plan.start[:2], root)
  # After the robot, whose joints have to be the first.
  radius, half, mass = BOTTLE
  bottle = spec.worldbody.add_body(name='bottle', pos=plan.source.bottle)
  bottle.add_freejoint()
  bottle.add_geom(name='bottle', type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                  size=[radius, half, 0], mass=mass, rgba=[0.1, 0.45, 0.75, 1],
                  friction=PAD_FRICTION, condim=6, solref=HARD, priority=1)
  bottle.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=[0, 0, half + 0.012],
                  size=[0.014, 0.012, 0], mass=0, rgba=[0.95, 0.95, 0.95, 1],
                  contype=0, conaffinity=0, group=scene.MARKER_GROUP)
  return spec.compile()


class Failed(RuntimeError):
  """The robot cannot go on with the task."""


class Fetch:
  """One run. ``watch(data)`` is called after every physics step."""

  def __init__(self, seed: int, error: float = 0.0, watch=None):
    self.plan = layout(seed)
    self.model = build(self.plan)
    self.data = mujoco.MjData(self.model)
    yaw = self.plan.start[2]
    self.data.qpos[3:7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    self.robot = g1.Locomotion(self.model, self.data)
    self.tracker = tracking.Holonomic(max_speed=0.6)
    self.noise = np.random.default_rng(seed + 1000).normal(0, error, 3)
    self.watch = watch
    self.steps = []  # (name, time it ended, s)
    self.misses = []  # of the hand, before each correction (m)
    self.touched = {}  # (robot's or bottle's part, thing) -> time of the first
    m = self.model
    self._bottle = m.body('bottle').id
    self._tables = [m.body(f'{t}_table').id for t in ('source', 'goal')]
    self._pads = {m.body(f'{g1.PREFIX}right_finger_{f}').id for f in (1, 2)}

  # -- the world ---------------------------------------------------------------

  @property
  def bottle(self) -> np.ndarray:
    return self.data.xpos[self._bottle].copy()

  @property
  def tilt(self) -> float:
    """Of the bottle, in degrees."""
    return math.degrees(math.acos(np.clip(self.data.xmat[self._bottle][8], -1, 1)))

  def _contacts(self) -> set[int]:
    """Notes what the robot touches; returns what touches the bottle."""
    d, m, at_bottle = self.data, self.model, set()
    for a, b in m.geom_bodyid[d.contact.geom]:
      if self._bottle in (a, b):
        at_bottle.add(int(b if a == self._bottle else a))
      elif a in self._tables or b in self._tables:
        part, table = (b, a) if a in self._tables else (a, b)
        self.touched.setdefault((m.body(part).name, m.body(table).name),
                                round(d.time, 2))
    for body in at_bottle - self._pads - {0, *self._tables}:
      self.touched.setdefault((m.body(body).name, 'bottle'), round(d.time, 2))
    return at_bottle

  @property
  def held(self) -> bool:
    return self._pads <= self._contacts()

  def run(self, seconds: float) -> None:
    for _ in range(round(seconds / g1.TIMESTEP)):
      self.robot.before_step()
      mujoco.mj_step(self.model, self.data)
      if self.watch:
        self.watch(self.data)
    self._contacts()
    if self.data.qpos[2] < 0.45:
      raise Failed('the robot fell')
    if self.robot.tripped:
      raise Failed('the policy stopped following the hands')

  # -- walking -----------------------------------------------------------------

  def go(self, x: float, y: float, yaw: float, timeout: float = 30.0) -> None:
    """Walks straight to a place and stands there."""
    there, end = 0, self.data.time + timeout
    while there < 15:
      base = self.robot.base()
      off = math.hypot(x - base[0], y - base[1])
      turn = abs(math.remainder(yaw - base[2], 2 * math.pi))
      there = there + 1 if off < THERE[0] and turn < THERE[1] else 0
      if self.data.time > end:
        raise Failed(f'did not arrive: {off:.3f} m, {turn:.2f} rad left')
      self.robot.twist[:] = self.tracker.twist(
          (x, y), (0, 0), yaw, np.array(base[:2]), base[2])
      self.run(0.02)
    self.robot.twist[:] = 0
    self.run(1.0)

  def to_table(self, table: Table) -> None:
    self.from_table(table)
    self.carry(table.height)
    place = table.point(EDGE - STAND[0], table.spot + STAND[1])
    self.go(*place[:2], table.yaw)

  def from_table(self, table: Table) -> None:
    """Goes to where it can turn in front of the table."""
    place = table.point(EDGE - STAND[0] - AWAY, table.spot + STAND[1])
    self.go(*place[:2], table.yaw)

  # -- the hand ----------------------------------------------------------------

  def hand(self) -> np.ndarray:
    """Where the right fingertips are."""
    return (self.robot.palms() @ self.robot.tip)[RIGHT]

  def move(self, tip: np.ndarray, seconds: float) -> None:
    """The right fingertips to a pose in the world; the left hand stays."""
    goal = self.robot.aims()
    goal[RIGHT] = tip @ np.linalg.inv(self.robot.tip[RIGHT])
    self.robot.reach(goal, seconds)
    self.run(seconds)

  def settle(self, tip: np.ndarray) -> None:
    """Lets the hand arrive, and aims past the goal by what it misses."""
    self.run(0.5)
    aim = tip.copy()
    for _ in range(2):
      miss = self.hand()[:3, 3] - tip[:3, 3]
      self.misses.append(round(float(np.linalg.norm(miss)), 4))
      if not NEAR < np.linalg.norm(miss) < BLOCKED:
        return
      aim[:3, 3] -= miss
      self.move(aim, 0.5)
      self.run(0.5)

  def carry(self, height: float) -> None:
    """Both hands over tables of ``height``, moving along with the body."""
    x, y = CARRY
    palms = np.stack([g1.pose(np.eye(3), [x, side * y, height + ABOVE])
                      for side in (-1, 1)])
    self.robot.twist[:] = 0
    self.robot.carry(1.5, palms)
    self.run(1.7)

  # -- the task ----------------------------------------------------------------

  def take(self) -> None:
    table = self.plan.source
    seen = self.bottle + self.noise
    tip = g1.pose(table.frame, seen + table.frame @ [DEEPER, 0, 0])
    self.grasp = tip[2, 3] - table.height  # the hand above the table
    before = tip.copy()
    before[:3, 3] -= BACK * table.frame[:, 0]
    self.move(before, 1.5)
    self.settle(before)
    self.move(tip, 1.2)
    self.settle(tip)
    self.robot.grip(RIGHT, g1.CLOSED)
    self.run(1.0)
    if not self.held:
      raise Failed('the fingers closed beside the bottle')
    up = self.robot.aims()[RIGHT] @ self.robot.tip[RIGHT]
    up[2, 3] += LIFT
    self.move(up, 1.0)
    self.carry(table.height)
    self.tracker.max_speed = CARRY_SPEED

  def put(self) -> None:
    table = self.plan.goal
    tip = g1.pose(table.frame, table.point(EDGE + DEEPER, table.spot,
                                           self.grasp + GAP))
    above = tip.copy()
    above[2, 3] += LIFT
    self.move(above, 1.5)
    self.settle(above)
    self.move(tip, 1.2)
    self.settle(tip)
    self.robot.grip(RIGHT, g1.OPEN)
    self.run(1.0)
    back = self.robot.aims()[RIGHT] @ self.robot.tip[RIGHT]
    back[:3, 3] -= BACK * table.frame[:, 0]
    self.move(back, 1.0)
    self.carry(table.height)

  def leave(self) -> None:
    self.from_table(self.plan.goal)
    self.robot.carry(1.5)
    self.run(1.7)

  def do(self) -> dict:
    """The whole task; returns what came of it."""
    source, goal, problem = self.plan.source, self.plan.goal, None
    todo = [('settle', lambda: self.run(3.0)),
            ('walk', lambda: self.to_table(source)),
            ('take', self.take),
            ('back', lambda: self.from_table(source)),
            ('carry', lambda: self.to_table(goal)),
            ('put', self.put),
            ('leave', self.leave)]
    for name, step in todo:
      try:
        step()
        if name in ('take', 'back', 'carry') and not self.held:
          raise Failed('lost the bottle')
      except Failed as e:
        problem = f'{name}: {e}'
        break
      self.steps.append((name, round(self.data.time, 1)))
    off = self.bottle - goal.bottle
    if not problem and (abs(off[2]) > 0.01 or self.tilt > 5):
      problem = 'the bottle does not stand on the table'
    return {'ok': problem is None, 'problem': problem,
            'seconds': round(self.data.time, 1),
            'off_mm': round(1000 * float(np.hypot(*off[:2])), 1),
            'touched': {' - '.join(k): v for k, v in self.touched.items()},
            'misses_mm': [round(1000 * v, 1) for v in self.misses],
            'steps': self.steps}


def film(fetch: Fetch, path: str):
  """Records ``fetch`` from the side of its right hand; returns the recorder."""
  from star_nav_mujoco import record  # pylint: disable=g-import-not-at-top

  recorder = record.Recorder(fetch.model, path)
  camera = recorder.camera
  camera.distance, camera.elevation = 2.8, -18.0
  camera.azimuth = math.degrees(fetch.plan.start[2]) + 115.0

  def watch(data):
    if data.time >= recorder.next_time:
      want = math.degrees(fetch.robot.base()[2]) + 115.0
      camera.azimuth += 0.03 * math.remainder(want - camera.azimuth, 360.0)
    recorder.maybe_capture(data)

  fetch.watch = watch
  return recorder


def main() -> None:
  parser = argparse.ArgumentParser(
      description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('--seeds', default='0', help='one layout, or from-to')
  parser.add_argument('--error', type=float, default=0.0,
                      help="of the bottle's place, mm along each axis (1 sigma)")
  parser.add_argument('--record', metavar='FILE',
                      help='a video of the (last) run; needs ffmpeg')
  args = parser.parse_args()
  first, _, last = args.seeds.partition('-')
  done = []
  for seed in range(int(first), int(last or first) + 1):
    run = Fetch(seed, args.error / 1000)
    recorder = film(run, args.record) if args.record else None
    result = run.do()
    if recorder:
      recorder.close()
    done.append(result['ok'])
    print(json.dumps({'seed': seed, **result}), flush=True)
  print(f'{sum(done)} of {len(done)} done')


if __name__ == '__main__':
  main()
