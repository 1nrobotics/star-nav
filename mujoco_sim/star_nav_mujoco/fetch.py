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
from star_nav_mujoco import tabletop
from star_nav_mujoco import tracking
from star_nav_mujoco.robots import g1

RIGHT = 1
STAND = (0.48, 0.17)  # the pelvis behind and to the left of the bottle (m)
PATIENCE = 8.0  # s for a move of the hands
CARRY_SPEED = 0.4  # m/s, with the bottle in the hand
# Near enough to a place (m, rad): over the last few centimetres it does not
# step, for its arms reach that far without.
THERE = 0.10, 0.12
AWAY = 0.65  # m behind there it turns to the table and away from it
CLOSER = 0.10  # m beyond there the hands go, for the body trails them
DEEPER = 0.04  # m the fingertips go past the bottle's middle line
BACK = 0.13  # m the hand comes from, and goes back
LIFT = 0.12  # m
NEAR, BLOCKED = 0.004, 0.04  # m: a miss in between is corrected
GAP = 0.004  # m above the table at which the bottle is let go
# The palms, level, so that the bottle stands upright (m): at a table, this
# far above it, and while it walks with the bottle, above the floor.
READY = (0.24, -0.20)
ABOVE = 0.26
CARRY = (0.20, -0.24, 0.85)


@dataclasses.dataclass
class Layout:
  start: tuple[float, float, float]
  task: tabletop.Task


def layout(seed: int) -> Layout:
  r = np.random.default_rng(seed)

  def table(x, y, yaw):
    return tabletop.Table(x + r.uniform(-.3, .3), y + r.uniform(-.3, .3),
                          yaw + r.uniform(-.4, .4), r.uniform(*tabletop.HEIGHTS),
                          r.uniform(-.25, .25))

  return Layout((r.uniform(-.3, .3), r.uniform(-.3, .3), r.uniform(-3.1, 3.1)),
                tabletop.Task(table(2.0, 1.0, 0.0),
                              table(0.3, -2.2, -math.pi / 2)))


def build(plan: Layout) -> mujoco.MjModel:
  root = g1.check_assets()
  spec = mujoco.MjSpec.from_string(
      scene.build_xml([], (*plan.start[:2], g1.STAND_HEIGHT), g1.TIMESTEP))
  tabletop.add_tables(spec, plan.task)
  g1.attach(spec, plan.start[:2], root)
  tabletop.add_bottle(spec, plan.task)
  return spec.compile()


class Failed(RuntimeError):
  """The robot cannot go on with the task."""


class Fetch:
  """One run. ``watch(data)`` is called after every physics step."""

  def __init__(self, seed: int, error: float = 0.0, watch=None):
    plan = layout(seed)
    self.start, self.plan = plan.start, plan.task
    self.model = build(plan)
    self.data = mujoco.MjData(self.model)
    yaw = self.start[2]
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
    self._tables = [m.body(t).id for t in self.plan.tables()]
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

  def to_table(self, table: tabletop.Table) -> None:
    """Walks to where it can turn in front of the table; from there it
    follows its hands, up to the table."""
    place = table.point(tabletop.EDGE - STAND[0] - AWAY, table.spot + STAND[1])
    self.go(*place[:2], table.yaw)
    self.both(table, AWAY, 1.5)
    self.both(table, -CLOSER, 3.0)
    self.run(1.0)

  def from_table(self, table: tabletop.Table) -> None:
    self.both(table, AWAY, 3.0)
    self.carry()

  # -- the hand ----------------------------------------------------------------

  def hand(self) -> np.ndarray:
    """Where the right fingertips are."""
    return (self.robot.palms() @ self.robot.tip)[RIGHT]

  def move(self, tip: np.ndarray, seconds: float) -> None:
    """The right fingertips to a pose in the world; the left hand and the
    feet stay."""
    goal = self.robot.aims()
    goal[RIGHT] = tip @ np.linalg.inv(self.robot.tip[RIGHT])
    self.robot.reach(goal, seconds, follow=False)
    self.finish()

  def finish(self) -> None:
    """Until the hands are where they are to be (or the robot does not get
    still enough to move them)."""
    end = self.data.time + PATIENCE
    while self.robot.busy:
      if self.data.time > end:
        raise Failed('the hands did not get there')
      self.run(0.02)

  def both(self, table: tabletop.Table, back: float, seconds: float) -> None:
    """Both hands over the table's height, for a body that stands ``back``
    from its place at the table. The body follows."""
    x, y = READY
    stand = table.point(tabletop.EDGE - STAND[0] - back, table.spot + STAND[1],
                        ABOVE)
    self.robot.reach(np.stack([
        g1.pose(table.frame, stand + table.frame @ [x, side * y, 0])
        for side in (-1, 1)]), seconds)
    self.finish()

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

  def carry(self) -> None:
    """Both hands at the body's sides, level, to walk with the bottle."""
    x, y, z = CARRY
    palms = np.stack([g1.pose(np.eye(3), [x, side * y, z])
                      for side in (-1, 1)])
    self.robot.twist[:] = 0
    self.robot.carry(1.5, palms)
    self.finish()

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
    self.robot.grip(RIGHT, 0.0)
    self.run(1.0)
    if not self.held:
      raise Failed('the fingers closed beside the bottle')
    up = self.robot.aims()[RIGHT] @ self.robot.tip[RIGHT]
    up[2, 3] += LIFT
    self.move(up, 1.0)
    self.tracker.max_speed = CARRY_SPEED

  def put(self) -> None:
    table = self.plan.goal
    tip = g1.pose(table.frame, table.point(tabletop.EDGE + DEEPER, table.spot,
                                           self.grasp + GAP))
    above = tip.copy()
    above[2, 3] += LIFT
    self.move(above, 1.5)
    self.settle(above)
    self.move(tip, 1.2)
    self.settle(tip)
    self.robot.grip(RIGHT, 1.0)
    self.run(1.0)
    back = self.robot.aims()[RIGHT] @ self.robot.tip[RIGHT]
    back[:3, 3] -= BACK * table.frame[:, 0]
    self.move(back, 1.0)

  def leave(self) -> None:
    self.both(self.plan.goal, AWAY, 3.0)
    self.robot.carry(1.5)
    self.finish()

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
  camera.azimuth = math.degrees(fetch.start[2]) + 115.0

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
