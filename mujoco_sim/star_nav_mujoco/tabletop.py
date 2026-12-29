"""Two tables and a bottle: what a robot with hands fetches and carries.

``Table`` is a table as the robot meets it: the middle of its front edge and
the way a robot in front of it looks. ``fetch.py`` puts two of them in an
empty place; ``in_house`` puts them against the walls of the house
(``--task fetch``), in another place for every seed.
"""

from __future__ import annotations

import dataclasses
import math

import mujoco
import numpy as np

from star_nav_mujoco import scene

TOP = (0.30, 0.50, 0.03)  # half depth, half width, thickness of the top (m)
BOTTLE = (0.03, 0.10, 0.30)  # radius, half height (m), mass (kg)
# Contacts of the bottle settle in 2 ms, a hard bottle; less is not possible
# with the G1's time step. MuJoCo's soft contacts creep under each footfall's
# jerk: 3 cm on the way between two tables with its default of 20 ms, 9 mm
# with 4 ms and 3 mm with 2 ms (25 s of walking in the house).
HARD = (0.002, 1.0)
PAD_FRICTION = (1.2, 0.03, 0.001)  # of the fingers' pads (robots/g1.py)
EDGE = 0.12  # m from the table's front edge to the bottle
HEIGHTS = (0.68, 0.85)  # m, lowest and highest table

# Where tables can stand in the house (house.py), clear of its furniture: the
# middle of the front edge, 0.1 m of air behind the table, and the heading of
# a robot in front of it (deg).
SITES = ((-3.3, 4.75, 90), (3.0, 4.75, 90), (4.75, 0.3, 0),
         (4.0, -4.75, -90), (-1.9, -4.75, -90))


@dataclasses.dataclass
class Table:
  x: float  # the middle of its front edge
  y: float
  yaw: float  # which way a robot in front of it looks
  height: float
  spot: float = 0.0  # where the bottle is, or goes, along the edge (left: +)

  @property
  def frame(self) -> np.ndarray:
    c, s = math.cos(self.yaw), math.sin(self.yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])

  @property
  def quat(self) -> np.ndarray:
    return np.array([math.cos(self.yaw / 2), 0, 0, math.sin(self.yaw / 2)])

  def point(self, deep: float, left: float, up: float = 0.0) -> np.ndarray:
    return np.array([self.x, self.y, self.height]) + self.frame @ [deep, left, up]

  @property
  def bottle(self) -> np.ndarray:
    return self.point(EDGE, self.spot, BOTTLE[1])


@dataclasses.dataclass
class Task:
  """The bottle stands on ``source`` and is wanted on ``goal``."""

  source: Table
  goal: Table

  def tables(self) -> dict[str, Table]:
    return {'source_table': self.source, 'goal_table': self.goal}


def in_house(seed: int) -> Task:
  """Two of ``SITES``, the tables a little off and askew."""
  r = np.random.default_rng(seed)

  def table(site, spot):
    x, y, deg = SITES[site]
    yaw = math.radians(deg)
    along = r.uniform(-.2, .2)
    return Table(x - math.sin(yaw) * along, y + math.cos(yaw) * along,
                 yaw + r.uniform(-.1, .1), r.uniform(*HEIGHTS), spot)

  source, goal = r.choice(len(SITES), 2, replace=False)
  return Task(table(source, r.uniform(-.25, .25)), table(goal, 0.0))


def add_tables(spec: mujoco.MjSpec, task: Task) -> None:
  for name, t in task.tables().items():
    body = spec.worldbody.add_body(name=name, pos=[t.x, t.y, 0], quat=t.quat)
    deep, wide, thick = TOP
    boxes = [([deep, 0, t.height - thick / 2], [deep, wide, thick / 2])]
    leg = (t.height - thick) / 2
    boxes += [([x, y, leg], [0.025, 0.025, leg])
              for x in (0.03, 2 * deep - 0.03) for y in (0.03 - wide, wide - 0.03)]
    for pos, size in boxes:
      body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=pos, size=size,
                    material='wood')


def add_bottle(spec: mujoco.MjSpec, task: Task) -> None:
  """Call it after the robot is attached: its joints have to be the first.

  The onboard sensors do not see the bottle, as they do not see the robot: in
  the hand it is in front of the lidar, where a real robot filters out itself
  and what it holds.
  """
  radius, half, mass = BOTTLE
  bottle = spec.worldbody.add_body(name='bottle', pos=task.source.bottle)
  bottle.add_freejoint()
  cylinder = mujoco.mjtGeom.mjGEOM_CYLINDER
  bottle.add_geom(name='bottle', type=cylinder, size=[radius, half, 0],
                  mass=mass, friction=PAD_FRICTION, condim=6, solref=HARD,
                  priority=1, group=scene.ROBOT_GROUP)
  show = {'type': cylinder, 'mass': 0, 'contype': 0, 'conaffinity': 0,
          'group': scene.MARKER_GROUP}
  bottle.add_geom(size=[radius, half, 0], rgba=[0.1, 0.45, 0.75, 1], **show)
  bottle.add_geom(pos=[0, 0, half + 0.012], size=[0.014, 0.012, 0],
                  rgba=[0.95, 0.95, 0.95, 1], **show)
