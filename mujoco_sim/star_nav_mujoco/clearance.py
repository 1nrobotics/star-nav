"""How close a robot comes to the obstacles.

A contact says that the robot touched something. A pass says by how much it
did not: the smallest distance between the robot's geoms and one obstacle
geom while the robot was within ``limit`` of it. A fault that shows as a
contact in one run of twelve shows as a pass of a few centimetres in most
runs, so a change can be measured in a few runs instead of a few dozen.

The distance is MuJoCo's, between the collision geoms (a mesh counts as its
convex hull). No ROS; the simulator logs each pass when it ends (``--near``),
and at its start the obstacles themselves (``footprints``), so that a run's
log is enough to draw where the robot went and what it passed.
"""

from __future__ import annotations

import dataclasses

import mujoco
import numpy as np


@dataclasses.dataclass
class Pass:
  """One approach to one obstacle geom, at its closest moment."""
  obstacle: int  # geom id
  geom: int  # the robot's geom that was closest
  distance: float  # m; 0 or less: they touched
  time: float
  point: np.ndarray  # on the obstacle
  pos: np.ndarray  # the robot's body
  yaw: float
  speed: float  # along the ground, m/s
  yaw_rate: float  # rad/s
  start: float  # first and last time within the limit
  end: float


def footprints(model: mujoco.MjModel, data: mujoco.MjData, geoms) -> list[dict]:
  """The geoms seen from above: what a drawing of a run needs.

  ``id``: the geom, as the passes name it; ``type``: box, cylinder, ...;
  ``xy``: its centre; ``half``: half its size along its own x and y (a
  cylinder or sphere: the radius twice); ``yaw``: of its x axis; ``z``: its
  lowest and highest point. A box that is tilted is drawn as if it stood
  upright.
  """
  out = []
  for g in geoms:
    kind = mujoco.mjtGeom(model.geom_type[g]).name.removeprefix('mjGEOM_').lower()
    size, mat = model.geom_size[g], data.geom_xmat[g].reshape(3, 3)
    if kind == 'box':
      half, up = size[:2], float(np.abs(mat[2]) @ size)
    elif kind in ('cylinder', 'capsule'):
      half, up = (size[0], size[0]), float(size[1])
    else:  # a sphere; a mesh or an ellipsoid by the sphere round it
      r = float(model.geom_rbound[g])
      half, up = (r, r), r
    x, y, z = data.geom_xpos[g]
    out.append({
        'id': int(g), 'type': kind, 'xy': [round(float(x), 3), round(float(y), 3)],
        'half': [round(float(half[0]), 3), round(float(half[1]), 3)],
        'yaw': round(float(np.arctan2(mat[1, 0], mat[0, 0])), 3),
        'z': [round(float(z) - up, 3), round(float(z) + up, 3)]})
  return out


class Clearance:
  """Tracks the passes of a robot's geoms by a set of obstacle geoms."""

  def __init__(self, model: mujoco.MjModel, robot_geoms, obstacle_geoms,
               limit: float, rate: float = 50.0, quiet: float = 1.0):
    self.model = model
    self.robot_geoms = [int(g) for g in robot_geoms]
    self.obstacle_geoms = [int(g) for g in obstacle_geoms]
    self.limit = limit
    self.period = 1.0 / rate
    self.quiet = quiet  # a pass ends after this long beyond the limit (s)
    self.due = 0.0  # time of the next measurement
    self._open: dict[int, Pass] = {}
    self._fromto = np.zeros(6)

  def distances(self, data: mujoco.MjData) -> dict[int, tuple[float, int, np.ndarray]]:
    """obstacle geom -> (distance, robot geom, point on the obstacle), under the limit."""
    out = {}
    for b in self.obstacle_geoms:
      for a in self.robot_geoms:
        dist = mujoco.mj_geomDistance(self.model, data, a, b, self.limit, self._fromto)
        if dist < self.limit and (b not in out or dist < out[b][0]):
          out[b] = (float(dist), a, self._fromto[3:6].copy())
    return out

  def update(self, data: mujoco.MjData, pos, yaw: float, speed: float,
             yaw_rate: float) -> list[Pass]:
    """Measures now. Returns the passes that have ended."""
    t = data.time
    self.due = t + self.period
    for b, (dist, a, point) in self.distances(data).items():
      p = self._open.get(b)
      if p is None or dist < p.distance:
        self._open[b] = Pass(b, a, dist, t, point, np.array(pos, float), yaw,
                             speed, yaw_rate, t if p is None else p.start, t)
      else:
        p.end = t
    ended = [p for p in self._open.values() if t - p.end > self.quiet]
    for p in ended:
      del self._open[p.obstacle]
    return ended

  def flush(self) -> list[Pass]:
    """The passes still open (the end of a run)."""
    ended = list(self._open.values())
    self._open = {}
    return ended
