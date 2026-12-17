"""The floor as the lidar has seen it: where a walking robot cannot go.

A 2.5D map made from registered scans (points in the world frame). Each cell
keeps its ground (the lowest return) and its top (the highest return within
the robot's height of the ground); what is higher is overhead, a table top
for instance, and the robot walks under it. A cell is an obstacle where

  tall   its top is more than ``max_step`` above its ground (a wall, a leg of
         a chair), or
  ledge  its ground is more than ``max_step`` and less than the robot's
         height above a neighbour's (the edge of a platform, a kerb).

A ramp and steps up to ``max_step`` are neither. These are the rules of
star_nav_bringup's frontier map, which the Lite3 and the T1 explore the
house with.

The scans may come in any order: a cell of which only something overhead
was seen (a door's lintel, the ceiling) and then the floor under it starts
again from the floor. What is left of the order: a cell whose lowest return
so far was within the robot's height of the ground found later keeps its
top, and stays an obstacle.

Nothing is forgotten by default: the world is taken to stand still. With
``forget`` (seconds), a tall cell that got no return above ``max_step`` for
that long is ground again, as long as the robot is between ``forget_near``
and ``max_range`` from it: nearer the lidar looks over low things, further
it has too few returns to tell.

No ROS in here.
"""

import numpy as np

from star_nav_lite.grid import Grid

_NEIGHBOURS8 = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if (dx, dy) != (0, 0)]


class TerrainMap(Grid):

    def __init__(self, size=(50.0, 50.0), centre=(0.0, 0.0), resolution=0.1, robot_height=0.55,
                 max_step=0.09, max_range=8.0, forget=0.0, forget_near=1.5):
        Grid.__init__(self, size, centre, resolution)
        self.robot_height = robot_height
        self.max_step = max_step
        self.max_range = max_range
        self.forget = forget
        self.forget_near = forget_near
        self.ground = np.full(self.shape, np.inf, np.float32)
        self.top = np.full(self.shape, -np.inf, np.float32)
        # When a cell last had a return above max_step (for ``forget``)
        self.hit = np.zeros(self.shape, np.float64)

    def insert(self, now, robot_xy, pts):
        """One scan: its returns (n, 3) in the world frame, taken at ``now``
        (s) with the robot at ``robot_xy``. Returns beyond ``max_range`` of
        the robot are left out."""
        pts = np.asarray(pts)
        robot_xy = np.asarray(robot_xy, float)[:2]
        if len(pts):
            d = pts[:, :2] - robot_xy
            pts = pts[(d * d).sum(1) <= self.max_range ** 2]
        if len(pts):
            ij, ok = self.cells(pts[:, :2])
            flat = ij[ok, 0] * self.shape[1] + ij[ok, 1]
            z = pts[ok, 2].astype(np.float32)
            ground, top = self.ground.ravel(), self.top.ravel()
            cells = np.unique(flat)
            was = ground[cells]
            np.minimum.at(ground, flat, z)
            # All that was seen of the cell is overhead of the ground found
            # now: its top is not one of an obstacle
            top[cells[was > ground[cells] + self.robot_height]] = -np.inf
            band = z <= ground[flat] + self.robot_height
            np.maximum.at(top, flat[band], z[band])
            high = band & (z > ground[flat] + self.max_step)
            self.hit.ravel()[flat[high]] = now
        if self.forget > 0.0:
            self._forget(now, robot_xy)

    def _forget(self, now, robot_xy):
        win = self.window(robot_xy, self.max_range)
        ground, top, hit = self.ground[win], self.top[win], self.hit[win]
        centres = self.point(np.stack(np.mgrid[win], -1))
        dist = np.hypot(centres[..., 0] - robot_xy[0], centres[..., 1] - robot_xy[1])
        with np.errstate(invalid="ignore"):
            stale = ((top - ground > self.max_step) & (now - hit > self.forget)
                     & (dist > self.forget_near) & (dist < self.max_range))
        top[stale] = ground[stale]

    def obstacles(self, win=None):
        """The obstacle cells (bool), of the whole grid or of a window of it
        (``Grid.window``)."""
        if win is None:
            win = (slice(0, self.shape[0]), slice(0, self.shape[1]))
        # One more cell on each side, for the neighbours
        i0, i1 = max(win[0].start - 1, 0), min(win[0].stop + 1, self.shape[0])
        j0, j1 = max(win[1].start - 1, 0), min(win[1].stop + 1, self.shape[1])
        g, t = self.ground[i0:i1, j0:j1], self.top[i0:i1, j0:j1]
        observed = np.isfinite(g)
        pad = np.pad(g, 1, constant_values=np.inf)
        lowest = np.full_like(g, np.inf)
        n, m = g.shape
        for dx, dy in _NEIGHBOURS8:
            lowest = np.minimum(lowest, pad[1 + dx:1 + dx + n, 1 + dy:1 + dy + m])
        with np.errstate(invalid="ignore"):
            tall = observed & (t - g > self.max_step)
            rise = g - lowest
            ledge = observed & (rise > self.max_step) & (rise < self.robot_height)
        out = tall | ledge
        return out[win[0].start - i0:win[0].stop - i0, win[1].start - j0:win[1].stop - j0]

    def observed(self):
        """The cells with a return."""
        return np.isfinite(self.ground)
