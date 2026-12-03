"""The console's picture of the world from above (numpy only, no ROS).

``Seen`` keeps the cells in which a cloud in the world frame had a point
between two heights: the simulator's world when it publishes one, and what
the lidar has seen so far. It is a backdrop for the operator, not a map
anything plans on.
"""

import threading

import numpy as np

_SPAN = 1 << 20  # cells of one axis: a cell is the number ix * _SPAN + iy


class Seen:

    def __init__(self, min_z=0.3, max_z=2.0, resolution=0.1, reach=60.0):
        self.min_z, self.max_z = min_z, max_z
        self.resolution = resolution
        self.reach = reach  # m from the origin: nothing is kept beyond
        self.lock = threading.Lock()
        self.cells = np.zeros(0, np.int64)
        self.made = None  # the grid of self.cells, until they change

    def add(self, points):
        """points: N x 3 (x, y, z), world frame."""
        points = np.asarray(points, np.float64).reshape(-1, 3)
        x, y, z = points[:, 0], points[:, 1], points[:, 2]
        with np.errstate(invalid="ignore"):
            keep = (np.abs(x) < self.reach) & (np.abs(y) < self.reach) & \
                (z > self.min_z) & (z < self.max_z)
        if not keep.any():
            return
        half = _SPAN // 2
        ix = np.floor(x[keep] / self.resolution).astype(np.int64) + half
        iy = np.floor(y[keep] / self.resolution).astype(np.int64) + half
        with self.lock:
            cells = np.union1d(self.cells, ix * _SPAN + iy)
            if len(cells) != len(self.cells):
                self.cells = cells
                self.made = None

    def grid(self):
        """The fields of the interface's Map, or None while nothing is seen."""
        with self.lock:
            if self.made is None and len(self.cells):
                half = _SPAN // 2
                ix, iy = self.cells // _SPAN - half, self.cells % _SPAN - half
                x0, y0 = int(ix.min()), int(iy.min())
                width, height = int(ix.max()) - x0 + 1, int(iy.max()) - y0 + 1
                cells = np.zeros((height, width), np.uint8)
                cells[iy - y0, ix - x0] = 1
                self.made = {
                    "origin_x": x0 * self.resolution, "origin_y": y0 * self.resolution,
                    "resolution": self.resolution, "width": width, "height": height,
                    "cells": cells.tobytes(), "min_z": self.min_z, "max_z": self.max_z}
            return self.made
