"""What the Python nodes of this package share: point clouds as arrays and
the cells of a 2D grid. No ROS in here.
"""

import numpy as np


def cloud_fields(msg, names=("x", "y", "z")):
    """The float32 fields ``names`` of a PointCloud2 as an (n, len(names))
    array, without the points where one of them is not finite."""
    off = {f.name: f.offset for f in msg.fields}
    dt = np.dtype({"names": list(names), "formats": ["<f4"] * len(names),
                   "offsets": [off[k] for k in names], "itemsize": msg.point_step})
    a = np.frombuffer(msg.data, dt, count=msg.width * msg.height)
    pts = np.stack([a[k] for k in names], 1)
    return pts[np.isfinite(pts).all(1)]


def dilate(mask, cells):
    """``mask`` grown by a disc of ``cells`` cells."""
    if cells <= 0:
        return mask.copy()
    r = int(np.ceil(cells))
    offsets = [(dx, dy) for dx in range(-r, r + 1) for dy in range(-r, r + 1)
               if dx * dx + dy * dy <= cells * cells]
    out = np.zeros_like(mask)
    pad = np.pad(mask, r, constant_values=False)
    n, m = mask.shape
    for dx, dy in offsets:
        out |= pad[r + dx:r + dx + n, r + dy:r + dy + m]
    return out


class Grid:
    """A grid over the floor: ``origin`` (x, y of its corner), ``res`` (m a
    cell) and ``shape`` (cells along x, y), set by the class that uses it."""

    def cell(self, xy):
        """Cell of a point, clipped to the grid."""
        ij = np.floor((np.asarray(xy, float)[:2] - self.origin) / self.res).astype(int)
        return (int(np.clip(ij[0], 0, self.shape[0] - 1)), int(np.clip(ij[1], 0, self.shape[1] - 1)))

    def point(self, cell):
        """Centre of a cell."""
        return self.origin + (np.asarray(cell, float) + 0.5) * self.res
