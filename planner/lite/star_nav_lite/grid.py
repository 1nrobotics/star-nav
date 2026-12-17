"""Cells of a 2D grid over the floor, and routes on it. No ROS in here."""

import heapq
import math

import numpy as np


def wrap(angle):
    """An angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def dilate(mask, cells):
    """``mask`` grown by a disc of ``cells`` cells."""
    if cells <= 0:
        return mask.copy()
    r = int(np.ceil(cells))
    out = np.zeros_like(mask)
    pad = np.pad(mask, r, constant_values=False)
    n, m = mask.shape
    for dx in range(-r, r + 1):
        for dy in range(-r, r + 1):
            if dx * dx + dy * dy <= cells * cells:
                out |= pad[r + dx:r + dx + n, r + dy:r + dy + m]
    return out


class Grid:
    """A grid over the floor: ``origin`` (x, y of its corner), ``res`` (m a
    cell) and ``shape`` (cells along x, y)."""

    def __init__(self, size=(50.0, 50.0), centre=(0.0, 0.0), resolution=0.1):
        self.res = float(resolution)
        self.origin = np.array([centre[0] - size[0] / 2.0, centre[1] - size[1] / 2.0])
        self.shape = (int(math.ceil(size[0] / self.res)), int(math.ceil(size[1] / self.res)))

    def cell(self, xy):
        """Cell of a point, clipped to the grid."""
        ij = np.floor((np.asarray(xy, float)[:2] - self.origin) / self.res).astype(int)
        return (int(np.clip(ij[0], 0, self.shape[0] - 1)),
                int(np.clip(ij[1], 0, self.shape[1] - 1)))

    def cells(self, xy):
        """Cells of points (n, 2), and which of the points are on the grid."""
        ij = np.floor((np.asarray(xy, float) - self.origin) / self.res).astype(np.int64)
        ok = ((ij[:, 0] >= 0) & (ij[:, 0] < self.shape[0])
              & (ij[:, 1] >= 0) & (ij[:, 1] < self.shape[1]))
        return ij, ok

    def point(self, cell):
        """Centre of a cell (or of cells, (n, 2))."""
        return self.origin + (np.asarray(cell, float) + 0.5) * self.res

    def window(self, xy, radius):
        """Slices of the cells within ``radius`` of a point (a square)."""
        (i, j), r = self.cell(xy), int(math.ceil(radius / self.res))
        return (slice(max(i - r, 0), min(i + r + 1, self.shape[0])),
                slice(max(j - r, 0), min(j + r + 1, self.shape[1])))


def line_free(blocked, a, b):
    """Whether the straight line between cells ``a`` and ``b`` is free."""
    steps = 2 * max(abs(b[0] - a[0]), abs(b[1] - a[1])) + 1
    t = np.linspace(0.0, 1.0, steps + 1)
    i = np.rint(a[0] + t * (b[0] - a[0])).astype(int)
    j = np.rint(a[1] + t * (b[1] - a[1])).astype(int)
    return not blocked[i, j].any()


def find_route(blocked, costly, start, goal, penalty=4.0, max_nodes=None):
    """(cells, reached): the cheapest 8-connected route from ``start`` towards
    ``goal``.

    ``blocked`` cells cannot be entered, and neither can the grid's outermost
    cells; entering a cell costs its distance, and ``penalty`` more where it
    is ``costly``. Where the goal cannot be reached, or not within
    ``max_nodes`` cells (None: all of them), the route ends at the cell
    nearest to it that the search came to, and ``reached`` is False.
    """
    n, m = blocked.shape
    if max_nodes is None:
        max_nodes = n * m
    edge = np.ones((n, m), bool)
    edge[1:-1, 1:-1] = blocked[1:-1, 1:-1]
    # bytes: an index costs a tenth of a numpy one in the loop below
    closed, extra = bytearray(edge.tobytes()), costly.tobytes()
    # A robot on the outermost cells starts from the one next to them
    start = (min(max(start[0], 1), n - 2), min(max(start[1], 1), m - 2))
    s, g = start[0] * m + start[1], goal[0] * m + goal[1]
    gi, gj = goal
    diag = math.sqrt(2.0)
    moves = ((m, 1.0), (-m, 1.0), (1, 1.0), (-1, 1.0),
             (m + 1, diag), (m - 1, diag), (-m + 1, diag), (-m - 1, diag))

    def h(c):
        dx, dy = abs(c // m - gi), abs(c % m - gj)
        return (dx + dy) + (diag - 2.0) * min(dx, dy)

    best = {s: 0.0}
    parent = {}
    nearest, nearest_h = s, h(s)
    heap = [(nearest_h, 0.0, s)]
    done = 0
    closed[s] = 0
    while heap and done < max_nodes:
        _, cost, c = heapq.heappop(heap)
        if closed[c]:
            continue
        if c == g:
            nearest = c
            break
        closed[c] = 1
        done += 1
        for step, d in moves:
            q = c + step
            if closed[q]:
                continue
            cq = cost + d + (penalty if extra[q] else 0.0)
            if cq < best.get(q, 1e30):
                best[q] = cq
                parent[q] = c
                hq = h(q)
                if hq < nearest_h:
                    nearest, nearest_h = q, hq
                heapq.heappush(heap, (cq + hq, cq, q))
    route = [nearest]
    while route[-1] in parent:
        route.append(parent[route[-1]])
    return [(c // m, c % m) for c in reversed(route)], nearest == g
