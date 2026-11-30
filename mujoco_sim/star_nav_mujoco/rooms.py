"""Generated houses for walking robots: ``--world rooms --seed N``.

One seed gives one house, the same for every robot (only the height of the
walls differs, as in ``house.py``). The house is centred on the origin,
where the launch files start the robot, so their exploration area fits the
default 11 x 11 m without a change.

A house is first a ``Plan`` (rooms, doors, furniture, terrain: plain data),
then geoms. What ``generate`` promises of every plan:

* Layout: the plot is split in two again and again; every split wall gets a
  door, so every room can be reached. No wall ends in a doorway and none
  passes within ``start_clear`` of the start.
* Furniture stands flush against a wall or ``min_gap`` clear of it, and
  ``min_gap`` from every other piece: a gap is closed or wide, never in
  between. Nothing stands in front of a door, at the start, or at the ends
  of the terrain corridor.
* Terrain: one corridor with a ramp, a platform and steps down, the sizes
  of ``house.py`` (7 cm risers: the Lite3's limit). There is always a way
  round it.
* The check (``check``): on a grid made from the geoms themselves, a disc of
  radius ``clearance`` that starts at the start reaches every free cell,
  with the corridor closed. A plan that fails loses furniture, last piece
  first, until it passes.

The module needs numpy only. ``python -m star_nav_mujoco.rooms --help``
prints a plan, draws it and checks a range of seeds.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import math
import struct
import sys
import time
import typing
import zlib

import numpy as np

from star_nav_mujoco import house

KINDS = ('living', 'dining', 'bedroom', 'study')
# What the walls of ``Item.side`` are called.
WEST, EAST, SOUTH, NORTH = range(4)

RAMP_PITCH = math.radians(12.0)
TREAD = house.TREAD
CORRIDOR = 1.7  # the terrain corridor's width between its walls
_T = house.WALL_T
_ATTEMPTS = 20  # layouts tried for one seed before giving up
_EPS = 1e-6


@dataclasses.dataclass(frozen=True)
class Config:
  """What to generate. The same ``Config`` gives the same ``Plan``."""
  seed: int = 1
  size: tuple[float, float] = (11.0, 11.0)  # between the outer walls' centres
  # Fewest and most. A plot gets as many as fit: a wall keeps start_clear
  # from the start, so with the start in the middle a plot with both sides
  # under about 8.2 m stays one room.
  rooms: tuple[int, int] = (2, 4)
  min_room: float = 3.0  # a room's shortest side
  door: tuple[float, float] = (1.2, 2.0)  # narrowest and widest
  clutter: float = 0.5  # 0: empty rooms; 1: about a piece per 4 m2 of floor
  terrain: bool = True  # the corridor with the ramp and the steps
  step: float = house.STEP  # riser; the Lite3 climbs 7 cm, not 10 cm
  min_gap: float = 1.1  # an open gap is at least this wide
  # The check's disc: what the frontier explorer keeps clear with the T1
  # (obstacles_inflation + 0.1 m; the Lite3: 0.4 m). 2 * clearance < min_gap.
  clearance: float = 0.45
  start: tuple[float, float] = (0.0, 0.0)
  start_clear: float = 1.0  # nothing within this of the start


class Rect(typing.NamedTuple):
  x0: float
  y0: float
  x1: float
  y1: float

  @property
  def w(self) -> float:
    return self.x1 - self.x0

  @property
  def h(self) -> float:
    return self.y1 - self.y0

  @property
  def area(self) -> float:
    return self.w * self.h

  @property
  def centre(self) -> tuple[float, float]:
    return (self.x0 + self.x1) / 2, (self.y0 + self.y1) / 2

  def grow(self, m: float) -> 'Rect':
    return Rect(self.x0 - m, self.y0 - m, self.x1 + m, self.y1 + m)

  def overlaps(self, o: 'Rect') -> bool:
    """True when the interiors meet (touching is not overlapping)."""
    return (self.x0 < o.x1 - _EPS and o.x0 < self.x1 - _EPS and
            self.y0 < o.y1 - _EPS and o.y0 < self.y1 - _EPS)

  def gap(self, o: 'Rect') -> float:
    """Distance to ``o``; 0 when they touch or overlap."""
    dx = max(o.x0 - self.x1, self.x0 - o.x1, 0.0)
    dy = max(o.y0 - self.y1, self.y0 - o.y1, 0.0)
    return math.hypot(dx, dy)


@dataclasses.dataclass(frozen=True)
class Door:
  axis: int  # 0: in a wall along y, at x = c; 1: in a wall along x, at y = c
  c: float
  lo: float
  hi: float

  def zone(self, depth: float, side: float = 0.2) -> Rect:
    """The floor to keep clear on both sides of the door."""
    if self.axis == 0:
      return Rect(self.c - depth, self.lo - side, self.c + depth, self.hi + side)
    return Rect(self.lo - side, self.c - depth, self.hi + side, self.c + depth)


@dataclasses.dataclass(frozen=True)
class Wall:
  """A wall between rooms, with its doors."""
  axis: int  # as Door.axis
  c: float
  lo: float
  hi: float
  doors: tuple[Door, ...]


@dataclasses.dataclass(frozen=True)
class Room:
  kind: str  # one of KINDS
  rect: Rect  # between the walls' centres

  @property
  def floor(self) -> Rect:
    return self.rect.grow(-_T)


@dataclasses.dataclass(frozen=True)
class Item:
  """A piece of furniture: a footprint and what stands on it."""
  kind: str  # a key of FURNITURE
  room: int
  rect: Rect
  side: int  # the wall its back is to (WEST...); free pieces: where it faces
  height: float
  seats: int = 0  # dining: chairs on each long side


@dataclasses.dataclass(frozen=True)
class Terrain:
  """The corridor: lead-in, ramp, platform, steps, lead-out, between walls."""
  room: int
  axis: int  # 0: along x; 1: along y
  up: int  # +1: the ramp rises towards +x (+y); -1: towards -x (-y)
  rect: Rect  # with its walls
  lead_in: float
  platform: float
  lead_out: float
  risers: int
  step: float

  @property
  def rise(self) -> float:
    return self.risers * self.step

  @property
  def run(self) -> float:
    return self.rise / math.tan(RAMP_PITCH)

  def ends(self, depth: float) -> tuple[Rect, Rect]:
    """The floor before the lower and beyond the upper end."""
    r = self.rect
    if self.axis == 0:
      return Rect(r.x0 - depth, r.y0, r.x0, r.y1), Rect(r.x1, r.y0, r.x1 + depth, r.y1)
    return Rect(r.x0, r.y0 - depth, r.x1, r.y0), Rect(r.x0, r.y1, r.x1, r.y1 + depth)


# kind: (placing, depth from the wall, length along it, height); m.
FURNITURE = {
    'sofa': ('wall', (0.85, 0.85), (1.6, 2.2), (0.8, 0.8)),
    'armchair': ('wall', (0.8, 0.8), (0.8, 0.8), (0.8, 0.8)),
    'bookshelf': ('wall', (0.3, 0.3), (0.8, 1.6), (1.2, 1.8)),
    'cabinet': ('wall', (0.4, 0.55), (0.8, 1.4), (0.7, 1.0)),
    'bed': ('wall', (2.0, 2.0), (1.2, 1.6), (0.45, 0.45)),
    'desk': ('wall', (0.85, 0.85), (1.1, 1.5), (0.75, 0.75)),  # with a chair
    'plant': ('wall', (0.3, 0.5), None, (0.5, 0.9)),  # round
    'dining': ('free', (1.4, 1.6), (1.2, 1.6), (0.75, 0.75)),  # with chairs
    'table': ('free', (0.7, 1.0), (1.0, 1.4), (0.75, 0.75)),  # the Lite3 fits under it
    'coffee': ('free', (0.5, 0.6), (0.9, 1.1), (0.4, 0.4)),
    'ottoman': ('free', (0.5, 0.5), (0.5, 0.5), (0.4, 0.4)),
    'box': ('free', (0.3, 0.5), (0.3, 0.5), (0.15, 0.4)),  # too high to step over
}
# A room's first pieces, then what the rest is drawn from.
_FIRST = {'living': ('sofa',), 'dining': ('dining',), 'bedroom': ('bed',),
          'study': ('desk', 'bookshelf')}
_REST = {
    'living': ('armchair', 'coffee', 'bookshelf', 'plant', 'cabinet', 'ottoman',
               'box', 'plant'),
    'dining': ('cabinet', 'plant', 'bookshelf', 'box', 'armchair'),
    'bedroom': ('cabinet', 'armchair', 'plant', 'desk', 'box', 'ottoman'),
    'study': ('bookshelf', 'armchair', 'plant', 'table', 'box', 'cabinet'),
}
_ONCE = ('sofa', 'bed', 'dining', 'desk', 'coffee', 'table')


@dataclasses.dataclass
class Plan:
  cfg: Config
  rooms: list[Room]
  walls: list[Wall]
  items: list[Item]
  terrain: Terrain | None
  attempt: int = 0  # layouts thrown away before this one
  removed: int = 0  # pieces the check took out
  report: dict = dataclasses.field(default_factory=dict)  # of check()

  @property
  def doors(self) -> list[Door]:
    return [d for w in self.walls for d in w.doors]

  @property
  def half(self) -> tuple[float, float]:
    return self.cfg.size[0] / 2, self.cfg.size[1] / 2

  def geoms(self, wall_height: float = house.WALL_H) -> list[tuple]:
    """Every geom, as ``house.geoms`` lists them."""
    hx, hy = self.half
    h = wall_height
    g = [_wall(1, -hy, -hx, hx, h), _wall(1, hy, -hx, hx, h),
         _wall(0, -hx, -hy, hy, h), _wall(0, hx, -hy, hy, h)]
    for w in self.walls:
      at = w.lo
      for d in sorted(w.doors, key=lambda d: d.lo):
        g.append(_wall(w.axis, w.c, at, d.lo, h))
        at = d.hi
      g.append(_wall(w.axis, w.c, at, w.hi, h))
    if self.terrain is not None:
      g += _terrain_geoms(self.terrain, h)
    for item in self.items:
      g += _item_geoms(item)
    return g

  def xml(self, wall_height: float = house.WALL_H) -> str:
    return house.to_xml(self.geoms(wall_height), self.half)

  def describe(self, full: bool = False) -> dict:
    """The plan as JSON data; ``full`` adds every footprint."""
    counts: dict[str, int] = {}
    for item in self.items:
      counts[item.kind] = counts.get(item.kind, 0) + 1
    t = self.terrain
    out = {
        'world': 'rooms', 'seed': self.cfg.seed, 'size': list(self.cfg.size),
        'rooms': [{'kind': r.kind, 'area': round(r.floor.area, 1)}
                  for r in self.rooms],
        'doors': [round(d.hi - d.lo, 2) for d in self.doors],
        'furniture': dict(sorted(counts.items())),
        'terrain': None if t is None else {
            'room': t.room, 'axis': 'xy'[t.axis], 'up': t.up,
            'rise': round(t.rise, 2), 'risers': t.risers,
            'length': round(t.rect.w if t.axis == 0 else t.rect.h, 2)},
        'attempt': self.attempt, 'removed': self.removed, 'check': self.report,
    }
    if full:
      for room, r in zip(out['rooms'], self.rooms):
        room['rect'] = _rounded(r.rect)
      out['doors'] = [{'axis': 'xy'[d.axis], 'at': d.c, 'from': d.lo, 'to': d.hi}
                      for d in self.doors]
      out['items'] = [{'kind': i.kind, 'room': i.room, 'rect': _rounded(i.rect),
                       'height': round(i.height, 2)} for i in self.items]
      if t is not None:
        out['terrain']['rect'] = _rounded(t.rect)
    return out


def _rounded(rect: Rect) -> list[float]:
  return [round(v, 2) for v in rect]


# Geoms -----------------------------------------------------------------

def _wall(axis, c, lo, hi, h):
  """A wall along y at x = c (axis 0) or along x at y = c (axis 1)."""
  if axis == 0:
    return house.box('', (c, (lo + hi) / 2, h / 2), (_T, (hi - lo) / 2, h / 2), house.WALL)
  return house.box('', ((lo + hi) / 2, c, h / 2), ((hi - lo) / 2, _T, h / 2), house.WALL)


def _along(axis, u, v, z):
  """(u along the axis, v across it, z) as (x, y, z)."""
  return (u, v, z) if axis == 0 else (v, u, z)


def _terrain_geoms(t: Terrain, wall_height: float) -> list[tuple]:
  r = t.rect
  lo, hi = (r.x0, r.x1) if t.axis == 0 else (r.y0, r.y1)
  v0, v1 = (r.y0, r.y1) if t.axis == 0 else (r.x0, r.x1)
  mid = (v0 + v1) / 2
  half_w = CORRIDOR / 2
  g = [_wall(1 - t.axis, v0 + _T, lo, hi, wall_height),
       _wall(1 - t.axis, v1 - _T, lo, hi, wall_height)]
  # u runs from the lower end; s turns it into the house's coordinate.
  origin = lo if t.up > 0 else hi
  s = t.up

  def slab(name, u0, u1, top, material=house.STONE):
    centre = _along(t.axis, origin + s * (u0 + u1) / 2, mid, top / 2)
    half = _along(t.axis, (u1 - u0) / 2, half_w, top / 2)
    return house.box(house.WALKABLE + name, centre, half[:2] + (top / 2,), material)

  u = t.lead_in
  # The ramp: a slab whose top runs from the floor to the platform.
  thick = 0.05
  length = math.hypot(t.run, t.rise)
  centre_u = u + t.run / 2 + thick * math.sin(RAMP_PITCH)
  centre = _along(t.axis, origin + s * centre_u, mid,
                  t.rise / 2 - thick * math.cos(RAMP_PITCH))
  half = _along(t.axis, length / 2, half_w, thick)[:2] + (thick,)
  # About x a positive angle lifts +y; about y it lowers +x.
  euler = (0.0, -s * RAMP_PITCH, 0.0) if t.axis == 0 else (s * RAMP_PITCH, 0.0, 0.0)
  g.append(house.box(house.WALKABLE + 'ramp', centre, half, house.STONE, euler))
  u += t.run
  g.append(slab('platform', u, u + t.platform, t.rise))
  u += t.platform
  for i in range(t.risers - 1):
    g.append(slab(f'step{i}', u, u + TREAD, t.rise - (i + 1) * t.step))
    u += TREAD
  return g


def _item_geoms(item: Item) -> list[tuple]:
  r = item.rect
  cx, cy = r.centre
  kind = item.kind
  # u along the wall the piece backs on, v from that wall into the room.
  across = item.side in (WEST, EAST)
  depth, length = (r.w, r.h) if across else (r.h, r.w)

  def at(u, v):
    """(u from the middle, v from the back) as (x, y)."""
    if item.side == WEST:
      return r.x0 + v, cy + u
    if item.side == EAST:
      return r.x1 - v, cy + u
    if item.side == SOUTH:
      return cx + u, r.y0 + v
    return cx + u, r.y1 - v

  def block(u, half_u, v0, v1, z0, z1, material):
    x, y = at(u, (v0 + v1) / 2)
    hu, hv = half_u, (v1 - v0) / 2
    half = (hv, hu) if across else (hu, hv)
    return house.box('', (x, y, (z0 + z1) / 2), half + ((z1 - z0) / 2,), material)

  def legs(u, half_u, v0, v1, top):
    x, y = at(u, (v0 + v1) / 2)
    hu, hv = half_u, (v1 - v0) / 2
    return house.table(x, y, *((hv, hu) if across else (hu, hv)), top)

  if kind in ('sofa', 'armchair'):
    return [block(0, length / 2, 0, depth, 0, 0.42, house.FABRIC),
            block(0, length / 2, 0, 0.2, 0.42, item.height, house.FABRIC)]
  if kind in ('bookshelf', 'cabinet'):
    return [block(0, length / 2, 0, depth, 0, item.height, house.WOOD)]
  if kind == 'bed':
    return [block(0, length / 2, 0, 0.06, 0, 0.9, house.WOOD),
            block(0, length / 2, 0.06, depth, 0, item.height, house.FABRIC)]
  if kind == 'desk':
    return legs(0, length / 2, 0, 0.6, item.height) + legs(0, 0.2, 0.45, 0.85, 0.45)
  if kind == 'dining':
    g = legs(0, length / 2, 0.3, depth - 0.3, item.height)
    for v in (0.2, depth - 0.2):
      for i in range(item.seats):
        u = (i + 0.5) * length / item.seats - length / 2
        g += legs(u, 0.2, v - 0.2, v + 0.2, 0.45)
    return g
  if kind in ('table', 'coffee'):
    return legs(0, length / 2, 0, depth, item.height)
  if kind == 'ottoman':
    return [block(0, length / 2, 0, depth, 0, item.height, house.FABRIC)]
  if kind == 'box':
    return [block(0, length / 2, 0, depth, 0, item.height, house.RED)]
  if kind == 'plant':
    return [('cylinder', '', (cx, cy, item.height / 2), (r.w / 2, item.height / 2),
             house.GREEN, None)]
  raise ValueError(f'unknown furniture: {kind}')


# Layout ----------------------------------------------------------------

def _near(p, axis, c, lo, hi) -> float:
  """Distance from point ``p`` to a wall's centre line."""
  along, across = (p[1], p[0]) if axis == 0 else (p[0], p[1])
  return math.hypot(across - c, along - min(max(along, lo), hi))


def _split(leaf: Rect, walls: list[Wall], cfg: Config, rng):
  """Splits ``leaf`` in two with a wall and a door, or returns None."""
  # Across the longer side, unless the room is nearly square.
  axis = int(rng.integers(2)) if max(leaf.w, leaf.h) < 1.25 * min(leaf.w, leaf.h) \
      else (0 if leaf.w > leaf.h else 1)
  for axis in (axis, 1 - axis):
    lo, hi = (leaf.x0, leaf.x1) if axis == 0 else (leaf.y0, leaf.y1)
    w_lo, w_hi = (leaf.y0, leaf.y1) if axis == 0 else (leaf.x0, leaf.x1)
    margin = max(cfg.min_room, 0.3 * (hi - lo))
    if hi - lo < 2 * margin or w_hi - w_lo < cfg.door[0] + 1.0:
      continue
    for _ in range(20):
      c = round(float(rng.uniform(lo + margin, hi - margin)), 1)
      if _near(cfg.start, axis, c, w_lo, w_hi) < cfg.start_clear + _T:
        continue
      # The new wall ends on two walls across it: not in one of their doors.
      if any(d.lo - 0.5 < c < d.hi + 0.5
             for w in walls if w.axis != axis and
             (abs(w.c - w_lo) < _EPS or abs(w.c - w_hi) < _EPS)
             for d in w.doors):
        continue
      doors = _doors(axis, c, w_lo, w_hi, cfg, rng)
      wall = Wall(axis, c, w_lo, w_hi, doors)
      if axis == 0:
        return Rect(leaf.x0, leaf.y0, c, leaf.y1), Rect(c, leaf.y0, leaf.x1, leaf.y1), wall
      return Rect(leaf.x0, leaf.y0, leaf.x1, c), Rect(leaf.x0, c, leaf.x1, leaf.y1), wall
  return None


def _doors(axis, c, lo, hi, cfg: Config, rng) -> tuple[Door, ...]:
  """One door in a wall, two in some long ones; 0.5 m of wall at each end."""
  def door():
    width = min(float(rng.uniform(*cfg.door)), hi - lo - 1.0)
    at = round(float(rng.uniform(lo + 0.5, hi - 0.5 - width)), 1)
    return Door(axis, c, at, round(at + width, 2))

  doors = [door()]
  if hi - lo >= 6.0 and rng.random() < 0.5:
    for _ in range(10):
      d = door()
      if d.lo > doors[0].hi + 1.5 or d.hi < doors[0].lo - 1.5:
        doors.append(d)
        break
  return tuple(doors)


def _layout(cfg: Config, rng) -> tuple[list[Room], list[Wall]]:
  hx, hy = cfg.size[0] / 2, cfg.size[1] / 2
  leaves = [Rect(-hx, -hy, hx, hy)]
  walls: list[Wall] = []
  count = int(rng.integers(cfg.rooms[0], cfg.rooms[1] + 1))
  while len(leaves) < count:
    for i in sorted(range(len(leaves)), key=lambda i: -leaves[i].area):
      split = _split(leaves[i], walls, cfg, rng)
      if split is not None:
        leaves[i:i + 1] = split[:2]
        walls.append(split[2])
        break
    else:
      break  # no room can be split again
  # The largest room is the living room; the others draw their kinds.
  order = sorted(range(len(leaves)), key=lambda i: -leaves[i].area)
  kinds = ['living'] + [str(k) for k in rng.permutation(KINDS[1:])] + \
      [str(k) for k in rng.choice(KINDS[1:], size=max(0, len(leaves) - 4))]
  rooms = [None] * len(leaves)
  for kind, i in zip(kinds, order):
    rooms[i] = Room(kind, leaves[i])
  return rooms, walls


# Furniture and terrain -------------------------------------------------

def _between(rng, lo: float, hi: float) -> float | None:
  """A place from lo to hi, to the centimetre; None when hi is below lo."""
  if hi < lo - _EPS:
    return None
  return round(float(rng.uniform(lo, max(lo, hi))), 2)


class _Placer:
  """Places footprints in one room under the gap rule."""

  def __init__(self, cfg: Config, floor: Rect, keep: list[Rect], solid: list[Rect], rng):
    self.cfg = cfg
    self.floor = floor
    self.keep = keep  # floor nothing may stand on
    self.solid = solid  # footprints already there
    self.rng = rng

  def fits(self, r: Rect) -> bool:
    f, gap = self.floor, self.cfg.min_gap
    if r.x0 < f.x0 - _EPS or r.y0 < f.y0 - _EPS or r.x1 > f.x1 + _EPS or r.y1 > f.y1 + _EPS:
      return False
    # To each wall: against it, or a gap one can walk through.
    for g in (r.x0 - f.x0, f.x1 - r.x1, r.y0 - f.y0, f.y1 - r.y1):
      if _EPS < g < gap - _EPS:
        return False
    return (not any(r.overlaps(k) for k in self.keep) and
            all(r.gap(s) >= gap - _EPS for s in self.solid))

  def _slide(self, lo: float, hi: float, length: float) -> float | None:
    """Where a piece of ``length`` starts along a wall from lo to hi."""
    at = _between(self.rng, lo, hi - length)
    if at is None:
      return None
    # Nearly in a corner: into the corner.
    if at - lo < self.cfg.min_gap:
      at = lo
    elif hi - (at + length) < self.cfg.min_gap:
      at = hi - length
    return at

  def against(self, depth: float, length: float, side: int | None = None):
    """A footprint with its back to a wall; returns (rect, side) or None."""
    f = self.floor
    side = int(self.rng.integers(4)) if side is None else side
    if side in (WEST, EAST):
      at = self._slide(f.y0, f.y1, length)
      if at is None:
        return None
      x0 = f.x0 if side == WEST else f.x1 - depth
      r = Rect(x0, at, x0 + depth, at + length)
    else:
      at = self._slide(f.x0, f.x1, length)
      if at is None:
        return None
      y0 = f.y0 if side == SOUTH else f.y1 - depth
      r = Rect(at, y0, at + length, y0 + depth)
    return (r, side) if self.fits(r) else None

  def free(self, depth: float, length: float):
    """A footprint clear of every wall; returns (rect, side) or None."""
    f, gap = self.floor, self.cfg.min_gap
    side = int(self.rng.integers(4))
    w, h = (depth, length) if side in (WEST, EAST) else (length, depth)
    x0 = _between(self.rng, f.x0 + gap, f.x1 - gap - w)
    y0 = _between(self.rng, f.y0 + gap, f.y1 - gap - h)
    if x0 is None or y0 is None:
      return None
    r = Rect(x0, y0, x0 + w, y0 + h)
    return (r, side) if self.fits(r) else None


def _place_terrain(cfg: Config, rooms: list[Room], keep: list[Rect], rng) -> Terrain | None:
  width = CORRIDOR + 4 * _T
  end = max(cfg.min_gap, 1.0)  # clear floor before and beyond the corridor
  for room in sorted(range(len(rooms)), key=lambda i: -rooms[i].rect.area):
    placer = _Placer(cfg, rooms[room].floor, keep, [], rng)
    f = placer.floor
    for _ in range(40):
      axis = int(rng.integers(2))
      risers = int(rng.integers(2, 4))
      t = Terrain(room, axis, int(rng.choice((-1, 1))), Rect(0, 0, 0, 0),
                  lead_in=round(float(rng.uniform(0.5, 1.0)), 2),
                  platform=round(float(rng.uniform(1.2, 1.8)), 2),
                  lead_out=round(float(rng.uniform(0.4, 0.6)), 2),
                  risers=risers, step=cfg.step)
      length = round(t.lead_in + t.run + t.platform + (risers - 1) * TREAD + t.lead_out, 2)
      lo, hi = (f.x0, f.x1) if axis == 0 else (f.y0, f.y1)
      at = _between(rng, lo + end, hi - end - length)
      if at is None:
        continue
      # Against a side wall of the room, or clear of both.
      v_lo, v_hi = (f.y0, f.y1) if axis == 0 else (f.x0, f.x1)
      choice = int(rng.integers(3))
      if choice == 0:
        v = v_lo
      elif choice == 1:
        v = v_hi - width
      else:
        v = _between(rng, v_lo + cfg.min_gap, v_hi - cfg.min_gap - width)
        if v is None:
          continue
      rect = Rect(at, v, at + length, v + width) if axis == 0 else \
          Rect(v, at, v + width, at + length)
      if placer.fits(rect):
        return dataclasses.replace(t, rect=rect)
  return None


def _furnish(cfg: Config, index: int, room: Room, keep: list[Rect],
             solid: list[Rect], rng) -> list[Item]:
  placer = _Placer(cfg, room.floor, keep, list(solid), rng)
  target = int(round(cfg.clutter * room.floor.area / 4.0))
  wanted = list(_FIRST[room.kind])[:target]
  items: list[Item] = []
  tries = 0
  while len(items) < target and tries < 12 * max(target, 1):
    tries += 1
    kind = wanted.pop(0) if wanted else str(rng.choice(_REST[room.kind]))
    if kind in _ONCE and any(i.kind == kind for i in items):
      continue
    mode, depth, length, height = FURNITURE[kind]
    d = round(float(rng.uniform(*depth)), 2)
    l = d if length is None else round(float(rng.uniform(*length)), 2)
    for attempt in range(12):
      # A free-standing piece that finds no room goes against a wall.
      spot = placer.free(d, l) if mode == 'free' and attempt < 8 else placer.against(d, l)
      if spot is not None:
        break
    else:
      continue
    rect, side = spot
    seats = 0
    if kind == 'dining':
      seats = 2 if l >= 1.4 else 1
    items.append(Item(kind, index, rect, side, round(float(rng.uniform(*height)), 2), seats))
    placer.solid.append(rect)
  return items


def _build(cfg: Config, rng, attempt: int) -> Plan:
  rooms, walls = _layout(cfg, rng)
  s = cfg.start
  keep = [Rect(s[0] - cfg.start_clear, s[1] - cfg.start_clear,
               s[0] + cfg.start_clear, s[1] + cfg.start_clear)]
  keep += [d.zone(max(cfg.min_gap, 1.0)) for w in walls for d in w.doors]
  terrain = _place_terrain(cfg, rooms, keep, rng) if cfg.terrain else None
  solid: list[list[Rect]] = [[] for _ in rooms]
  if terrain is not None:
    solid[terrain.room].append(terrain.rect)
    keep = keep + list(terrain.ends(max(cfg.min_gap, 1.0)))
  items: list[Item] = []
  for i, room in enumerate(rooms):
    items += _furnish(cfg, i, room, keep, solid[i], rng)
  return Plan(cfg, rooms, walls, items, terrain, attempt)


# The check -------------------------------------------------------------

RESOLUTION = 0.05
_MARGIN = 0.2  # the grid reaches this far beyond the outer walls' centres


def _cells(lo: float, hi: float, origin: float, n: int) -> slice:
  """The cells an interval touches."""
  a = int(math.floor((lo - origin) / RESOLUTION + _EPS))
  b = int(math.ceil((hi - origin) / RESOLUTION - _EPS))
  return slice(max(a, 0), min(max(b, a + 1), n))


def occupancy(plan: Plan, robot_height: float = 1.2, max_step: float = 0.09,
              wall_height: float = house.WALL_H) -> np.ndarray:
  """The cells a robot cannot stand in, ``[y, x]``, from the plan's geoms.

  A geom counts when it is higher than ``max_step`` and starts below
  ``robot_height``; the terrain's surfaces (``walk/``) do not. Cell (0, 0)
  is at ``-half - 0.2`` m; cells are 0.05 m.
  """
  hx, hy = plan.half
  nx = int(round((2 * hx + 2 * _MARGIN) / RESOLUTION))
  ny = int(round((2 * hy + 2 * _MARGIN) / RESOLUTION))
  ox, oy = -hx - _MARGIN, -hy - _MARGIN
  grid = np.zeros((ny, nx), dtype=bool)
  for kind, name, centre, half, _, _ in plan.geoms(wall_height):
    if name.startswith(house.WALKABLE):
      continue
    hz = half[2] if kind == 'box' else half[1]
    if centre[2] + hz <= max_step or centre[2] - hz >= robot_height:
      continue
    rx, ry = (half[0], half[1]) if kind == 'box' else (half[0], half[0])
    ys = _cells(centre[1] - ry, centre[1] + ry, oy, ny)
    xs = _cells(centre[0] - rx, centre[0] + rx, ox, nx)
    if kind == 'box':
      grid[ys, xs] = True
    else:
      y = oy + (np.arange(ys.start, ys.stop) + 0.5) * RESOLUTION - centre[1]
      x = ox + (np.arange(xs.start, xs.stop) + 0.5) * RESOLUTION - centre[0]
      grid[ys, xs] |= np.hypot(*np.meshgrid(x, y)) <= rx + RESOLUTION / 2
  return grid


def _mark(grid: np.ndarray, plan: Plan, rect: Rect) -> None:
  hx, hy = plan.half
  ny, nx = grid.shape
  grid[_cells(rect.y0, rect.y1, -hy - _MARGIN, ny),
       _cells(rect.x0, rect.x1, -hx - _MARGIN, nx)] = True


def _cell(plan: Plan, x: float, y: float) -> tuple[int, int]:
  hx, hy = plan.half
  return (int((y + hy + _MARGIN) / RESOLUTION), int((x + hx + _MARGIN) / RESOLUTION))


def inflate(grid: np.ndarray, radius: float) -> np.ndarray:
  """``grid`` grown by ``radius``: where a disc's centre cannot be."""
  n = int(math.ceil(radius / RESOLUTION))
  out = grid.copy()
  ny, nx = grid.shape
  for dy in range(-n, n + 1):
    for dx in range(-n, n + 1):
      if (dx or dy) and math.hypot(dx, dy) * RESOLUTION <= radius:
        out[max(dy, 0):ny + min(dy, 0), max(dx, 0):nx + min(dx, 0)] |= \
            grid[max(-dy, 0):ny + min(-dy, 0), max(-dx, 0):nx + min(-dx, 0)]
  return out


def reachable(free: np.ndarray, seed: tuple[int, int]) -> np.ndarray:
  """The cells of ``free`` connected to ``seed`` (4-connected)."""
  reach = np.zeros_like(free)
  if not free[seed]:
    return reach
  reach[seed] = True
  count = 1
  while True:
    grown = reach.copy()
    grown[1:] |= reach[:-1]
    grown[:-1] |= reach[1:]
    grown[:, 1:] |= reach[:, :-1]
    grown[:, :-1] |= reach[:, 1:]
    grown &= free
    total = int(grown.sum())
    if total == count:
      return reach
    reach, count = grown, total


def check(plan: Plan) -> dict:
  """Can a disc of radius ``clearance`` go everywhere? See the module's text."""
  cfg = plan.cfg
  occ = occupancy(plan)
  blocked = occ.copy()
  if plan.terrain is not None:
    _mark(blocked, plan, plan.terrain.rect)
  free = ~inflate(blocked, cfg.clearance)
  reach = reachable(free, _cell(plan, *cfg.start))
  cell = RESOLUTION * RESOLUTION
  unreached = float((free & ~reach).sum()) * cell
  doors = sum(1 for d in plan.doors
              if reach[_cell(plan, *(d.zone(0.0, 0.0).centre))])
  rooms = sum(1 for r in plan.rooms if _any(reach, plan, r.floor))
  report = {
      'clearance': cfg.clearance,
      'free_m2': round(float((~occ).sum()) * cell - _outside(plan), 1),
      'reachable_m2': round(float(reach.sum()) * cell, 1),
      'unreached_m2': round(unreached, 2),
      'rooms': f'{rooms}/{len(plan.rooms)}',
      'doors': f'{doors}/{len(plan.doors)}',
  }
  ok = unreached == 0.0 and rooms == len(plan.rooms) and doors == len(plan.doors)
  if plan.terrain is not None:
    # Round it: both ends are reached with the corridor closed. Through it:
    # nothing stands between its walls.
    low, high = plan.terrain.ends(cfg.clearance + 0.1)
    around = _any(reach, plan, low) and _any(reach, plan, high)
    through = ~inflate(occ, cfg.clearance)
    r = plan.terrain.rect
    line = Rect(r.x0, (r.y0 + r.y1) / 2, r.x1, (r.y0 + r.y1) / 2 + RESOLUTION) \
        if plan.terrain.axis == 0 else \
        Rect((r.x0 + r.x1) / 2, r.y0, (r.x0 + r.x1) / 2 + RESOLUTION, r.y1)
    hx, hy = plan.half
    ny, nx = occ.shape
    inside = through[_cells(line.y0, line.y1, -hy - _MARGIN, ny),
                     _cells(line.x0, line.x1, -hx - _MARGIN, nx)]
    report['terrain'] = {'around': bool(around), 'through': bool(inside.all())}
    ok = ok and around and bool(inside.all())
  report['ok'] = bool(ok)
  return report


def _any(reach: np.ndarray, plan: Plan, rect: Rect) -> bool:
  hx, hy = plan.half
  ny, nx = reach.shape
  return bool(reach[_cells(rect.y0, rect.y1, -hy - _MARGIN, ny),
                    _cells(rect.x0, rect.x1, -hx - _MARGIN, nx)].any())


def _outside(plan: Plan) -> float:
  """The grid's area beyond the outer walls' inner faces."""
  hx, hy = plan.half
  return ((2 * hx + 2 * _MARGIN) * (2 * hy + 2 * _MARGIN) -
          (2 * hx + 2 * _T) * (2 * hy + 2 * _T))


def generate(cfg: Config | None = None) -> Plan:
  """The plan of ``cfg``: always the same one, and one that passes ``check``."""
  cfg = cfg or Config()
  if cfg.min_gap < 2 * cfg.clearance + 3 * RESOLUTION:
    raise ValueError('min_gap must be more than 2 * clearance + 0.15 m: the '
                     'check could not pass a gap the rule allows')
  if min(cfg.size) < 2 * cfg.min_room:
    raise ValueError('the house is too small for two rooms of min_room')
  for attempt in range(_ATTEMPTS):
    plan = _build(cfg, np.random.default_rng((cfg.seed, attempt)), attempt)
    while True:
      plan.report = check(plan)
      if plan.report['ok'] or not plan.items:
        break
      plan.items.pop()
      plan.removed += 1
    if plan.report['ok']:
      return plan
  raise RuntimeError(f'no house passed the check for seed {cfg.seed}')


def xml(plan: Plan, wall_height: float = house.WALL_H) -> str:
  """The plan's geoms as MJCF, for ``scene.build_xml(extra=...)``."""
  return plan.xml(wall_height)


# Drawing ---------------------------------------------------------------

_LETTERS = {'sofa': 'S', 'armchair': 'a', 'bookshelf': 'K', 'cabinet': 'C',
            'bed': 'B', 'desk': 'd', 'plant': 'p', 'dining': 'D', 'table': 'T',
            'coffee': 'c', 'ottoman': 'o', 'box': 'x'}
_COLOURS = {'sofa': (120, 140, 190), 'armchair': (120, 140, 190),
            'ottoman': (120, 140, 190), 'bed': (150, 165, 205),
            'bookshelf': (150, 105, 60), 'cabinet': (150, 105, 60),
            'desk': (190, 150, 100), 'dining': (190, 150, 100),
            'table': (205, 175, 130), 'coffee': (205, 175, 130),
            'box': (200, 60, 50), 'plant': (70, 150, 80)}


def _regions(plan: Plan):
  """(rect, letter, colour) from the floor up: terrain, furniture, walls."""
  t = plan.terrain
  if t is not None:
    yield t.rect, '=', (165, 165, 160)
  for item in plan.items:
    yield item.rect, _LETTERS[item.kind], _COLOURS[item.kind]
  for kind, _, centre, half, material, _ in plan.geoms():
    if kind == 'box' and material == house.WALL:
      yield (Rect(centre[0] - half[0], centre[1] - half[1],
                  centre[0] + half[0], centre[1] + half[1]), '#', (40, 40, 45))


def ascii_map(plan: Plan, cell: float = 0.25) -> str:
  """The plan from above, +y up; two characters to a cell."""
  hx, hy = plan.half
  nx, ny = int(round(2 * hx / cell)), int(round(2 * hy / cell))
  rows = [['.'] * nx for _ in range(ny)]
  # Walls first, and the cells they pass through: they are thinner than a
  # cell. Then what covers a quarter of a cell or more, beside the walls.
  for rect, letter, _ in sorted(_regions(plan), key=lambda r: r[1] != '#'):
    m = cell / 2 if letter == '#' else cell / 4
    for j in range(ny):
      for i in range(nx):
        x, y = -hx + (i + 0.5) * cell, -hy + (j + 0.5) * cell
        if rows[j][i] != '#' and \
            rect.x0 - m <= x <= rect.x1 + m and rect.y0 - m <= y <= rect.y1 + m:
          rows[j][i] = letter
  sx, sy = plan.cfg.start
  rows[int((sy + hy) / cell)][int((sx + hx) / cell)] = '@'
  legend = ' '.join(f'{v}={k}' for k, v in _LETTERS.items())
  return '\n'.join(''.join(c * 2 for c in row) for row in reversed(rows)) + \
      f'\n@=start #=wall ==terrain {legend}\n'


def png(plan: Plan, path: str, scale: int = 50) -> None:
  """Writes the plan from above (+y up, ``scale`` pixels to a metre)."""
  hx, hy = plan.half
  nx, ny = int(round(2 * hx * scale)), int(round(2 * hy * scale))
  img = np.full((ny, nx, 3), (236, 226, 208), dtype=np.uint8)

  def px(rect):
    return (slice(max(int(round((rect.y0 + hy) * scale)), 0),
                  int(round((rect.y1 + hy) * scale))),
            slice(max(int(round((rect.x0 + hx) * scale)), 0),
                  int(round((rect.x1 + hx) * scale))))

  for rect, _, colour in _regions(plan):
    img[px(rect)] = colour
  for d in plan.doors:  # where to walk through
    img[px(d.zone(0.04, 0.0))] = (250, 215, 90)
  t = plan.terrain
  if t is not None:
    # Darker towards the platform: which way is up.
    r = t.rect
    for k in range(10):
      f = (k + 0.5) / 10 if t.up > 0 else 1 - (k + 0.5) / 10
      part = Rect(r.x0 + k * r.w / 10, r.y0 + 2 * _T, r.x0 + (k + 1) * r.w / 10,
                  r.y1 - 2 * _T) if t.axis == 0 else \
          Rect(r.x0 + 2 * _T, r.y0 + k * r.h / 10, r.x1 - 2 * _T,
               r.y0 + (k + 1) * r.h / 10)
      shade = int(200 - 70 * math.sin(math.pi * min(f * 1.4, 1.0) / 2))
      img[px(part)] = (shade, shade, shade - 5)
  s = plan.cfg.start  # a cross
  img[px(Rect(s[0] - 0.2, s[1] - 0.04, s[0] + 0.2, s[1] + 0.04))] = (190, 0, 150)
  img[px(Rect(s[0] - 0.04, s[1] - 0.2, s[0] + 0.04, s[1] + 0.2))] = (190, 0, 150)
  raw = b''.join(b'\x00' + row.tobytes() for row in img[::-1])

  def chunk(tag, data):
    body = tag + data
    return struct.pack('>I', len(data)) + body + struct.pack('>I', zlib.crc32(body))

  with open(path, 'wb') as f:
    f.write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', nx, ny, 8, 2, 0, 0, 0)) +
            chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b''))


# Command line ----------------------------------------------------------

def add_arguments(ap) -> None:
  """The options that shape a house, shared with ``python -m star_nav_mujoco``."""
  ap.add_argument('--rooms-size', type=float, nargs=2, default=(11.0, 11.0),
                  metavar=('X', 'Y'), help='the house, m (default: 11 11, which '
                  "fits the launch files' exploration area)")
  ap.add_argument('--rooms-count', type=int, nargs=2, default=(2, 4),
                  metavar=('MIN', 'MAX'), help='rooms (default: 2 4)')
  ap.add_argument('--clutter', type=float, default=0.5,
                  help='furniture: 0 none, 1 about a piece per 4 m2 (default: 0.5)')
  ap.add_argument('--no-terrain', action='store_true',
                  help='no corridor with a ramp and steps')


def config(args, seed: int, start=(0.0, 0.0)) -> Config:
  """The ``Config`` of parsed ``add_arguments`` options."""
  return Config(seed=seed, size=tuple(args.rooms_size), rooms=tuple(args.rooms_count),
                clutter=args.clutter, terrain=not args.no_terrain,
                start=(float(start[0]), float(start[1])))


def _seeds(text: str) -> list[int]:
  out: list[int] = []
  for part in text.split(','):
    a, _, b = part.partition('-')
    out += range(int(a), int(b or a) + 1)
  return out


def sweep(args, seeds: list[int]) -> dict:
  """Generates every seed; what came out, as one JSON object."""
  t0 = time.perf_counter()
  rooms: dict[str, int] = {}
  failed, repaired, retried, terrain, pieces = [], [], [], 0, []
  for seed in seeds:
    try:
      plan = generate(config(args, seed))
    except RuntimeError:
      failed.append(seed)
      continue
    key = str(len(plan.rooms))
    rooms[key] = rooms.get(key, 0) + 1
    terrain += plan.terrain is not None
    pieces.append(len(plan.items))
    if plan.removed:
      repaired.append(seed)
    if plan.attempt:
      retried.append(seed)
  return {
      'seeds': len(seeds), 'ok': len(seeds) - len(failed), 'failed': failed,
      'rooms': dict(sorted(rooms.items())), 'with_terrain': terrain,
      'furniture': {'min': min(pieces, default=0), 'max': max(pieces, default=0),
                    'mean': round(float(np.mean(pieces)), 1) if pieces else 0},
      'repaired': repaired, 'retried': retried,
      'seconds_each': round((time.perf_counter() - t0) / max(len(seeds), 1), 3),
  }


def main(argv: list[str] | None = None) -> int:
  ap = argparse.ArgumentParser(
      prog='python -m star_nav_mujoco.rooms',
      description='Generates a house (--world rooms) and prints it as one '
      'line of JSON. Exit code 1: a house did not pass the check.')
  ap.add_argument('--seed', type=int, default=1)
  ap.add_argument('--seeds', metavar='A-B', type=_seeds,
                  help='generate a range of seeds (1-200, or 3,7,9) and '
                  'print what came out')
  add_arguments(ap)
  ap.add_argument('--full', action='store_true',
                  help='every footprint (rooms, doors, furniture), not the counts')
  ap.add_argument('--ascii', action='store_true',
                  help='draw the house as text instead of printing JSON')
  ap.add_argument('--png', metavar='FILE', help='also write a drawing from above')
  args = ap.parse_args(argv)
  if args.seeds:
    out = sweep(args, args.seeds)
    print(json.dumps(out))
    return 0 if out['ok'] == out['seeds'] else 1
  try:
    plan = generate(config(args, args.seed))
  except RuntimeError as e:
    print(json.dumps({'world': 'rooms', 'seed': args.seed, 'error': str(e)}))
    return 1
  if args.png:
    png(plan, args.png)
  if args.ascii:
    sys.stdout.write(ascii_map(plan))
  else:
    print(json.dumps(plan.describe(args.full)))
  return 0


if __name__ == '__main__':
  sys.exit(main())
