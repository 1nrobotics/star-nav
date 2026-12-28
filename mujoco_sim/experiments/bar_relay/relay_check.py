"""Whether a robot's arm or hand went into the bar, the bench or another robot, in recordings of relay_geometry.py.

    uv run --with scipy python .../relay_check.py runs/rec/*.npz

Only fingertip pads and a few other shapes collide in the simulation, so a hand can pass through things there and the
relay still counts it as a success. This looks at the vertices of every mesh of every robot instead, in each recorded
frame: how deep each one is inside the bar or a board of the bench (boxes, so that is exact), and inside the convex hull
of each mesh of another robot (a hull is bigger than a hollow part, so a hit there gets a second look). The fingers of a
robot against the bar, and the bases of the arms on the bench where they stand, are reported apart, not as faults.
"""

import argparse
import collections
import json
import re
import sys

import mujoco
import numpy as np
from scipy.spatial import ConvexHull

import lightmanip.simulation.relay as relay


def crossings(points, direction, a, b, c):
  """How many triangles a ray from each point crosses (Moller and Trumbore)."""
  e1, e2 = b - a, c - a
  p = np.cross(direction, e2)
  det = np.einsum("ij,ij->i", e1, p)
  good = np.abs(det) > 1e-12
  e1, e2, a, p, det = e1[good], e2[good], a[good], p[good], det[good]
  s = points[:, None, :] - a[None]
  u = np.einsum("kij,ij->ki", s, p) / det
  q = np.cross(s, e1[None])
  w = q @ direction / det
  t = np.einsum("kij,ij->ki", q, e2) / det
  return np.sum((u >= 0) & (w >= 0) & (u + w <= 1) & (t > 0), axis=1)


def nearest(p, a, b, c):
  """The distance from a point to the nearest of some triangles (Ericson, Real-Time Collision Detection 5.1.5)."""
  ab, ac, ap = b - a, c - a, p - a
  d1, d2 = np.einsum("ij,ij->i", ab, ap), np.einsum("ij,ij->i", ac, ap)
  bp, cp = p - b, p - c
  d3, d4 = np.einsum("ij,ij->i", ab, bp), np.einsum("ij,ij->i", ac, bp)
  d5, d6 = np.einsum("ij,ij->i", ab, cp), np.einsum("ij,ij->i", ac, cp)
  va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
  with np.errstate(divide="ignore", invalid="ignore"):
    denom = 1 / (va + vb + vc)
    v, w = vb * denom, vc * denom
    closest = a + ab * v[:, None] + ac * w[:, None]  # inside the face
    edge = [
      (d1 <= 0) & (d2 <= 0),
      (d3 >= 0) & (d4 <= d3),
      (d6 >= 0) & (d5 <= d6),
    ]
    closest[edge[0]], closest[edge[1]], closest[edge[2]] = a[edge[0]], b[edge[1]], c[edge[2]]

    def on(x0, x1, n, d):
      return x0 + (x1 - x0) * np.clip(n / d, 0, 1)[:, None]

    vcm = (vc <= 0) & (d1 >= 0) & (d3 <= 0) & ~edge[0] & ~edge[1]
    closest[vcm] = on(a, b, d1, d1 - d3)[vcm]
    vbm = (vb <= 0) & (d2 >= 0) & (d6 <= 0) & ~edge[0] & ~edge[2]
    closest[vbm] = on(a, c, d2, d2 - d6)[vbm]
    vam = (va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0) & ~edge[1] & ~edge[2]
    closest[vam] = on(b, c, d4 - d3, (d4 - d3) + (d5 - d6))[vam]
  return float(np.nanmin(np.linalg.norm(closest - p, axis=1)))


def owner(model, body):
  name = model.body(body).name
  return name.split("/")[0] if "/" in name else None


class Check:
  def __init__(self, seed):
    run = relay.Relay(seed, realtime=False)
    self.model, world = run.world.model, run.world
    m = self.model
    self.fingers = {}  # bodies of the fingers of each robot's hands, and what they are fixed to
    for name, member in world.crew.items():
      tips = set().union(*member.tips)
      self.fingers[name] = tips  # the palm they are fixed to does not count: it should not go into the bar
    run.world.close()
    self.faces = {}  # each mesh's triangles in the geom's frame, for vertices that are inside its hull
    self.meshes = []  # (geom, robot, body, vertices in the geom's frame)
    for g in range(m.ngeom):
      if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or (who := owner(m, m.geom_bodyid[g])) is None:
        continue
      mesh = m.geom_dataid[g]
      start, count = m.mesh_vertadr[mesh], m.mesh_vertnum[mesh]
      vertices = m.mesh_vert[start : start + count].astype(float)
      self.meshes.append((g, who, int(m.geom_bodyid[g]), vertices))
      first, faces = m.mesh_faceadr[mesh], m.mesh_facenum[mesh]
      self.faces[g] = vertices[m.mesh_face[first : first + faces]]
    self.hulls = {}  # each mesh's hull as half spaces in the geom's frame: normal @ p + offset <= 0 inside
    for g, _, _, vertices in self.meshes:
      hull = ConvexHull(vertices)
      self.hulls[g] = hull.equations[:, :3], hull.equations[:, 3]
    self.bar = int(m.body_geomadr[m.body("bar").id])
    names = {g: m.geom(g).name for g in range(m.ngeom)}
    self.boxes = {self.bar: "bar"} | {g: name for g, name in names.items() if name.startswith("bench/")}

  def frames(self, qpos, every):
    data = mujoco.MjData(self.model)
    for row in qpos[::every]:
      data.qpos[:] = row
      mujoco.mj_kinematics(self.model, data)
      mujoco.mj_comPos(self.model, data)
      yield data

  def run(self, path, every=1):
    """The deepest vertex for each (robot, body, thing), with when."""
    recording = np.load(path)
    times, qpos = recording["time"][::every], recording["qpos"]
    m, deepest = self.model, collections.defaultdict(lambda: (0.0, None))
    for time, data in zip(times, self.frames(qpos, every)):
      cache = {}

      def world(g, v, cache=cache, data=data):
        if g not in cache:
          cache[g] = data.geom_xpos[g] + v @ data.geom_xmat[g].reshape(3, 3).T
        return cache[g]

      for box in self.boxes:
        half, at, axes = m.geom_size[box], data.geom_xpos[box], data.geom_xmat[box].reshape(3, 3)
        reach = np.linalg.norm(half)
        for g, who, body, v in self.meshes:
          if np.linalg.norm(data.geom_xpos[g] - at) > reach + m.geom_rbound[g]:
            continue
          inside = (world(g, v) - at) @ axes
          depth = np.min(half - np.abs(inside), axis=1)
          if (d := depth.max()) > 0:
            self._keep(deepest, (who, m.body(body).name, self.boxes[box]), d, time)
      for g, who, body, v in self.meshes:  # into another robot
        for h, other, other_body, _ in self.meshes:
          if other == who:
            continue
          gap = np.linalg.norm(data.geom_xpos[g] - data.geom_xpos[h])
          if gap > m.geom_rbound[g] + m.geom_rbound[h]:
            continue
          normal, offset = self.hulls[h]
          local = (world(g, v) - data.geom_xpos[h]) @ data.geom_xmat[h].reshape(3, 3)
          depth = -np.max(local @ normal.T + offset, axis=1)
          if depth.max() > 0 and (d := self.inside(local[depth > 0], h)) > 0:
            self._keep(deepest, (who, m.body(body).name, m.body(other_body).name), d, time)
    return deepest

  def inside(self, points, h, most=300):
    """How deep the deepest of some points is inside the triangles of a mesh: rays out of it cross them an odd
    number of times, and the depth is the distance to the nearest triangle. 0 if none is inside."""
    if len(points) > most:
      points = points[np.argsort(-np.linalg.norm(points - points.mean(0), axis=1))[:most]]
    tri = self.faces[h]
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    votes = 0
    for direction in ((0.577, 0.577, 0.577), (-0.267, 0.802, -0.535), (0.913, -0.183, 0.365)):
      votes = votes + (crossings(points, np.array(direction), a, b, c) % 2)
    points = points[votes >= 2]
    if not len(points):
      return 0.0
    return float(max(nearest(p, a, b, c) for p in points))

  @staticmethod
  def _keep(deepest, key, depth, time):
    if depth > deepest[key][0]:
      deepest[key] = (float(depth), float(time))

  def kind(self, key):
    """normal: fingers on the bar, or an arm's base on the bench it stands on. fault: anything else."""
    who, body, thing = key
    body_id = self.model.body(body).id
    if thing == "bar" and body_id in self.fingers[who]:
      return "grip"
    if thing.startswith("bench/") and who in ("left", "right") and self.model.body_parentid[body_id] == 0:
      return "base"
    if thing.startswith("bench/") and who in ("left", "right") and "base" in body.split("/")[-1]:
      return "base"
    return "fault"


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("recordings", nargs="+", help="files that relay_geometry.py --keep wrote: <layout>_<error>.npz")
  parser.add_argument("--every", type=int, default=1, help="look at every n-th frame")
  parser.add_argument("--out", help="a JSON file for the results")
  args = parser.parse_args()
  checks, results = {}, []
  for path in args.recordings:
    seed = int(re.search(r"(\d+)_[\d.]+\.npz$", path).group(1))
    check = checks.setdefault(seed, Check(seed))
    found = check.run(path, args.every)
    rows = sorted(
      (
        {
          "robot": k[0],
          "body": k[1],
          "into": k[2],
          "mm": round(1000 * d, 1),
          "t": round(t, 2),
          "kind": check.kind(k),
        }
        for k, (d, t) in found.items()
      ),
      key=lambda row: -row["mm"],
    )
    worst = max((row["mm"] for row in rows if row["kind"] == "fault"), default=0)
    results.append({"recording": path, "worst_fault_mm": worst, "found": rows})
    print(path, "worst fault", worst, "mm;", [r for r in rows if r["kind"] == "fault"][:3], file=sys.stderr)
  if args.out:
    with open(args.out, "w") as out:
      json.dump(results, out, indent=1)


if __name__ == "__main__":
  main()
