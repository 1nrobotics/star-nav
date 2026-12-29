"""Can the G1's and the AS2's whole-body controllers be driven as a base?

They take a path of the hands, not a velocity. This moves the hands' path as a body at a velocity (forward m/s, turn
rad/s) would carry it, and prints where the base went. Run it in a clone of lightmanip-deploy (README.md):

    uv run python .../drive_base.py g1
    uv run python .../drive_base.py as2
"""

import argparse

import mujoco
import numpy as np

from lightmanip.robots import as2, g1
from lightmanip.simulation.team import World, level

ROBOTS = {"g1": g1.ROBOT, "as2": as2.ROBOT}
TRIALS = ((0.3, 0, 12), (0.5, 0, 8), (0.8, 0, 6), (0, 0.5, 6), (0.3, 0.4, 10))  # m/s, rad/s, seconds
ROW = 1 / 30  # seconds between two targets


def furnish(spec):
  spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[20, 20, 0.1])


def heading(q):
  return np.arctan2(2 * (q[3] * q[6] + q[4] * q[5]), 1 - 2 * (q[5] ** 2 + q[6] ** 2))


def drive(name, forward, turn, seconds):
  world = World({name: (ROBOTS[name], level(0, 0))}, furnish, False)
  member = world.crew[name]
  world.wait(world.time + 0.5)
  start = world.data.qpos[member.qpos[:7]].copy()
  base = level(start[0], start[1], np.degrees(heading(start)))
  held = np.linalg.inv(base) @ member.aims()  # the hands as the base sees them, all the way
  way, x, y, angle = [], 0.0, 0.0, 0.0
  for row in range(int(seconds / ROW)):
    speed = min(1, row * ROW)  # it starts within a second
    x, y = x + speed * forward * np.cos(angle) * ROW, y + speed * forward * np.sin(angle) * ROW
    angle += speed * turn * ROW
    way.append(base @ level(x, y, np.degrees(angle)) @ held)
  with world.lock:
    member.way, member.due = np.array(way), world.time
  lag, state = [], "ok"
  try:
    for tenth in range(1, int(seconds * 10) + 1):
      world.wait(world.time + 0.1)
      aim = way[min(len(way) - 1, tenth * 3)]
      lag.append(np.linalg.norm(member.hands()[:, :3, 3] - aim[:, :3, 3], axis=1).max())
      member.controller.check()
    world.wait(world.time + 1.5)
    member.controller.check()
  except RuntimeError as problem:
    state = str(problem)
  end = world.data.qpos[member.qpos[:7]].copy()
  went = np.linalg.inv(base) @ np.r_[end[:3], 1]
  turned = np.degrees((heading(end) - heading(start)) % (2 * np.pi))
  print(
    f"{name} {forward} m/s {turn} rad/s: wanted ({x:.2f}, {y:.2f}) m {np.degrees(angle):.0f} deg, "
    f"base went ({went[0]:.2f}, {went[1]:.2f}) m {(turned + 90) % 360 - 90:.0f} deg, "
    f"hand behind by {1000 * np.median(lag):.0f} mm (median), {1000 * max(lag):.0f} mm (most); {state}",
    flush=True,
  )
  world.close()


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("robot", choices=ROBOTS)
  name = parser.parse_args().robot
  for trial in TRIALS:
    drive(name, *trial)
