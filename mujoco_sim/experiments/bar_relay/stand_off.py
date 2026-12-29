"""How far from its place may a robot stand and still take the bar out of the hand before it?

A mobile base arrives somewhere near its goal. This moves the G1 or the AS2 from its place in the relay by some meters
(world X, Y) and degrees, and runs the relay. Run it in a clone of lightmanip-deploy (README.md):

    uv run python .../stand_off.py as2 --offset 0 -0.5 30 --layout 100
"""

import argparse

import numpy as np

import lightmanip.simulation.relay as relay
from lightmanip.simulation.team import level
from relay_geometry import Geometry


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("robot", choices=("g1", "as2"))
  parser.add_argument("--offset", type=float, nargs=3, default=(0, 0, 0), metavar=("X", "Y", "DEGREES"))
  parser.add_argument("--layout", type=int, default=100)
  args = parser.parse_args()
  runner = relay.RUNNERS[args.robot]
  place, (x, y, turn) = runner.place, args.offset
  yaw = np.degrees(np.arctan2(place[1, 0], place[0, 0]))
  relay.RUNNERS[args.robot] = runner._replace(place=level(place[0, 3] + x, place[1, 3] + y, yaw + turn))
  run = Geometry(args.layout)
  arrived = run.run(150)
  takes = ["ok" if worked else "missed" for taker, giver, worked in run.tries if taker == args.robot and giver]
  print(args.robot, args.offset, "arrived" if arrived else "did not arrive", takes, run.problem or "", flush=True)
  run.world.close()


if __name__ == "__main__":
  main()
