"""The relay with geometry instead of the LightManip-0 API. Run it in a clone of lightmanip-deploy (README.md).

    uv run python .../relay_geometry.py --crew left,right --layouts 0-9 --error 10

The bar's pose comes from the simulator, with a random error for each try. So this shows what the motion can do, and
nothing about seeing. g1 and as2 need their weights: git lfs pull
"""

import argparse
import json
import pathlib

import numpy as np

import lightmanip.simulation.relay as relay

INSIDE = 0.035  # meters from the bar's free end to where the fingers close
DEEPER = 0.012  # how far the fingertips go past the bar's middle line
BACK = 0.08  # from where the hand comes, against the direction of its fingers
NEAR = 0.003  # a walking robot's hand that stops farther than this from its goal aims past it by as much, and returns
BLOCKED = 0.02  # but not farther than this: such a hand is pressed against something, and is not only lagging
AGAIN = 2  # how many times at most


class Geometry(relay.Relay):
  def __init__(self, seed, error=0.0):
    super().__init__(seed, realtime=False)
    self.home = {name: hands for name, hands in self.home.items() if name in relay.RUNNERS}
    self.error, self.random = error, np.random.default_rng(seed + 100)
    self.log = []  # one record for each try: how near the hand came, the bar, the fingers

  def _take(self, giver, taker):
    """One try: to the free end in a straight line, close, and the giver lets go."""
    arm, member, world = relay.RUNNERS[taker].arm, self.world.crew[taker], self.world
    bar = world.pose().body("bar")
    middle, along = bar.xpos + self.random.normal(0, self.error, 3), bar.xmat.reshape(3, 3)[:, 0].copy()
    now = member.aims()
    at = middle
    if giver:
      held = world.crew[giver].hands()[relay.RUNNERS[giver].arm][:3, 3]
      along = along if along @ (middle - held) > 0 else -along
      at = middle + along * (relay.BAR[0] - INSIDE)
    x, y = now[arm, :3, 0], now[arm, :3, 1]  # as the hand is ready, but with its jaw exactly across the bar
    y = y - along * (y @ along)
    y /= np.linalg.norm(y)
    x = x - y * (x @ y)
    x /= np.linalg.norm(x)
    goal = now.copy()
    goal[arm, :3, :3] = np.column_stack([x, y, np.cross(x, y)])
    goal[arm, :3, 3] = at + DEEPER * x
    before = goal.copy()
    before[arm, :3, 3] -= BACK * x
    world.play({taker: before})
    world.play({taker: goal})
    world.wait(world.time + 0.5)
    aim, corrections = goal.copy(), 0
    for _ in range(AGAIN if member.walks else 0):  # the humanoid's and the dog's hands stop beside the goal
      gap = member.hands()[arm, :3, 3] - goal[arm, :3, 3]
      if not NEAR < np.linalg.norm(gap) < BLOCKED:
        break
      aim[arm, :3, 3] -= gap
      world.play({taker: aim})
      world.wait(world.time + 0.5)
      corrections += 1
    hand = member.hands()[arm]
    miss = np.linalg.norm(hand[:3, 3] - goal[arm, :3, 3])
    turn = np.degrees(np.arccos(np.clip((np.trace(hand[:3, :3].T @ goal[arm, :3, :3]) - 1) / 2, -1, 1)))
    member.shut = np.where(np.arange(len(member.shut)) == arm, 1, member.shut)
    member.go(member.aims())  # the gripper only moves with new targets
    world.wait(world.time + 0.8)
    touching = world.touching("bar")
    tips = sorted(member.tips[arm])
    now_bar = world.pose().body("bar")
    ends = {}  # mm from the hand's TCP to the bar's nearer end, along the bar
    for name in (taker, giver) if giver else (taker,):
      tcp = world.crew[name].hands()[relay.RUNNERS[name].arm][:3, 3]
      ends[name] = round(1000 * (relay.BAR[0] - abs((tcp - now_bar.xpos) @ now_bar.xmat.reshape(3, 3)[:, 0])), 1)
    record = {
      "taker": taker,
      "giver": giver or "bench",
      "t": round(world.time, 2),
      "hand_mm": round(1000 * miss, 1),
      "corrections": corrections,
      "hand_deg": round(turn, 1),
      "bar": np.round(bar.xpos, 3).tolist(),
      "fingers": [tip in touching for tip in tips],
      "end_mm": ends,
    }
    if giver and taker in self.holders():
      world.crew[giver].let_go(relay.RUNNERS[giver].arm)
      world.wait(world.time + 1.2)
    elif not giver:
      up = member.aims()
      up[arm, 2, 3] += 0.1
      world.play({taker: up})
    world.wait(world.time + 0.3)
    worked = self.where() == taker
    self.tries.append((taker, giver, worked))
    height = round(1000 * self.height(), 1)
    self.log.append(record | {"worked": bool(worked), "then": self.where(), "height_mm": height})
    if not worked:
      member.shut = np.zeros_like(member.shut)
      back = member.aims()
      back[arm, :3, 3] -= 0.1 * back[arm, :3, 0]
      world.play({taker: back})


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("--crew", default="left,right,g1,as2", help="the first ones of left,right,g1,as2")
  parser.add_argument("--layouts", default="0-9", help="from-to")
  parser.add_argument("--error", type=float, default=0, help="of the bar's place, mm along each axis")
  parser.add_argument("--out", help="a JSON Lines file that gets one line for each layout")
  parser.add_argument("--keep", help="a folder for each layout's recording (.npz), for checks and the video")
  args = parser.parse_args()
  for folder in filter(None, (args.keep, args.out and pathlib.Path(args.out).parent)):
    pathlib.Path(folder).mkdir(parents=True, exist_ok=True)
  crew = args.crew.split(",")
  if crew != list(relay.RUNNERS)[: len(crew)]:
    parser.error("--crew needs the first ones of left,right,g1,as2, in this order")
  for name in list(relay.RUNNERS)[len(crew) :]:
    del relay.RUNNERS[name]
  relay.LAST, relay.SPOTS = crew[-1], tuple(spot for spot in relay.SPOTS if spot[0] in crew)
  first, last = map(int, args.layouts.split("-"))
  arrived = 0
  for seed in range(first, last + 1):
    run = Geometry(seed, args.error / 1000)
    began = run.world.time
    arrived += (passed := bool(run.run(300)))
    tries = [f"{giver or 'bench'}>{taker}:{'ok' if worked else 'missed'}" for taker, giver, worked in run.tries]
    seconds = round(run.world.time - began)
    line = {
      "layout": seed,
      "error_mm": args.error,
      "arrived": passed,
      "s": seconds,
      "tries": tries,
      "problem": run.problem,
      "log": run.log,
    }
    print(json.dumps(line))
    if args.out:
      with open(args.out, "a") as out:
        out.write(json.dumps(line) + "\n")
    if args.keep:
      times, qpos = zip(*run.world.recording)
      np.savez_compressed(f"{args.keep}/{seed}_{args.error:g}.npz", time=times, qpos=qpos)
    run.world.close()
  print(f"{arrived} of {last - first + 1} arrived")


if __name__ == "__main__":
  main()
