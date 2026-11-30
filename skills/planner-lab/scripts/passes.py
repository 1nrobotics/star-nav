#!/usr/bin/env python3
"""Counts a bench's close passes by what the robot was doing and what it passed.

    skills/planner-lab/scripts/passes.py /tmp/star_nav_tests/lab/base
    skills/planner-lab/scripts/passes.py DIR --close 0.05 --variant base

For each variant: how many passes were nearer than ``--close``, split by
phase (in or next to a turn on the spot, walking, standing), by the obstacle
(wall, wall end, box, leg), by the robot's part and by the age of the goal;
and the nearest pass of every run, world by world. For the passes in turns
it says how far the robot's centre was from the obstacle and how far the
robot reached towards it (the room a turn had, and the room it takes). The
places are in turns.py. A table goes to stderr, one line of JSON to stdout.

The mechanism of a fault is the row that holds most of the passes. A world
whose runs are all far from the fault tells nothing about a change: see
``quiet`` in the JSON.
"""

import argparse
import collections
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lab  # noqa: E402

AGES = ((3.0, "goal under 3 s old"), (10.0, "3 to 10 s"), (float("inf"), "over 10 s"))


def passes_of(run):
    """A run's passes; from its folder when the record lacks what is asked."""
    passes = run.get("near") or []
    for p in passes:
        p.setdefault("centre", round(math.hypot(p["at"][0] - p["body"][0],
                                                p["at"][1] - p["body"][1]), 2))
    if passes and "turn_dt" not in passes[0]:
        folder = run.get("folder", "")
        trace = lab.Trace(os.path.join(folder, "trace.jsonl"))
        if trace:
            lab.with_context(passes, trace)
    return passes


def limb(part):
    """FR_SHANK -> SHANK: which leg does not matter, which link does."""
    return re.sub(r"^(?:[FH][LR]|[LR])_", "", part)


def age(p):
    if p.get("goal_age") is None:
        return "?"
    return next(name for limit, name in AGES if p["goal_age"] < limit)


def spread(values):
    """[least, most, median], or None."""
    if not values:
        return None
    return [round(min(values), 2), round(max(values), 2), round(lab.quantile(values, 0.5), 2)]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("bench", nargs="+", help="a bench's folder (or its runs.jsonl)")
    ap.add_argument("--close", type=float, default=0.10, metavar="M",
                    help="a pass nearer than this is close (default: %(default)s m)")
    ap.add_argument("--variant", action="append", help="only these variants")
    ap.add_argument("--slack", type=float, default=1.0, metavar="S",
                    help="a pass this near in time to a turn on the spot belongs to it")
    args = ap.parse_args()
    runs = [r for path in args.bench for r in lab.runs_of(path)]
    names = sorted({r["variant"] for r in runs})
    if args.variant:
        names = [n for n in names if n in args.variant]
    out = {"close_m": args.close, "variants": {}}
    for name in names:
        mine = [r for r in runs if r["variant"] == name]
        by = {k: collections.Counter() for k in ("phase", "what", "part", "goal")}
        worlds, total = collections.defaultdict(list), 0
        centre, reach = [], []
        for r in mine:
            passes = passes_of(r)
            world = "%s %s" % (r["world"], r["seed"])
            worlds[world].append(r.get("near_min"))
            for p in passes:
                if p["d"] >= args.close:
                    continue
                total += 1
                by["phase"][lab.phase(p, args.slack)] += 1
                by["what"][p["what"]] += 1
                by["part"][limb(p["part"])] += 1
                by["goal"][age(p)] += 1
                if lab.phase(p, args.slack) == "turn":
                    centre.append(p["centre"])
                    reach.append(p["centre"] - p["d"])
        quiet = sorted(w for w, v in worlds.items()
                       if all(d is not None and d >= args.close for d in v))
        out["variants"][name] = {
            "runs": len(mine), "passes": total,
            "by": {k: dict(c.most_common()) for k, c in by.items()},
            "turns": {"centre_m": spread(centre), "reach_m": spread(reach)},
            "quiet": quiet,
            "near_min": {w: [None if d is None else round(d, 3) for d in v]
                         for w, v in sorted(worlds.items(), key=lambda kv: min(
                             (d for d in kv[1] if d is not None), default=9.0))}}

    show = sys.stderr
    for name, e in out["variants"].items():
        print("%s: %d passes under %.2f m in %d runs" % (name, e["passes"], args.close, e["runs"]),
              file=show)
        for key, counts in e["by"].items():
            print("    %-6s %s" % (key, ", ".join("%s %d" % kv for kv in counts.items())),
                  file=show)
        if e["turns"]["centre_m"]:
            print("    in turns: the robot's centre %.2f to %.2f m from the obstacle (median "
                  "%.2f); it reached %.2f to %.2f m (median %.2f)" % (
                      tuple(e["turns"]["centre_m"]) + tuple(e["turns"]["reach_m"])), file=show)
        print("    nearest pass by world: %s" % "; ".join(
            "%s: %s" % (w, " ".join("-" if d is None else "%.3f" % d for d in v))
            for w, v in e["near_min"].items()), file=show)
        print("    worlds with no close pass: %s" % (", ".join(e["quiet"]) or "none"), file=show)
    print(json.dumps(out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
