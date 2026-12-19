#!/usr/bin/env python3
"""The legs of every run of a bench: what each cost, and what went into a region.

    skills/planner-lab/scripts/legs.py /tmp/star_nav_tests/lab/r5m --goal -1 \\
        --box 0.6,-3.2,2.4,1.8
    skills/planner-lab/scripts/legs.py DIR --base old --box 0.6,-3.2,2.4,1.8

A leg is the time from one goal to the next. For a fault at a place that
the robot should not be sent to (a corridor, a staircase, a dead end), the
contact or the fall is the far end; what every run has is how long the
route led there, how long the waypoint lay there, and how near the robot
came. With ``--box`` (x0,y0,x1,y1 in the world's frame), for each run:

    route_s   seconds the router's route passed through the box
    way_s     seconds its waypoint lay in the box
    robot_d   the smallest distance from the robot's centre to the box (m;
              0: it was inside), and robot_s, the seconds it was inside
    leg_s, leg_m    the time and the distance walked
    no_route_s      seconds without a route (the goal itself was sent)

``--goal N`` takes the N-th goal's leg only (1 is the first, -1 the last);
without it the run's legs are summed, and robot_d is the smallest of them.

For each variant the table (stderr) has the mean and the range of each
number over its runs, and against ``--base`` the difference with a rank
test over the runs (Mann-Whitney, two-sided): runs of one world are
compared here, which compare.py's sign test over worlds cannot do.
``--list`` prints every run. One line of JSON goes to stdout.

Reads the runs' traces (trace.jsonl); a route is recorded once a second and
a waypoint when it moves, so route_s and way_s are good to about a second.
"""

import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lab  # noqa: E402

MEASURES = ("leg_s", "leg_m", "no_route_s", "route_s", "way_s", "robot_s", "robot_d")


def box(text):
    try:
        x0, y0, x1, y1 = (float(v) for v in text.split(","))
    except ValueError:
        raise argparse.ArgumentTypeError("X0,Y0,X1,Y1, not %r" % text)
    return min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)


def inside(b, x, y):
    return b[0] <= x <= b[2] and b[1] <= y <= b[3]


def distance(b, x, y):
    return math.hypot(max(b[0] - x, 0.0, x - b[2]), max(b[1] - y, 0.0, y - b[3]))


def held(records, t0, t1, test, longest):
    """Seconds between t0 and t1 for which the newest record passed ``test``.
    A record holds until the next one, ``longest`` at most."""
    total = 0.0
    for r, after in zip(records, records[1:] + [None]):
        a = max(r["t"], t0)
        b = min(after["t"] if after else t1, r["t"] + longest, t1)
        if b > a and test(r):
            total += b - a
    return total


def legs_of(trace, b):
    """A run's legs: [{goal, t0, leg_s, leg_m, ...}]."""
    goals, out = trace.goals, []
    ways, routes = trace.kinds.get("way", []), trace.kinds.get("route", [])
    for i, g in enumerate(goals):
        t0 = g["t"]
        t1 = goals[i + 1]["t"] if i + 1 < len(goals) else trace.times[-1]
        poses = trace.between(t0, t1)
        leg = {"goal": i + 1, "t0": round(t0, 1), "to": [g["x"], g["y"]],
               "leg_s": round(t1 - t0, 1),
               "leg_m": round(sum(math.hypot(q["x"] - p["x"], q["y"] - p["y"])
                                  for p, q in zip(poses, poses[1:])), 2),
               "no_route_s": round(held(routes, t0, t1, lambda r: not r["xy"], 2.0), 1)}
        if b:
            leg["route_s"] = round(held(
                routes, t0, t1, lambda r: any(inside(b, x, y) for x, y in r["xy"]), 2.0), 1)
            leg["way_s"] = round(held(ways, t0, t1, lambda w: inside(b, w["x"], w["y"]),
                                      float("inf")), 1)
            leg["robot_s"] = round(sum((q["t"] - p["t"] for p, q in zip(poses, poses[1:])
                                        if inside(b, p["x"], p["y"])), 0.0), 1)
            leg["robot_d"] = round(min((distance(b, p["x"], p["y"]) for p in poses),
                                       default=float("inf")), 3)
        out.append(leg)
    return out


def of_run(run, b, goal):
    """The numbers of a run: of one leg, or of all its legs together."""
    trace = lab.Trace(os.path.join(run.get("folder", ""), "trace.jsonl"))
    if not trace or not trace.goals:
        return None
    legs = legs_of(trace, b)
    if goal:
        index = goal - 1 if goal > 0 else len(legs) + goal
        if not 0 <= index < len(legs):
            return None
        legs = [legs[index]]
    out = {"legs": len(legs)}
    for key in MEASURES:
        values = [leg[key] for leg in legs if key in leg]
        if values:
            out[key] = min(values) if key == "robot_d" else round(sum(values), 2)
    return out


def rank_test(a, b):
    """Two-sided p of the rank sum of ``a`` among ``a`` and ``b`` (normal
    approximation, ties counted)."""
    n, m = len(a), len(b)
    if not n or not m:
        return None
    both = sorted(a + b)
    rank = {}
    i = 0
    while i < len(both):
        j = i
        while j < len(both) and both[j] == both[i]:
            j += 1
        rank[both[i]] = (i + j + 1) / 2.0
        i = j
    u = sum(rank[v] for v in a) - n * (n + 1) / 2.0
    ties = sum((both.count(v) ** 3 - both.count(v)) for v in set(both))
    var = n * m / 12.0 * ((n + m + 1) - ties / float((n + m) * (n + m - 1)))
    if var <= 0:
        return 1.0
    z = (abs(u - n * m / 2.0) - 0.5) / math.sqrt(var)
    return round(math.erfc(max(z, 0.0) / math.sqrt(2.0)), 4)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("bench", nargs="+", help="a bench's folder (or its runs.jsonl)")
    ap.add_argument("--box", type=box, metavar="X0,Y0,X1,Y1", help="the region, world frame (m)")
    ap.add_argument("--goal", type=int, default=0, metavar="N",
                    help="the leg of the N-th goal only (-1: the last); default: all legs")
    ap.add_argument("--base", default="base", help="the variant the others are compared with")
    ap.add_argument("--list", action="store_true", help="print every run")
    args = ap.parse_args()
    runs = [r for path in args.bench for r in lab.runs_of(path)]
    names = sorted({r["variant"] for r in runs}, key=lambda n: (n != args.base, n))
    out = {"box": args.box, "goal": args.goal or None, "base": args.base, "variants": {}}
    table = {}
    for r in runs:
        numbers = of_run(r, args.box, args.goal)
        if numbers is None:
            out.setdefault("not_read", []).append(r.get("folder"))
            continue
        numbers.update(run="%s.%s.%s" % (r["world"], r["seed"], r["run"]), passed=r["passed"],
                       fell=r["fell"], touched=r["touched"])
        table.setdefault(r["variant"], []).append(numbers)

    show = sys.stderr
    for name in names:
        mine = table.get(name, [])
        entry = {"runs": len(mine), "passed": sum(m["passed"] for m in mine),
                 "fell": sum(m["fell"] for m in mine), "touched": sum(m["touched"] for m in mine)}
        print("%s: %d runs, %d passed, %d touched, %d fell" % (
            name, entry["runs"], entry["passed"], entry["touched"], entry["fell"]), file=show)
        for key in MEASURES:
            values = [m[key] for m in mine if key in m]
            if not values:
                continue
            entry[key] = {"mean": round(sum(values) / len(values), 3), "min": min(values),
                          "max": max(values), "runs_over_0": sum(v > 0 for v in values)}
            line = "    %-10s mean %8.3f, %8.3f to %8.3f, over 0 in %d runs" % (
                key, entry[key]["mean"], min(values), max(values), entry[key]["runs_over_0"])
            base = [m[key] for m in table.get(args.base, []) if key in m]
            if name != args.base and base:
                entry[key]["against_base"] = {
                    "mean": round(entry[key]["mean"] - sum(base) / len(base), 3),
                    "p": rank_test(values, base)}
                line += "; %+.3f against %s (p = %s)" % (
                    entry[key]["against_base"]["mean"], args.base, entry[key]["against_base"]["p"])
            print(line, file=show)
        for m in mine if args.list else []:
            print("    %-14s %s%s" % (
                m["run"], " ".join("%s %s" % (k, m[k]) for k in MEASURES if k in m),
                "" if m["passed"] else "  FAILED" + (", fell" if m["fell"] else "")), file=show)
        if args.list:
            entry["each"] = mine
        out["variants"][name] = entry
    print(json.dumps(out))
    return 0 if table else 2


if __name__ == "__main__":
    sys.exit(main())
