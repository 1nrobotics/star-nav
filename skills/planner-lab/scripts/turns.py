#!/usr/bin/env python3
"""Every turn on the spot of a bench: the room it had, and how near it came.

    skills/planner-lab/scripts/turns.py /tmp/star_nav_tests/lab/base
    skills/planner-lab/scripts/turns.py DIR --room 0.5 --close 0.10

A turn on the spot sweeps the robot's corners and legs round its centre, so
what decides it is the room: the distance from the robot's centre to the
nearest obstacle. For each variant the turns are put in rows by the room
they began with (under ``--reach``, up to ``--room``, more), and each row
says how many of its turns came within ``--close`` of an obstacle and what
the nearest was. Then, for the turns that began with less than ``--room``:
how far the robot would have had to step to have it.

A row that holds the close passes names the quantity a fix has to change,
and the same table from a variant's runs says whether it did. ``--list``
names the turns that came close: the run, the place, the room, and how long
after the turn's start the pass was (0: the robot arrived that near); and
the places where turns began with less than ``--room``, with the number of
runs that turned there. A fault at a place is a rate of the runs that were
there, not of all runs.

Where a node changes the command before a turn (cmu_turn_guard.py), the
last line of a variant says how soon: of the turns asked for with 2 cm
less than ``--room`` or less (the node measures to the terrain map's
points, this table to the simulator's shapes), in how many the first
changed command came within ``--late`` seconds, later, or not at all. A
guard that is late in some runs and never in others does not get what it
decides from (its terrain map) in time.

Reads the runs' folders (run.log from a simulator started with --near, and
trace.jsonl). A table goes to stderr, one line of JSON to stdout.
"""

import argparse
import collections
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lab  # noqa: E402


def turns_of(run, slack):
    """A run's turns on the spot, each with its room and its nearest pass."""
    folder = run.get("folder", "")
    log = os.path.join(folder, "run.log")
    trace = lab.Trace(os.path.join(folder, "trace.jsonl"))
    if not trace or not os.path.isfile(log):
        return None
    sim = lab.parse_log(lab.read(log))
    if not sim["obstacles"]:
        return None
    out = []
    found = trace.turns()
    # A pass belongs to one turn: the one it is in, or else the nearest in time.
    mine = {}
    for p in sim["passes"]:
        gaps = [max(u["t0"] - p["t"], p["t"] - u["t1"], 0.0) for u in found]
        if gaps and min(gaps) <= slack:
            mine.setdefault(gaps.index(min(gaps)), []).append((p["d"], p["t"]))
    for i, u in enumerate(found):
        poses = trace.between(u["t0"], u["t1"])
        rooms = [lab.room(sim["obstacles"], (p["x"], p["y"])) for p in poses]
        near, near_t = min(mine[i]) if i in mine else (None, None)
        out.append({"t0": u["t0"], "s": round(u["t1"] - u["t0"], 1), "angle": abs(u["angle"]),
                    "at": [u["x"], u["y"]], "room": round(rooms[0], 3),
                    "room_least": round(min(rooms), 3), "room_end": round(rooms[-1], 3),
                    "goal_age": trace.goal_age(u["t0"]),
                    "guarded": sum("sw" in p for p in poses) / float(len(poses)),
                    "near": near, "near_dt": None if near is None else round(near_t - u["t0"], 1),
                    "world": "%s %s" % (run["world"], run["seed"]),
                    "run": "%s %s %s run %s" % (run["variant"], run["world"], run["seed"],
                                                run["run"]),
                    "obstacles": sim["obstacles"]})
    return out


def waits(run, room, gap=0.5):
    """How long each turn asked for with less than ``room`` waited for the
    first changed command: [seconds, or None when none came]. A turn here is
    the time the planner asked for one or the command was changed, pauses
    of ``gap`` seconds bridged (a changed command can hide what was asked);
    one of less than ``gap`` seconds that nothing changed is not a turn."""
    folder = run.get("folder", "")
    log = os.path.join(folder, "run.log")
    trace = lab.Trace(os.path.join(folder, "trace.jsonl"))
    if not trace or not os.path.isfile(log):
        return []
    obstacles = lab.parse_log(lab.read(log))["obstacles"]
    out, begun, last, changed = [], None, None, None
    for p in trace.poses + [None]:
        if p is not None and (trace.turning(p) or "sv" in p):
            if begun is not None and p["t"] - last > gap:
                out.append((begun, last, changed))
                begun = None
            if begun is None:
                begun, changed = p, None
            if changed is None and "sv" in p:
                changed = p["t"] - begun["t"]
            last = p["t"]
    if begun is not None:
        out.append((begun, last, changed))
    return [None if c is None else round(c, 2) for b, end, c in out
            if obstacles and trace.turning(b) and (c is not None or end - b["t"] >= gap)
            and lab.room(obstacles, (b["x"], b["y"])) < room]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("bench", nargs="+", help="a bench's folder (or its runs.jsonl)")
    ap.add_argument("--room", type=float, default=0.50, metavar="M",
                    help="the room a turn should have (default: %(default)s m)")
    ap.add_argument("--reach", type=float, default=0.40, metavar="M",
                    help="how far the robot reaches in a turn (default: %(default)s m, the Lite3)")
    ap.add_argument("--close", type=float, default=0.10, metavar="M",
                    help="a pass nearer than this is close (default: %(default)s m)")
    ap.add_argument("--late", type=float, default=0.25, metavar="S",
                    help="a changed command later than this after the turn was asked is late")
    ap.add_argument("--variant", action="append", help="only these variants")
    ap.add_argument("--list", action="store_true",
                    help="name the turns that came within --close, the nearest first")
    ap.add_argument("--slack", type=float, default=1.0, metavar="S",
                    help="a pass this near in time to a turn belongs to it (to the nearest one)")
    args = ap.parse_args()
    runs = [r for path in args.bench for r in lab.runs_of(path)]
    names = sorted({r["variant"] for r in runs})
    if args.variant:
        names = [n for n in names if n in args.variant]
    rows = (("under %.2f m" % args.reach, 0.0, args.reach),
            ("%.2f to %.2f m" % (args.reach, args.room), args.reach, args.room),
            ("over %.2f m" % args.room, args.room, float("inf")))
    out = {"room_m": args.room, "reach_m": args.reach, "close_m": args.close, "variants": {}}
    for name in names:
        turns, unread = [], 0
        for r in runs:
            if r["variant"] == name:
                mine = turns_of(r, args.slack)
                unread += mine is None
                turns += mine or []
        entry = {"runs": sum(r["variant"] == name for r in runs), "runs_not_read": unread,
                 "turns": len(turns), "by_room": {}}
        for label, lo, hi in rows:
            here = [u for u in turns if lo <= u["room"] < hi]
            near = [u["near"] for u in here if u["near"] is not None]
            entry["by_room"][label] = {
                "turns": len(here), "close": sum(d < args.close for d in near),
                "nearest": round(min(near), 3) if near else None,
                "room_end": round(lab.quantile([u["room_end"] for u in here], 0.5), 2)
                if here else None}
        short = [u for u in turns if u["room"] < args.room]
        steps = [lab.step_to_room(u["obstacles"], u["at"], args.room) for u in short]
        can = [s for s in steps if s is not None]
        entry["step_to_room"] = {
            "turns": len(short), "can": len(can),
            "median": round(lab.quantile(can, 0.5), 2) if can else None,
            "most": max(can) if can else None}
        entry["guarded"] = sum(u["guarded"] > 0 for u in turns)
        waited = [w for r in runs if r["variant"] == name for w in waits(r, args.room - 0.02)]
        late = sorted(w for w in waited if w is not None and w > args.late)
        entry["changed"] = {"turns": len(waited), "late": late,
                            "in_time": sum(w is not None and w <= args.late for w in waited),
                            "never": sum(w is None for w in waited)}
        places = collections.defaultdict(list)
        for u in short:  # the same half metre of a world is the same place
            places[(u["world"], round(u["at"][0] * 2) / 2, round(u["at"][1] * 2) / 2)].append(u)
        worlds = collections.Counter("%s %s" % (r["world"], r["seed"]) for r in runs
                                     if r["variant"] == name)
        entry["places"] = sorted(
            ({"world": world, "at": [x, y], "turns": len(us),
              "runs": len({u["run"] for u in us}), "of": worlds[world],
              "room": [min(u["room"] for u in us), max(u["room"] for u in us)],
              "nearest": min((u["near"] for u in us if u["near"] is not None), default=None)}
             for (world, x, y), us in places.items()), key=lambda a: -a["turns"])
        entry["close_turns"] = sorted(
            ({k: u[k] for k in ("near", "near_dt", "room", "room_end", "at", "run", "t0")}
             for u in turns if u["near"] is not None and u["near"] < args.close),
            key=lambda u: u["near"])
        out["variants"][name] = entry

    show = sys.stderr
    for name, e in out["variants"].items():
        print("%s: %d turns on the spot in %d runs%s" % (
            name, e["turns"], e["runs"],
            " (%d runs without a trace)" % e["runs_not_read"] if e["runs_not_read"] else ""),
            file=show)
        for label, b in e["by_room"].items():
            print("    began with %-15s %4d turns, %3d within %.2f m of an obstacle, nearest %s; "
                  "room at the end %s (median)" % (
                      label, b["turns"], b["close"], args.close,
                      "-" if b["nearest"] is None else "%.3f" % b["nearest"],
                      "-" if b["room_end"] is None else "%.2f" % b["room_end"]), file=show)
        s = e["step_to_room"]
        if s["turns"]:
            print("    %d turns began with less than %.2f m: a step to where there is that much "
                  "was there for %d (median %s m, longest %s m)" % (
                      s["turns"], args.room, s["can"], s["median"], s["most"]), file=show)
        if e["guarded"]:
            c = e["changed"]
            print("    the command was changed in %d turns; of %d asked for with less than %.2f m, "
                  "within %.2f s in %d, later in %d%s, not at all in %d" % (
                      e["guarded"], c["turns"], args.room - 0.02, args.late, c["in_time"], len(c["late"]),
                      " (%s s)" % ", ".join("%.1f" % w for w in c["late"]) if c["late"] else "",
                      c["never"]), file=show)
        for a in e["places"][:8] if args.list else []:
            print("    %s, round (%.1f, %.1f): %d turns with %.2f to %.2f m of room, in %d of %d "
                  "runs; nearest %s" % (
                      a["world"], a["at"][0], a["at"][1], a["turns"], a["room"][0], a["room"][1],
                      a["runs"], a["of"],
                      "-" if a["nearest"] is None else "%.3f m" % a["nearest"]), file=show)
        for u in e["close_turns"] if args.list else []:
            print("    %.3f m, %.1f s into a turn at (%.2f, %.2f) that began with %.2f m of room "
                  "and ended with %.2f: %s, t = %.1f" % (
                      u["near"], u["near_dt"], u["at"][0], u["at"][1], u["room"], u["room_end"],
                      u["run"], u["t0"]), file=show)
    print(json.dumps(out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
