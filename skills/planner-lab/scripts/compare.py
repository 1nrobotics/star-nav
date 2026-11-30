#!/usr/bin/env python3
"""Puts the variants of a bench side by side, world by world.

    skills/planner-lab/scripts/compare.py /tmp/star_nav_tests/lab/scale
    skills/planner-lab/scripts/compare.py DIR --base base --close 0.08
    skills/planner-lab/scripts/compare.py DIR1 DIR2      # the runs of both

Worlds differ more than variants do, so a variant is compared with the base
in the same world: for each measure, the mean of a variant's runs in a world
less the mean of the base's runs there, and in how many worlds that is
better, worse or the same. ``p`` is the sign test's: how often chance alone
gives a split at least that uneven. Below 0.05 with the worlds on one side
is a difference; anything else is not yet one.

``near_turn`` is the nearest pass in a turn on the spot or within a second
of one; ``close_turn`` counts those nearer than ``--close``.

A table goes to stderr, one line of JSON to stdout. For each variant the
JSON also says how many runs without the fault a fix must show
(docs/TESTING.md, "Claiming a fix"): ``fix_needs``, from the base's rate.
"""

import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lab  # noqa: E402

# measure -> +1 when more is better, -1 when less is
MEASURES = {"near_min": 1, "near_turn": 1, "close": -1, "close_turn": -1, "turns": -1,
            "turn_s": -1, "coverage": 1, "time_s": -1, "track_m": -1, "problems": -1}
COUNTS = ("passed", "touched", "fell", "down")


def sign_test(better, worse):
    """Two-sided: the chance of a split at least this uneven from a fair coin."""
    n, k = better + worse, max(better, worse)
    if n == 0:
        return 1.0
    tail = sum(math.comb(n, i) for i in range(k, n + 1)) / 2.0 ** n
    return min(1.0, 2.0 * tail)


def mean(values):
    values = [v for v in values if v is not None]
    return sum(values) / len(values) if values else None


def measures(run, close):
    out = {k: run.get(k) for k in MEASURES}
    if run.get("near") is not None:
        turns = [p["d"] for p in run["near"] if lab.phase(p) == "turn"]
        out["close"] = sum(p["d"] < close for p in run["near"])
        out["close_turn"] = sum(d < close for d in turns)
        # No pass in a turn was logged: none was nearer than the simulator's --near.
        out["near_turn"] = min(turns + [run.get("near_limit", 0.3)])
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("bench", nargs="+", help="a bench's folder (or its runs.jsonl)")
    ap.add_argument("--base", default="base", help="the variant the others are compared with")
    ap.add_argument("--close", type=float, default=0.10, metavar="M",
                    help="a pass nearer than this is close (default: %(default)s m)")
    args = ap.parse_args()
    runs = [r for path in args.bench for r in lab.runs_of(path)]
    names = sorted({r["variant"] for r in runs}, key=lambda n: (n != args.base, n))
    if args.base not in names:
        print(json.dumps({"error": "no runs of the variant %r; there are %s" % (args.base, names)}))
        return 2
    # variant -> world -> the measures of its runs there
    table = {}
    for r in runs:
        table.setdefault(r["variant"], {}).setdefault((r["world"], r["seed"]), []).append(
            measures(r, args.close))
    out = {"base": args.base, "close_m": args.close, "variants": {}}
    for name in names:
        mine = [r for r in runs if r["variant"] == name]
        entry = {"runs": len(mine)}
        for r in mine:  # benches from before "down" was recorded
            r.setdefault("down", any(c["part"] == "TORSO" for c in r.get("contacts_at") or []))
        entry.update({k: sum(bool(r.get(k)) for r in mine) for k in COUNTS})
        entry["bad_runs"] = [
            {"world": "%s %s" % (r["world"], r["seed"]), "run": r["run"],
             "touched": r["touched"], "fell": r["fell"], "down": r["down"],
             "problems": r.get("problems"),
             "why": (r.get("why") or "")[:160], "folder": r.get("folder")}
            for r in mine if not r["passed"] or r["touched"] or r["fell"]]
        passes = sorted(p["d"] for r in mine for p in r.get("near") or [])
        entry["nearest"] = [round(d, 3) for d in passes[:5]]
        for key in MEASURES:
            m = mean([mean([run[key] for run in world]) for world in table[name].values()])
            entry[key] = None if m is None else round(m, 3)
        if name != args.base:
            entry["against_base"] = {}
            for key, sign in MEASURES.items():
                diffs = []
                for world, mine_there in table[name].items():
                    a = mean([run[key] for run in table[args.base].get(world, [])])
                    b = mean([run[key] for run in mine_there])
                    if a is not None and b is not None:
                        diffs.append(b - a)
                if not diffs:
                    continue
                better = sum(d * sign > 1e-9 for d in diffs)
                worse = sum(d * sign < -1e-9 for d in diffs)
                entry["against_base"][key] = {
                    "worlds": len(diffs), "mean": round(sum(diffs) / len(diffs), 3),
                    "median": round(lab.quantile(diffs, 0.5), 3), "better": better,
                    "worse": worse, "p": round(sign_test(better, worse), 3)}
        out["variants"][name] = entry
    base = out["variants"][args.base]
    for key in ("touched", "fell"):
        if base[key]:
            out.setdefault("fix_needs", {})[key] = {
                "base": "%d of %d" % (base[key], base["runs"]),
                "runs_without": math.ceil(3.0 * base["runs"] / base[key])}

    show = sys.stderr
    print("%-10s %4s %6s %7s %4s %4s %s" % ("variant", "runs", "passed", "touched", "fell", "down",
                                            "".join("%11s" % k for k in MEASURES)), file=show)
    for name, e in out["variants"].items():
        print("%-10s %4d %6d %7d %4d %4d %s" % (
            name, e["runs"], e["passed"], e["touched"], e["fell"], e["down"],
            "".join("%11s" % ("-" if e[k] is None else "%.3f" % e[k]) for k in MEASURES)),
            file=show)
        for b in e["bad_runs"]:
            print("    %s run %d: %s%s" % (
                b["world"], b["run"],
                "went down, " if b["down"] else "touched, " if b["touched"] else "",
                b["why"] or "passed"), file=show)
        for key, d in e.get("against_base", {}).items():
            print("    %-10s %+8.3f mean, %+8.3f median; better in %d, worse in %d of %d worlds"
                  " (p = %.3f)" % (key, d["mean"], d["median"], d["better"], d["worse"],
                                   d["worlds"], d["p"]), file=show)
    print(json.dumps(out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
