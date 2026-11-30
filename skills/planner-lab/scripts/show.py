#!/usr/bin/env python3
"""Draws a run from above: the obstacles, where the robot went, where it came near.

    skills/planner-lab/scripts/show.py RUN --png /tmp/run.png
    skills/planner-lab/scripts/show.py RUN --png /tmp/pass.png --pass 1     # round the nearest pass
    skills/planner-lab/scripts/show.py RUN --png /tmp/t.png --at 41.7 --span 8

RUN is a run's folder from bench.py (run.log and trace.jsonl). The log has
to come from a simulator started with --near: that is where the obstacles
and the passes are.

The drawing: obstacles grey; the robot's way blue where it was told to
walk and orange where it was told to turn on the spot; every pass under
--close a red dot at the obstacle with its distance in cm, a red line to
where the robot's centre was; goals as green crosses in the order they
came. With --pass or --at: the same round that moment, with the robot's
box every half second, the router's route (dotted) and its waypoint.

Prints one line of JSON: the passes (nearest first, with what the planner
was doing: lab.py), the turns on the spot, and the picture's file. With
--rows the trace of those seconds goes to stderr as a table.
Needs matplotlib (python3-matplotlib; ROS Noetic's desktop has it).
"""

import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lab  # noqa: E402


def corners(x, y, hx, hy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * a - s * b, y + s * a + c * b)
            for a, b in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]


def draw(sim, trace, passes, args):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon

    focus = None
    if args.pass_ is not None:
        focus = passes[args.pass_ - 1]["t"]
    elif args.at is not None:
        focus = args.at
    poses = trace.between(focus - args.span / 2, focus + args.span / 2) if focus else trace.poses
    fig, ax = plt.subplots(figsize=(9, 9))
    for o in sim["obstacles"]:
        tall = o["z"][1] >= 0.9
        style = {"facecolor": "0.55" if tall else "0.8", "edgecolor": "0.3", "linewidth": 0.5}
        if o["type"] == "box":
            ax.add_patch(Polygon(corners(o["xy"][0], o["xy"][1], o["half"][0], o["half"][1],
                                         o["yaw"]), **style))
        else:
            ax.add_patch(Circle(o["xy"], o["half"][0], **style))
    # The way, a piece for each change between walking and turning on the spot.
    piece, turning = [], None
    for p in poses + [None]:
        now = trace.turning(p) if p else None
        if piece and now != turning:
            ax.plot([q["x"] for q in piece], [q["y"] for q in piece],
                    color="tab:orange" if turning else "tab:blue",
                    linewidth=2.5 if turning else 1.2, marker="o" if turning else None,
                    markersize=3)
            piece = piece[-1:]
        if p:
            piece.append(p)
            turning = now
    t0, t1 = (poses[0]["t"], poses[-1]["t"]) if poses else (0.0, 0.0)
    for i, g in enumerate(g for g in trace.goals if t0 <= g["t"] <= t1):
        ax.plot(g["x"], g["y"], "x", color="tab:green", markersize=8)
        ax.annotate("g%d" % (i + 1), (g["x"], g["y"]), color="tab:green", fontsize=7,
                    xytext=(3, 3), textcoords="offset points", annotation_clip=True)
    for p in passes:
        if p["d"] < args.close and t0 <= p["t"] <= t1:
            ax.plot([p["at"][0], p["body"][0]], [p["at"][1], p["body"][1]], color="tab:red",
                    linewidth=0.8)
            ax.plot(p["at"][0], p["at"][1], "o", color="tab:red", markersize=5)
            ax.annotate("%.0f" % (100 * p["d"]), p["at"], color="tab:red", fontsize=9,
                        xytext=(4, 4), textcoords="offset points", annotation_clip=True)
    if focus is not None:
        length, width = lab.BOX.get(args.robot, lab.BOX["lite3"])
        last = None
        for p in poses:
            if last is None or p["t"] - last >= 0.5:
                last = p["t"]
                near = abs(p["t"] - focus) < 0.25
                ax.add_patch(Polygon(corners(p["x"], p["y"], length / 2, width / 2, p["yaw"]),
                                     fill=False, edgecolor="k" if near else "tab:blue",
                                     linewidth=1.6 if near else 0.4))
                ax.plot([p["x"], p["x"] + 0.3 * math.cos(p["yaw"])],
                        [p["y"], p["y"] + 0.3 * math.sin(p["yaw"])],
                        color="k" if near else "tab:blue", linewidth=1.6 if near else 0.4)
        routes = [r for r in trace.kinds.get("route", []) if r["t"] <= focus]
        if routes:
            ax.plot([q[0] for q in routes[-1]["xy"]], [q[1] for q in routes[-1]["xy"]],
                    ":", color="tab:purple", linewidth=1.2)
        ways = [w for w in trace.kinds.get("way", []) if w["t"] <= focus]
        if ways:
            ax.plot(ways[-1]["x"], ways[-1]["y"], "*", color="tab:purple", markersize=12)
        here = trace.between(focus - 0.1, focus + 0.1) or poses
        if here:
            ax.set_xlim(here[0]["x"] - args.zoom, here[0]["x"] + args.zoom)
            ax.set_ylim(here[0]["y"] - args.zoom, here[0]["y"] + args.zoom)
    ax.set_aspect("equal")
    if focus is None:
        ax.autoscale_view()
    ax.grid(True, linewidth=0.3)
    ax.set_title("%s%s" % (os.path.basename(os.path.normpath(args.run)),
                           "" if focus is None else "  t = %.1f s" % focus), fontsize=10)
    fig.savefig(args.png, dpi=110, bbox_inches="tight")


def rows(trace, t0, t1, out=sys.stderr):
    """The trace between two times, twice a second, with the goals and states."""
    events = sorted(
        [(r["t"], "  goal (%.2f, %.2f)" % (r["x"], r["y"])) for r in trace.goals] +
        [(r["t"], "  state %s" % r["s"]) for r in trace.kinds.get("state", [])])
    print("%6s %6s %6s %6s %5s %5s %5s %5s" % ("t", "x", "y", "yaw", "v", "w", "cmd_v", "cmd_w"),
          file=out)
    last = None
    for p in trace.between(t0, t1):
        while events and events[0][0] <= p["t"]:
            t, text = events.pop(0)
            if t >= t0:
                print("%6.1f%s" % (t, text), file=out)
        if last is None or p["t"] - last >= 0.5:
            last = p["t"]
            sent = "   sent %5.2f %5.2f %5.2f (forward, sideways, turn)" % (
                p["sv"], p["sy"], p["sw"]) if "sw" in p else ""
            print("%6.1f %6.2f %6.2f %6.2f %5.2f %5.2f %5.2f %5.2f%s" % (
                p["t"], p["x"], p["y"], p["yaw"], p["v"], p["w"], p["cv"], p["cw"], sent),
                file=out)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("run", help="a run's folder: run.log and trace.jsonl")
    ap.add_argument("--png", metavar="FILE", help="write the drawing")
    ap.add_argument("--pass", dest="pass_", type=int, metavar="N",
                    help="round the N-th nearest pass (1: the nearest)")
    ap.add_argument("--at", type=float, metavar="T", help="round this time (s)")
    ap.add_argument("--span", type=float, default=10.0, help="seconds drawn with --pass or --at")
    ap.add_argument("--rows", action="store_true",
                    help="with --pass or --at: also print, to stderr, the trace of those "
                    "seconds twice a second (pose, speed, command) with the goals and states")
    ap.add_argument("--zoom", type=float, default=2.0, help="metres each way with --pass or --at")
    ap.add_argument("--close", type=float, default=0.15, metavar="M",
                    help="mark the passes nearer than this (default: %(default)s m)")
    ap.add_argument("--robot", default="lite3", help="whose box to draw (default: lite3)")
    args = ap.parse_args()
    log = os.path.join(args.run, "run.log")
    if not os.path.isfile(log):
        print(json.dumps({"error": "no run.log in %s" % args.run}))
        return 2
    sim = lab.parse_log(lab.read(log))
    trace = lab.Trace(os.path.join(args.run, "trace.jsonl"))
    passes = lab.with_context(sim["passes"], trace)
    out = {"run": args.run, "passes": passes, "contacts": sim["contacts"], "fell": sim["fell"],
           "turns": trace.turns() if trace else []}
    if not sim["obstacles"]:
        out["warning"] = "the log has no obstacles: the simulator ran without --near"
    if args.png:
        if args.pass_ is not None and not 1 <= args.pass_ <= len(passes):
            print(json.dumps({"error": "the run has %d passes" % len(passes)}))
            return 2
        draw(sim, trace, passes, args)
        out["png"] = args.png
    focus = passes[args.pass_ - 1]["t"] if args.pass_ and len(passes) >= args.pass_ else args.at
    if args.rows and focus is not None and trace:
        rows(trace, focus - args.span / 2, focus + args.span / 2)
    print(json.dumps(out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
