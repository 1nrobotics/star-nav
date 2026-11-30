"""What the planner-lab scripts share: reading a run's log and its trace.

A run leaves two files. The simulator's lines in the log (``--near``,
mujoco_sim/star_nav_mujoco/clearance.py) say what the robot passed and how
near; the trace (star_nav_bringup/scripts/trace_recorder.py) says where it
was sent and what it was told to do. Both count time in simulated seconds.
"""

import bisect
import json
import math
import os
import re

NUM = r"-?[\d.]+(?:e-?\d+)?"
VEC = r"\[\s*(%s)\s+(%s)\s+(%s)\s*\]" % (NUM, NUM, NUM)
NEAR = re.compile(
    r"Near at t=(?P<t>[\d.]+): (?P<d>-?[\d.]+) m, (?P<part>\S+?)\(.*?\) / "
    r"(?P<obstacle>\S+?)\((?P<shape>\w+) size=\[[^\]]*\]\) at " + VEC +
    r" \(body at " + VEC + r", yaw (?P<yaw>-?[\d.]+), speed (?P<v>[\d.]+), "
    r"turning (?P<w>-?[\d.]+), within [\d.]+ m for (?P<dur>[\d.]+) s\)")
CONTACT = re.compile(r"Contact at t=(?P<t>[\d.]+): (?P<a>\S+?)\(.*?\) / (?P<b>\S+?)\(.*?\) at " +
                     VEC + r" \(body at " + VEC)
FELL = re.compile(r"(?P<robot>[a-z0-9]+) fell at t=(?P<t>[\d.]+) \(body at " + VEC)
OBSTACLES = re.compile(r"\[mujoco_sim\] obstacles: (\[.*\])")
GEOM = re.compile(r":(?:geom)?(\w+)$")

# A robot's box on the ground (length, width; m): config/robots/*.yaml.
BOX = {"lite3": (0.61, 0.39), "t1": (0.30, 0.45)}


def read(path):
    with open(path, errors="replace") as f:
        return f.read()


def part(label):
    """lite3/FR_SHANK:lite3/FR_SHANK_collision -> FR_SHANK."""
    return label.split(":")[0].split("/")[-1]


def what(obstacle, point):
    """A word for an obstacle from its footprint: wall, wall end, leg, box, ..."""
    if obstacle is None:
        return "?"
    hx, hy = obstacle["half"]
    if obstacle["type"] != "box":
        return obstacle["type"]
    if max(hx, hy) <= 0.06:
        return "leg"  # of a table or a chair
    if min(hx, hy) <= 0.06 and obstacle["z"][1] >= 0.9:
        # Along the wall, how far the point is from its nearer end.
        c, s = math.cos(obstacle["yaw"]), math.sin(obstacle["yaw"])
        dx, dy = point[0] - obstacle["xy"][0], point[1] - obstacle["xy"][1]
        along = dx * c + dy * s if hx >= hy else -dx * s + dy * c
        return "wall end" if max(hx, hy) - abs(along) < 0.1 else "wall"
    return "box"


def parse_log(text):
    """The simulator's account of a run: obstacles, passes, contacts, a fall."""
    found = OBSTACLES.search(text)
    obstacles = {o["id"]: o for o in json.loads(found.group(1))} if found else {}
    passes = []
    for m in NEAR.finditer(text):
        g = m.groups()
        point = [float(v) for v in g[5:8]]
        gid = GEOM.search(m.group("obstacle"))
        obstacle = obstacles.get(int(gid.group(1))) if gid and gid.group(1).isdigit() else None
        if obstacle is None:  # a named geom: by its place
            obstacle = next((o for o in obstacles.values() if inside(o, point, 0.02)), None)
        passes.append({
            "d": float(m.group("d")), "t": float(m.group("t")), "part": part(m.group("part")),
            "what": what(obstacle, point), "id": obstacle["id"] if obstacle else None,
            "at": [round(v, 2) for v in point[:2]],
            "body": [round(float(v), 2) for v in g[8:10]], "yaw": float(m.group("yaw")),
            "v": float(m.group("v")), "w": float(m.group("w")), "dur": float(m.group("dur"))})
    for p in passes:  # how far the robot's centre was from the place it passed
        p["centre"] = round(math.hypot(p["at"][0] - p["body"][0], p["at"][1] - p["body"][1]), 2)
    passes.sort(key=lambda p: p["d"])
    contacts = []
    for m in CONTACT.finditer(text):
        g = m.groups()
        a, b = m.group("a"), m.group("b")
        robot, other = (a, b) if "/" in a.split(":")[0] else (b, a)
        contacts.append({"t": float(m.group("t")), "part": part(robot), "obstacle": other,
                         "at": [round(float(v), 2) for v in g[3:5]],
                         "body": [round(float(v), 2) for v in g[6:8]]})
    fell = FELL.search(text)
    return {"obstacles": list(obstacles.values()), "passes": passes, "contacts": contacts,
            "fell": {"t": float(fell.group("t")),
                     "body": [round(float(v), 2) for v in fell.groups()[2:4]]} if fell else None}


def inside(obstacle, point, slack=0.0):
    c, s = math.cos(obstacle["yaw"]), math.sin(obstacle["yaw"])
    dx, dy = point[0] - obstacle["xy"][0], point[1] - obstacle["xy"][1]
    return (abs(dx * c + dy * s) <= obstacle["half"][0] + slack and
            abs(-dx * s + dy * c) <= obstacle["half"][1] + slack)


def room(obstacles, point):
    """How far a point on the ground is from the nearest obstacle's footprint (m)."""
    best = float("inf")
    for o in obstacles:
        c, s = math.cos(o["yaw"]), math.sin(o["yaw"])
        dx, dy = point[0] - o["xy"][0], point[1] - o["xy"][1]
        if o["type"] != "box":
            best = min(best, math.hypot(dx, dy) - o["half"][0])
            continue
        a, b = abs(dx * c + dy * s) - o["half"][0], abs(-dx * s + dy * c) - o["half"][1]
        best = min(best, math.hypot(max(a, 0.0), max(b, 0.0)) if max(a, b) > 0 else max(a, b))
    return best


def step_to_room(obstacles, point, want, limit=0.5, step=0.02):
    """How far the robot would have to step from a point to have ``want`` of
    room, going each step to where the room grows most; None when it cannot
    within ``limit``."""
    here, gone = list(point), 0.0
    while room(obstacles, here) < want:
        around = [(here[0] + step * math.cos(i * math.pi / 8),
                   here[1] + step * math.sin(i * math.pi / 8)) for i in range(16)]
        best = max(around, key=lambda q: room(obstacles, q))
        if gone >= limit or room(obstacles, best) <= room(obstacles, here) + 1e-6:
            return None
        here, gone = list(best), gone + step
    return round(gone, 2)


class Trace:
    """A run's trace, by kind of record."""

    def __init__(self, path):
        self.kinds = {}
        if path and os.path.isfile(path):
            for line in read(path).splitlines():
                try:
                    r = json.loads(line)
                except ValueError:
                    continue  # the last line of a run that was killed
                self.kinds.setdefault(r["k"], []).append(r)
        self.poses = self.kinds.get("pose", [])
        self.times = [p["t"] for p in self.poses]
        self.goals = self.kinds.get("goal", [])

    def __bool__(self):
        return bool(self.poses)

    def between(self, t0, t1):
        return self.poses[bisect.bisect_left(self.times, t0):bisect.bisect_right(self.times, t1)]

    def turning(self, pose):
        """Told to turn on the spot: no speed forward, and a turn."""
        return abs(pose["cv"]) < 0.05 and abs(pose["cw"]) > 0.2

    def how(self, t, window=0.5):
        """What the robot was told to do round t: "turn" (on the spot), "walk" or "stand"."""
        poses = self.between(t - window, t + window)
        if not poses:
            return None
        if sum(self.turning(p) for p in poses) * 2 >= len(poses):
            return "turn"
        return "walk" if any(abs(p["cv"]) >= 0.05 for p in poses) else "stand"

    def goal_age(self, t):
        """Seconds since the goal last moved by more than 0.3 m, at t."""
        last, before = None, None
        for g in self.goals:
            if g["t"] > t:
                break
            if before is None or math.hypot(g["x"] - before["x"], g["y"] - before["y"]) > 0.3:
                last = g["t"]
            before = g
        return None if last is None else round(t - last, 1)

    def turns(self, shortest=0.5):
        """The turns on the spot: [{t0, t1, x, y, angle}]."""
        out, run = [], []
        for p in self.poses + [None]:
            if p is not None and self.turning(p):
                run.append(p)
                continue
            if run and run[-1]["t"] - run[0]["t"] >= shortest:
                angle = sum(angle_diff(b["yaw"], a["yaw"]) for a, b in zip(run, run[1:]))
                out.append({"t0": run[0]["t"], "t1": run[-1]["t"], "x": run[0]["x"],
                            "y": run[0]["y"], "angle": round(angle, 2)})
            run = []
        return out

    def turn_dt(self, t):
        """Seconds between t and the nearest turn on the spot; 0 inside one."""
        if not hasattr(self, "_turns"):
            self._turns = self.turns()
        gaps = [max(u["t0"] - t, t - u["t1"], 0.0) for u in self._turns]
        return round(min(gaps), 1) if gaps else None

    def track(self):
        return sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"])
                   for a, b in zip(self.poses, self.poses[1:]))


def angle_diff(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def with_context(passes, trace):
    """Adds to each pass what the planner was doing then.

    ``how`` (told to turn on the spot, walk or stand), ``goal_age`` (s since
    the goal moved) and ``turn_dt`` (s to the nearest turn on the spot).
    """
    for p in passes:
        p["how"] = trace.how(p["t"]) if trace else None
        p["goal_age"] = trace.goal_age(p["t"]) if trace else None
        p["turn_dt"] = trace.turn_dt(p["t"]) if trace else None
    return passes


def phase(p, slack=1.0):
    """Where a pass belongs: "turn" (in a turn on the spot or within ``slack``
    seconds of one), else "walk" or "stand" as the robot was told."""
    if p.get("how") == "turn" or (p.get("turn_dt") is not None and p["turn_dt"] <= slack):
        return "turn"
    return p.get("how") or "?"


def quantile(values, q):
    values = sorted(values)
    if not values:
        return None
    i = q * (len(values) - 1)
    lo, hi = int(math.floor(i)), int(math.ceil(i))
    return values[lo] + (values[hi] - values[lo]) * (i - lo)


def runs_of(path):
    """The records of a bench: its runs.jsonl, or the folder that holds it."""
    if os.path.isdir(path):
        path = os.path.join(path, "runs.jsonl")
    return [json.loads(line) for line in read(path).splitlines() if line.strip()]
