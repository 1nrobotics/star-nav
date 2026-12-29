#!/usr/bin/env python3
"""Records what a ground planner does on a recording, and measures it.

A recording's robot goes where it went, whatever the planner commands, so
this does not say whether the planner brings a robot to its goal. It says
whether the odometry and the scans are usable to it: whether it plans and
commands all along, how old the odometry is that it commands on, whether its
ways are clear of what the scans show, and whether it takes the way the
robot then really went for blocked (docs/EXTERNAL_LOCALIZATION.md).

    rosrun star_nav_bringup replay_check.py _file:=run.npz odom:=... cloud:=...
    python3 replay_check.py run.npz        # what a file holds, without ROS

The node writes the file and the summary when it is stopped.

  odom (nav_msgs/Odometry), cloud (sensor_msgs/PointCloud2), goal
  (geometry_msgs/PoseStamped), cmd_vel (geometry_msgs/TwistStamped), route
  and path (nav_msgs/Path; path may be in the frame "vehicle"), and what the
  planner takes for obstacles: map (nav_msgs/OccupancyGrid, lite) or
  terrain_map (sensor_msgs/PointCloud2, cmu)

The same file is the node under ROS 1 and ROS 2: it meets ROS through the
bus of star_nav_lite.rosio.
"""

import json
import math
import os
import sys

import numpy as np

try:
    from star_nav_lite import rosio
except ImportError:  # from the source tree, without a built workspace
    sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                 "..", "..", "planner", "lite"))
    from star_nav_lite import rosio

NEAR = 5.0  # m round the robot: scans and obstacles further away are not kept
CELL = 0.05  # m: a scan keeps one point a cell of this size

# How it is judged. A point of a scan between these heights above the floor
# (m) is something in the way; the floor is where the robot stands
LOW, HIGH = 0.15, 0.55
# In the way for certain: in this many of the scans of WINDOW seconds
SCANS, WINDOW = 3, 2.0
AHEAD = 3.0  # m of a planned way, and of the way the robot went, looked at
STANDING = (0.05, 0.05)  # m/s, rad/s: less is a command to stand still


class Record:
    """What came, with the time it came at (no ROS)."""

    def __init__(self, stand_height=0.34):
        self.stand_height = stand_height
        self.odom, self.cmd, self.goals = [], [], []
        self.scans, self.ways, self.obstacles = [], [], []

    def on_odom(self, now, odom):
        self.odom.append((now, odom.t) + tuple(odom.pos) + (rosio.yaw_of(odom.quat),))

    def on_cmd(self, now, cmd):
        self.cmd.append((now, cmd.forward, cmd.sideways, cmd.turn))

    def on_goal(self, now, goal):
        self.goals.append((now, goal.pos[0], goal.pos[1]))

    def _near(self, points):
        """The points round the robot, x and y from there."""
        d = np.asarray(points)[:, :2] - np.array(self.odom[-1][2:4])
        return points[(d ** 2).sum(1) < NEAR ** 2]

    def on_scan(self, now, cloud):
        if not self.odom:
            return
        points = self._near(cloud.points)
        height = points[:, 2] - (self.odom[-1][4] - self.stand_height)
        points = points[(height > LOW) & (height < HIGH), :2]
        if len(points):
            _, first = np.unique(np.floor(points / CELL).astype(np.int32), axis=0,
                                 return_index=True)
            points = points[first]
        self.scans.append((now, points.astype(np.float32)))

    def on_way(self, now, route, kind):
        points = np.asarray(route.points, float)
        points = points[:, :2] if len(points) else np.zeros((0, 2))
        if route.frame == "vehicle" and self.odom:
            x, y, yaw = self.odom[-1][2], self.odom[-1][3], self.odom[-1][5]
            c, s = math.cos(yaw), math.sin(yaw)
            points = points @ np.array([[c, s], [-s, c]]) + (x, y)
        self.ways.append((now, kind, points.astype(np.float32)))

    def on_obstacles(self, now, points):
        if self.odom and (not self.obstacles or now - self.obstacles[-1][0] >= 0.5):
            self.obstacles.append((now, self._near(points)[:, :2].astype(np.float32)))

    def arrays(self):
        """Everything as arrays, for numpy.savez."""
        def lists(items):
            sizes = np.array([len(p) for _, p in items], int)
            return (np.array([t for t, _ in items], float), sizes,
                    np.concatenate([p for _, p in items] or [np.zeros((0, 2), np.float32)]))
        out = {"odom": np.array(self.odom, float).reshape(-1, 6),
               "cmd": np.array(self.cmd, float).reshape(-1, 4),
               "goals": np.array(self.goals, float).reshape(-1, 3),
               "way_kind": np.array([k for _, k, _ in self.ways], "U8")}
        for name, items in (("scan", self.scans), ("obstacle", self.obstacles),
                            ("way", [(t, p) for t, _, p in self.ways])):
            out[name + "_t"], out[name + "_n"], out[name + "_xy"] = lists(items)
        return out


def pieces(data, name):
    """The point lists of ``arrays()`` again."""
    return np.split(data[name + "_xy"], np.cumsum(data[name + "_n"])[:-1]) \
        if len(data[name + "_n"]) else []


def nearest(points, others):
    """For each of the points the distance to the nearest of the others."""
    if not len(others):
        return np.full(len(points), np.inf)
    return np.array([np.sqrt(((others - p) ** 2).sum(1).min()) for p in points])


def along(points, length):
    """The first ``length`` metres of a line, a point every 0.1 m or less."""
    points = np.asarray(points, float)
    if len(points) < 2:
        return points
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(points, axis=0).T))])
    at = np.arange(0.0, min(length, s[-1]) + 1e-9, 0.1)
    return np.stack([np.interp(at, s, points[:, k]) for k in (0, 1)], 1)


def solid(scan_t, scans, now, after=WINDOW, cell=0.1):
    """What is in the way for certain from WINDOW before then to ``after``:
    centres of the cells that SCANS or more of the scans have a point in."""
    first, last = np.searchsorted(scan_t, [now - WINDOW, now + after])
    cells = [np.unique(np.floor(s / cell).astype(int), axis=0) for s in scans[first:last] if len(s)]
    if not cells:
        return np.zeros((0, 2))
    found, count = np.unique(np.concatenate(cells), axis=0, return_counts=True)
    return (found[count >= SCANS] + 0.5) * cell


def share(values):
    return round(float(np.mean(values)), 4) if len(values) else None


def spread(values):
    if not len(values):
        return None
    return {k: round(float(v), 4) for k, v in zip(
        ("p50", "p95", "max"), np.percentile(values, [50, 95, 100]))}


def measure(data, half_width=0.195, robot_radius=0.25):
    """The summary of a record. half_width: of the robot, m; robot_radius:
    how near an obstacle the planner's route may pass."""
    odom, cmd, goals = data["odom"], data["cmd"], data["goals"]
    out = {"odometry": len(odom), "scans": len(data["scan_t"]), "commands": len(cmd),
           "goals": len(goals)}
    if len(odom) < 2 or not len(cmd) or not len(goals):
        return out
    began, ended = goals[0, 0], odom[-1, 0]
    out["seconds"] = round(ended - began, 2)
    out["path_m"] = round(float(np.hypot(*np.diff(odom[:, 2:4], axis=0).T).sum()), 1)
    out["odometry_late_s"] = spread(odom[:, 0] - odom[:, 1])
    out["odometry_gap_s"] = spread(np.diff(odom[:, 0]))

    # Commands while there is a goal and odometry
    within = cmd[(cmd[:, 0] >= began) & (cmd[:, 0] <= ended)]
    i = np.searchsorted(odom[:, 0], within[:, 0], side="right") - 1
    out["odometry_age_at_command_s"] = spread(within[:, 0] - odom[i, 1])
    out["command_gap_s"] = spread(np.diff(within[:, 0]))
    walks = np.hypot(within[:, 1], within[:, 2]) >= STANDING[0]
    turns = np.abs(within[:, 3]) >= STANDING[1]
    out["walking"], out["turning_on_the_spot"] = share(walks), share(turns & ~walks)
    out["standing"] = share(~walks & ~turns)
    longest = since = 0.0
    for k in np.flatnonzero(~walks & ~turns):
        since = within[k, 0] if k == 0 or walks[k - 1] or turns[k - 1] else since
        longest = max(longest, within[k, 0] - since)
    out["longest_stand_s"] = round(longest, 2)
    if len(data.get("state_t", ())):  # the lite planner says what it does
        t = np.clip(np.append(data["state_t"], ended), began, ended)
        spent = {}
        for name, seconds in zip(data["state"], np.diff(t)):
            spent[str(name)] = spent.get(str(name), 0.0) + float(seconds) / (ended - began)
        out["states"] = {k: round(v, 4) for k, v in sorted(spent.items())}
    # Commands after the last odometry: when they became zero for good
    after = cmd[cmd[:, 0] > ended]
    moving = after[np.abs(after[:, 1:]).max(1) >= 1e-3] if len(after) else after
    out["after_the_odometry"] = {
        "commands": len(after),
        "last_moving_s": round(float(moving[-1, 0] - odom[-1, 0]), 3) if len(moving) else 0.0}

    # The planned ways against what the scans had shown until then
    scan_t, scans = data["scan_t"], pieces(data, "scan")
    ways, ob_t, obs = pieces(data, "way"), data["obstacle_t"], pieces(data, "obstacle")
    for kind in sorted(set(data["way_kind"])):
        mine = [k for k in np.flatnonzero(data["way_kind"] == kind)
                if began <= data["way_t"][k] <= ended]
        some = [k for k in mine if len(ways[k]) > 1]
        looked = some[::max(1, len(some) // 400)]
        clear = []
        for k in looked:
            way = along(ways[k], AHEAD)
            # The robot is where it is: not what is beside it there
            way = way[np.hypot(*(way - way[0]).T) > 0.5]
            if len(way):
                clear.append(nearest(
                    way, solid(scan_t, scans, data["way_t"][k], after=0.0)).min())
        clear = np.array(clear)
        out[kind] = {"count": len(mine), "empty": len(mine) - len(some),
                     "gap_s": spread(np.diff(data["way_t"][some])),
                     "looked_at": len(clear), "through_an_obstacle": share(clear < 0.1),
                     "nearer_than_half_width": share(clear < half_width),
                     "nearer_than_robot_radius": share(clear < robot_radius)}

    # The way the robot went is free: whether the planner had it blocked
    blocked, seen = [], []
    for t, points in zip(ob_t, obs):
        rest = odom[odom[:, 0] >= t, 2:4]
        went = along(rest, AHEAD)
        went = went[np.hypot(*(went - went[0]).T) > 0.5] if len(went) else went
        if t < began or not len(went):
            continue
        blocked.append(nearest(went, points).min() < half_width)
        seen.append(nearest(went, solid(scan_t, scans, t)).min() < half_width)
    blocked, seen = np.array(blocked, bool), np.array(seen, bool)
    out["the_way_it_went"] = {
        "looked_at": len(blocked), "planner_has_it_blocked": share(blocked),
        "scans_show_something_there": share(seen),
        "blocked_and_scans_show_nothing": share(blocked & ~seen)}
    # Goals nobody could stand at
    g = [nearest(goal[None, 1:], solid(scan_t, scans, goal[0]))[0] < robot_radius
         for goal in goals]
    out["goals_in_an_obstacle"] = share(g)
    return out


class CheckNode:

    def __init__(self, bus):
        self.bus = bus
        self.file = bus.param("file", "replay_check.npz")
        self.record = record = Record(bus.param("stand_height", 0.34))
        self.height = bus.param("obstacle_height", 0.15)
        self.states = []
        now = bus.now
        bus.subscribe("odom", "odom", lambda m: record.on_odom(now(), m), sensor=True)
        bus.subscribe("cloud", "cloud", lambda m: record.on_scan(now(), m), sensor=True)
        bus.subscribe("pose", "goal", lambda m: record.on_goal(now(), m))
        bus.subscribe("velocity", "cmd_vel", lambda m: record.on_cmd(now(), m))
        bus.subscribe("path", "route", lambda m: record.on_way(now(), m, "route"))
        bus.subscribe("path", "path", lambda m: record.on_way(now(), m, "path"))
        bus.subscribe("grid", "map", self.on_map)
        bus.subscribe("terrain", "terrain_map", self.on_terrain, newest=True)
        bus.subscribe("string", "state", lambda m: self.states.append((now(), m)))

    def on_map(self, grid):
        cells = np.argwhere(np.asarray(grid.cells) == 100)
        self.record.on_obstacles(self.bus.now(), (cells + 0.5) * grid.res + np.array(grid.origin))

    def on_terrain(self, cloud):
        self.record.on_obstacles(self.bus.now(), cloud.points[cloud.points[:, 3] > self.height])

    def finish(self):
        data = self.record.arrays()
        data["state_t"] = np.array([t for t, _ in self.states], float)
        data["state"] = np.array([s for _, s in self.states], "U16")
        np.savez_compressed(self.file, **data)
        print(self.file)
        print(json.dumps(measure(data), indent=1))


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1].endswith(".npz"):
        with np.load(sys.argv[1]) as found:
            print(json.dumps(measure(dict(found)), indent=1))
        sys.exit(0)
    bus = rosio.connect("replay_check")
    node = CheckNode(bus)
    try:
        bus.spin()
    finally:
        node.finish()
