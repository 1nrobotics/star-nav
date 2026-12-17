#!/usr/bin/env python3
"""Writes down what a walking robot's planner was given and what it did.

For reading a run afterwards: where the robot was, where it was sent and
which way it was told to go, in one small text file instead of a bag. A
`legged` run (the CMU planner) starts it when STAR_NAV_TRACE names a file
(exploration_ground.launch):

    STAR_NAV_TRACE=/tmp/run.jsonl rostest star_nav_bringup frontier_smoke.test

One line of JSON per record, ``t`` in simulated seconds:

    {"k": "pose", "t", "x", "y", "z", "yaw", "v", "w", "cv", "cw"}
        ``rate`` times a second: position, heading, speed along the ground
        and turn rate; cv, cw: the velocity the planner asked for (forward,
        turn). Where a node changed it on the way to the robot
        (cmu_turn_guard.py) also sv, sy, sw: what was sent (forward,
        sideways, turn)
    {"k": "goal", "t", "x", "y"}     every goal the planner is given
    {"k": "way", "t", "x", "y"}      the router's waypoint, when it moves
    {"k": "route", "t", "xy"}        the router's route, once a second
    {"k": "path", "t", "xy"}         the local planner's path, twice a second
    {"k": "state", "t", "s"}         the exploration's state, when it changes
    {"k": "contacts", "t", "n"}      the simulator's count, when it changes

Positions are in the world frame, metres; a path's points are those the
planner gave, moved to where the robot was when they came.

One file for ROS 1 and ROS 2: it meets ROS through the bus of
star_nav_lite.rosio.
"""

import json
import math
import os
import sys
import threading

try:
    from star_nav_lite import rosio
except ImportError:  # from the source tree, without a built workspace
    sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                 "..", "..", "planner", "lite"))
    from star_nav_lite import rosio


def thin(points, step):
    """``points`` with those nearer than ``step`` to the last kept one left out."""
    out = []
    for p in points:
        if not out or math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) >= step:
            out.append(p)
    if points and out[-1] != points[-1]:
        out.append(points[-1])
    return out


class Recorder:

    def __init__(self, bus):
        self.bus = bus
        self.file = open(bus.param("file", ""), "w", buffering=1)
        self.lock = threading.Lock()
        self.pose = None  # x, y, z, yaw, v, w
        self.cmd = ((0.0, 0.0, 0.0), None)  # sent to the robot (forward, sideways, turn); stamp
        self.planned = {}  # stamp -> what the planner asked for with it, where a node changes it
        self.way = None
        self.state = None
        self.contacts = None
        self.last = {}
        bus.subscribe("odom", "odom", self.on_odom, sensor=True)
        bus.subscribe("velocity", "cmd_vel", self.on_cmd)
        bus.subscribe("velocity", "cmd_planned", self.on_planned)
        bus.subscribe("pose", "goal", self.on_goal)
        bus.subscribe("point", "way_point", self.on_way)
        bus.subscribe("path", "route", self.on_route)
        bus.subscribe("path", "path", self.on_path)
        bus.subscribe("string", "state", self.on_state)
        # Latched: the simulator's bridge sends the count when it changes
        bus.subscribe("count", "contacts", self.on_contacts, latched=True)
        bus.timer(1.0 / bus.param("rate", 10.0), self.sample)

    def close(self):
        with self.lock:
            self.file.close()

    def write(self, kind, **fields):
        record = {"k": kind, "t": round(self.bus.now(), 3)}
        record.update(fields)
        with self.lock:
            if not self.file.closed:
                self.file.write(json.dumps(record, separators=(",", ":")) + "\n")

    def due(self, kind, period):
        now = self.bus.now()
        if now - self.last.get(kind, -1e9) < period:
            return False
        self.last[kind] = now
        return True

    def on_odom(self, odom):
        x, y, z = odom.pos
        self.pose = (x, y, z, rosio.yaw_of(odom.quat), math.hypot(odom.vel[0], odom.vel[1]),
                     odom.omega[2])

    def on_cmd(self, cmd):
        self.cmd = ((cmd.forward, cmd.sideways, cmd.turn), cmd.t)

    def on_planned(self, cmd):
        # The stamp is the odometry's: two commands can carry the same one.
        planned = self.planned if len(self.planned) < 100 else {}
        planned.setdefault(cmd.t, []).append((cmd.forward, cmd.sideways, cmd.turn))
        self.planned = planned

    def sample(self):
        if self.pose is None:
            return
        x, y, z, yaw, v, w = self.pose
        # The node in between keeps the stamp: the command the sent one was made of.
        sent, stamp = self.cmd
        asked = sent
        differs = [max(abs(a - b) for a, b in zip(sent, c)) for c in self.planned.get(stamp, [])]
        if differs and min(differs) > 0.01:
            asked = self.planned[stamp][-1]
        changed = {}
        if asked is not sent:
            changed = {"sv": round(sent[0], 3), "sy": round(sent[1], 3), "sw": round(sent[2], 3)}
        self.write("pose", x=round(x, 3), y=round(y, 3), z=round(z, 3), yaw=round(yaw, 3),
                   v=round(v, 3), w=round(w, 3), cv=round(asked[0], 3), cw=round(asked[2], 3),
                   **changed)

    def on_goal(self, goal):
        self.write("goal", x=round(goal.pos[0], 3), y=round(goal.pos[1], 3))

    def on_way(self, point):
        way = (round(point.pos[0], 3), round(point.pos[1], 3))
        if self.way is None or math.hypot(way[0] - self.way[0], way[1] - self.way[1]) >= 0.05:
            self.way = way
            self.write("way", x=way[0], y=way[1])

    def on_route(self, route):
        if self.due("route", 1.0):
            points = [(round(float(p[0]), 2), round(float(p[1]), 2)) for p in route.points]
            self.write("route", xy=thin(points, 0.2))

    def on_path(self, path):
        if self.pose is None or not self.due("path", 0.5):
            return
        x, y, _, yaw, _, _ = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        points = [(round(float(x + c * p[0] - s * p[1]), 2),
                   round(float(y + s * p[0] + c * p[1]), 2)) for p in path.points]
        self.write("path", xy=thin(points, 0.2))

    def on_state(self, state):
        if state != self.state:
            self.state = state
            self.write("state", s=state)

    def on_contacts(self, contacts):
        if contacts != self.contacts:
            self.contacts = contacts
            self.write("contacts", n=contacts)


if __name__ == "__main__":
    bus = rosio.connect("trace_recorder")
    recorder = Recorder(bus)
    try:
        bus.spin()
    finally:
        recorder.close()
