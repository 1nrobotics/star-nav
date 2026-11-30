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
"""

import json
import math
import threading

import rospy
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String, UInt32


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

    def __init__(self):
        self.file = open(rospy.get_param("~file"), "w", buffering=1)
        self.lock = threading.Lock()
        self.pose = None  # x, y, z, yaw, v, w
        self.cmd = ((0.0, 0.0, 0.0), None)  # sent to the robot (forward, sideways, turn); stamp
        self.planned = {}  # stamp -> what the planner asked for with it, where a node changes it
        self.way = None
        self.state = None
        self.contacts = None
        self.last = {}
        rospy.Subscriber("odom", Odometry, self.on_odom, queue_size=1)
        rospy.Subscriber("cmd_vel", TwistStamped, self.on_cmd, queue_size=1)
        rospy.Subscriber("cmd_planned", TwistStamped, self.on_planned, queue_size=1)
        rospy.Subscriber("goal", PoseStamped, self.on_goal, queue_size=10)
        rospy.Subscriber("way_point", PointStamped, self.on_way, queue_size=1)
        rospy.Subscriber("route", Path, self.on_route, queue_size=1)
        rospy.Subscriber("path", Path, self.on_path, queue_size=1)
        rospy.Subscriber("state", String, self.on_state, queue_size=10)
        rospy.Subscriber("contacts", UInt32, self.on_contacts, queue_size=10)
        rospy.Timer(rospy.Duration(1.0 / rospy.get_param("~rate", 10.0)), self.sample)
        rospy.on_shutdown(self.file.close)

    def write(self, kind, **fields):
        record = {"k": kind, "t": round(rospy.get_time(), 3)}
        record.update(fields)
        with self.lock:
            if not self.file.closed:
                self.file.write(json.dumps(record, separators=(",", ":")) + "\n")

    def due(self, kind, period):
        now = rospy.get_time()
        if now - self.last.get(kind, -1e9) < period:
            return False
        self.last[kind] = now
        return True

    def on_odom(self, msg):
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, p.z, yaw, math.hypot(v.linear.x, v.linear.y), v.angular.z)

    def on_cmd(self, msg):
        self.cmd = ((msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z),
                    msg.header.stamp.to_nsec())

    def on_planned(self, msg):
        # The stamp is the odometry's: two commands can carry the same one.
        planned = self.planned if len(self.planned) < 100 else {}
        planned.setdefault(msg.header.stamp.to_nsec(), []).append(
            (msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z))
        self.planned = planned

    def sample(self, _):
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

    def on_goal(self, msg):
        self.write("goal", x=round(msg.pose.position.x, 3), y=round(msg.pose.position.y, 3))

    def on_way(self, msg):
        way = (round(msg.point.x, 3), round(msg.point.y, 3))
        if self.way is None or math.hypot(way[0] - self.way[0], way[1] - self.way[1]) >= 0.05:
            self.way = way
            self.write("way", x=way[0], y=way[1])

    def on_route(self, msg):
        if self.due("route", 1.0):
            points = [(round(p.pose.position.x, 2), round(p.pose.position.y, 2)) for p in msg.poses]
            self.write("route", xy=thin(points, 0.2))

    def on_path(self, msg):
        if self.pose is None or not self.due("path", 0.5):
            return
        x, y, _, yaw, _, _ = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        points = [(round(x + c * p.pose.position.x - s * p.pose.position.y, 2),
                   round(y + s * p.pose.position.x + c * p.pose.position.y, 2)) for p in msg.poses]
        self.write("path", xy=thin(points, 0.2))

    def on_state(self, msg):
        if msg.data != self.state:
            self.state = msg.data
            self.write("state", s=msg.data)

    def on_contacts(self, msg):
        if msg.data != self.contacts:
            self.contacts = msg.data
            self.write("contacts", n=msg.data)


if __name__ == "__main__":
    rospy.init_node("trace_recorder")
    Recorder()
    rospy.spin()
