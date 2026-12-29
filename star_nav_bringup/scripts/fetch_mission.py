#!/usr/bin/env python3
"""Fetches a bottle: walks to the table it stands on, takes it with the right
hand, carries it to another table and puts it down there.

Takes the place of exploration_node and its preset waypoints
(``explore:=fetch`` of exploration_ground.launch), for a robot with hands.
The planner walks the robot from table to table: it is sent a place in front
of the table as its goal (/move_base_simple/goal), like any other. From
there this node steers the robot the last half metre itself: a planner stops
somewhere near its goal, and the table is an obstacle to it. It does so with
/cmd_vel_manual, which every planner that sends a velocity gives way to and
keeps clear of obstacles (docs/PLANNER_INTERFACE.md). With the robot standing
at the table it moves the hands.

Subscribes ``odom``, /exploration/trigger, hands/state (where the fingertips
are), hands/opening (m between the fingers) and the poses of what it handles:
objects/bottle (its middle), objects/source_table and objects/goal_table
(the middle of the front edge of the top, x away from the robot). The
simulator sends their true poses.
Publishes hands/goal, hands/grip and, like exploration_node,
/exploration/state: WAIT_TRIGGER, GO_TO_SOURCE, TAKE, GO_TO_GOAL, PUT, FINISH.
/exploration/finish stops it, as it stops exploration_node.
When it cannot go on it logs a line with FAILED, lets the robot stand and is
in FINISH too.

One file for ROS 1 and ROS 2: it meets ROS through the bus of
star_nav_lite.rosio.
"""

import collections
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

HAND = "right"
OTHER = "left"

# The motion at a table, measured with the G1 (mujoco_sim's fetch.py has the
# same numbers and their runs); lengths in m.
STAND = (0.48, 0.17)    # the robot's centre behind and to the left of the bottle
AWAY = 0.65             # behind there it turns to the table and away from it
CLOSER = 0.10           # beyond there the hands go, for the body trails them
THERE = (0.10, 0.12)    # near enough to a place (m, rad)
DEEPER = 0.04           # the fingertips go past the bottle's middle line
BACK = 0.13             # the hand comes from, and goes back
LIFT = 0.12
GAP = 0.004             # above the table at which the bottle is let go
NEAR, BLOCKED = 0.004, 0.04  # a miss of the hand in between is corrected
# The fingertips, level: ahead, to the side, and above the table, or above the
# floor to walk with the bottle
READY = (0.303, 0.20, 0.26)
CARRY = (0.263, 0.237, 0.85)
PATIENCE = 8.0          # s that a hand may come later than it should
EDGE = 0.12             # from the goal table's front edge to the bottle
HELD = 0.03             # the fingers are wider apart than this round a bottle


class Failed(Exception):
    """The mission cannot go on."""


class Table(collections.namedtuple("Table", "x y height yaw")):
    """The middle of the front edge, and the heading of a robot in front."""

    def point(self, deep, left, up=0.0):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.array([self.x + c * deep - s * left, self.y + s * deep + c * left,
                         self.height + up])

    def left_of(self, point):
        """How far ``point`` is along the edge."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return -s * (point[0] - self.x) + c * (point[1] - self.y)

    def stand(self, left, back=0.0):
        """Where the robot stands for a bottle at ``left`` of the middle."""
        return self.point(EDGE - STAND[0] - back, left + STAND[1])[:2]


def velocity_to(place, yaw, pose, max_speed, max_turn=0.8, gain=1.5):
    """The body's velocity (forward, sideways, turn) towards a place."""
    err = np.asarray(place, float) - pose[:2]
    vel = gain * err if np.hypot(*err) > 0.03 else np.zeros(2)
    vel *= min(1.0, max_speed / max(np.hypot(*vel), 1e-9))
    c, s = math.cos(pose[2]), math.sin(pose[2])
    turn = math.remainder(yaw - pose[2], 2.0 * math.pi)
    turn = 0.0 if abs(turn) < 0.05 else min(max(gain * turn, -max_turn), max_turn)
    return c * vel[0] + s * vel[1], -s * vel[0] + c * vel[1], turn


class FetchMission:

    def __init__(self, bus):
        self.bus = bus
        param = bus.param
        self.frame = param("frame_id", "world")
        self.altitude = param("altitude", 0.78)
        self.speed = param("dock_speed", 0.4)          # m/s, at the tables
        self.arrival = param("goal_tolerance", 0.4)    # m, the planner's part ends
        self.walk_timeout = param("walk_timeout", 120.0)
        self.dock_timeout = param("dock_timeout", 30.0)

        self.pose = None        # x, y, yaw
        self.moving = 0.0       # m/s
        self.tip = None         # position of the right fingertips
        self.opening = None
        self.objects = {}
        self.triggered = self.stopped = False
        self.state = "WAIT_TRIGGER"
        self.work = None        # the running mission, a generator
        self.manual = None      # the velocity this node sends, or None
        self.holding = False
        self.finished = 0

        self.send_goal = bus.advertise("pose", "/move_base_simple/goal")
        self.send_velocity = bus.advertise("velocity", "/cmd_vel_manual")
        self.send_state = bus.advertise("string", "/exploration/state")
        self.send_reach = bus.advertise("reach", "hands/goal")
        self.send_grip = bus.advertise("joints", "hands/grip")
        bus.subscribe("odom", "odom", self.on_odom, sensor=True)
        bus.subscribe("hands", "hands/state", self.on_hands, sensor=True)
        bus.subscribe("joints", "hands/opening", self.on_opening, sensor=True)
        for name in ("bottle", "source_table", "goal_table"):
            bus.subscribe("pose", "objects/" + name,
                          lambda pose, name=name: self.objects.__setitem__(name, pose),
                          sensor=True)
        bus.subscribe("pose", "/exploration/trigger", self.on_trigger)
        bus.subscribe("empty", "/exploration/finish", self.on_finish)
        bus.timer(0.05, self.tick)

    # -- input -----------------------------------------------------------

    def on_odom(self, odom):
        self.pose = np.array([odom.pos[0], odom.pos[1], rosio.yaw_of(odom.quat)])
        self.moving = math.hypot(odom.vel[0], odom.vel[1]) + 0.3 * abs(odom.omega[2])

    def on_hands(self, hands):
        if HAND in hands.poses:
            self.tip = np.array(hands.poses[HAND][0])

    def on_opening(self, joints):
        self.opening = joints.positions.get(HAND)

    def on_trigger(self, _pose):
        self.triggered = True

    def on_finish(self, _empty):
        self.stopped = True

    def table(self, name):
        pose = self.objects[name]
        return Table(pose.pos[0], pose.pos[1], pose.pos[2], rosio.yaw_of(pose.quat))

    # -- the machine -----------------------------------------------------

    def tick(self):
        ready = (self.pose is not None and self.tip is not None and self.opening is not None
                 and len(self.objects) == 3)
        if self.work is not None:
            try:
                if self.stopped:
                    raise Failed("stopped by the operator")
                if self.holding and self.opening < HELD:
                    raise Failed("lost the bottle")
                next(self.work)
            except StopIteration:
                self.log("the bottle is on the goal table")
                self.end()
            except Failed as problem:
                self.log("FAILED in %s: %s" % (self.state, problem), "warn")
                self.go(self.pose)  # else the planner walks it to its last goal
                self.end()
            if self.manual is not None:
                self.send_velocity(rosio.Velocity(self.bus.now(), *self.manual))
        elif self.state == "FINISH":
            self.finished += 1
            if self.finished > 40:
                self.state, self.triggered = "WAIT_TRIGGER", False
        elif self.triggered and ready:
            self.triggered = self.stopped = False
            self.work = self.mission()
        self.send_state(self.state)

    def end(self):
        self.work, self.holding, self.manual = None, False, None
        self.state, self.finished = "FINISH", 0

    def log(self, text, level="info"):
        self.bus.log("[fetch] " + text, level)

    def wait(self, seconds):
        end = self.bus.now() + seconds
        while self.bus.now() < end:
            yield

    # -- the mission -----------------------------------------------------

    def mission(self):
        self.state = "GO_TO_SOURCE"
        source, goal = self.table("source_table"), self.table("goal_table")
        spot = source.left_of(self.objects["bottle"].pos)
        yield from self.go_to(source, spot)
        self.state = "TAKE"
        height = yield from self.take(source)
        yield from self.both(source, spot, AWAY, 3.0)
        yield from self.carry(CARRY)
        self.state = "GO_TO_GOAL"
        yield from self.go_to(goal, 0.0)
        self.state = "PUT"
        yield from self.put(goal, height)
        yield from self.both(goal, 0.0, AWAY, 3.0)
        yield from self.carry(None)

    # -- walking ---------------------------------------------------------

    def go_to(self, table, left):
        """With the planner to the front of the table. From there the body
        follows the hands up to it."""
        front = table.stand(left, AWAY)
        self.log("walking to a table at (%.2f, %.2f)" % (table.x, table.y))
        yield from self.walk(front)
        yield from self.drive(front, table.yaw)
        self.manual = (0.0, 0.0, 0.0)
        yield from self.both(table, left, AWAY, 1.5)
        yield from self.both(table, left, -CLOSER, 3.0)
        yield from self.wait(1.0)

    def walk(self, place):
        """To about ``place``, with the planner."""
        end, sent, still = self.bus.now() + self.walk_timeout, None, 0.0
        while np.hypot(*(self.pose[:2] - place)) > self.arrival:
            now = self.bus.now()
            if now > end:
                raise Failed("TIMEOUT: %.2f m from (%.2f, %.2f), where the planner was to go"
                             % (np.hypot(*(self.pose[:2] - place)), place[0], place[1]))
            if self.moving > 0.05:
                still = now
            # Again if it stands still: a goal can be lost
            if sent is None or now - max(sent, still) > 3.0:
                sent = now
                self.go(place)
            self.manual = None
            yield

    def go(self, place):
        self.send_goal(rosio.Pose(self.bus.now(), self.frame,
                                  (place[0], place[1], self.altitude), (1.0, 0.0, 0.0, 0.0)))

    def drive(self, place, yaw):
        """Straight to ``place``, without the planner, and stands there."""
        end, there = self.bus.now() + self.dock_timeout, 0
        while there < 6:
            off = np.hypot(*(self.pose[:2] - place))
            turn = abs(math.remainder(yaw - self.pose[2], 2.0 * math.pi))
            there = there + 1 if off < THERE[0] and turn < THERE[1] else 0
            if self.bus.now() > end:
                raise Failed("TIMEOUT: %.2f m, %.2f rad from its place at a table" % (off, turn))
            self.manual = velocity_to(place, yaw, self.pose, self.speed)
            yield
        self.manual = (0.0, 0.0, 0.0)
        yield from self.wait(1.0)

    # -- the hands -------------------------------------------------------

    def reach(self, tip, yaw, seconds):
        """The right fingertips, level, to a place in the world. With a goal
        for one hand the feet stay."""
        yield from self.move({HAND: tip}, yaw, seconds)

    def both(self, table, left, back, seconds):
        """Both hands level above the table's height, as a body has them that
        stands ``back`` from its place at the table. The body follows."""
        ahead, side, above = READY
        deep, wide = EDGE - STAND[0] - back + ahead, left + STAND[1]
        yield from self.move({OTHER: table.point(deep, wide + side, above),
                              HAND: table.point(deep, wide - side, above)},
                             table.yaw, seconds)

    def move(self, tips, yaw, seconds):
        self.send_reach(rosio.Reach(self.bus.now(), self.frame, {
            name: (tuple(tip), rosio.quat_of(yaw)) for name, tip in tips.items()}, seconds))
        yield from self.wait(seconds)
        # The robot moves its hands once it stands still
        end = self.bus.now() + PATIENCE
        while np.linalg.norm(self.tip - tips[HAND]) > BLOCKED:
            if self.bus.now() > end:
                raise Failed("TIMEOUT: the hand is %.2f m from its place"
                             % np.linalg.norm(self.tip - tips[HAND]))
            yield

    def settle(self, tip, yaw):
        """Lets the hand arrive, and aims past the place by what it misses.
        Returns where it aimed."""
        yield from self.wait(0.5)
        aim = np.array(tip, float)
        for _ in range(2):
            miss = self.tip - tip
            if not NEAR < np.linalg.norm(miss) < BLOCKED:
                break
            aim = aim - miss
            yield from self.reach(aim, yaw, 0.5)
            yield from self.wait(0.5)
        return aim

    def carry(self, place):
        """Both hands level at a ``place`` from the body, and None: back
        beside it. The robot walks again when they are there."""
        self.manual = (0.0, 0.0, 0.0)
        poses = {} if place is None else {
            name: ((place[0], y, place[2]), (1.0, 0.0, 0.0, 0.0))
            for name, y in ((OTHER, place[1]), (HAND, -place[1]))}
        self.send_reach(rosio.Reach(self.bus.now(), "base", poses, 1.5))
        yield from self.wait(1.7)

    def grip(self, opening):
        self.send_grip(rosio.Joints(self.bus.now(), {HAND: opening}))
        yield from self.wait(1.0)

    def take(self, table):
        """Returns the height of the bottle's middle above the table."""
        bottle = np.array(self.objects["bottle"].pos)
        ahead = np.array([math.cos(table.yaw), math.sin(table.yaw), 0.0])
        tip = bottle + DEEPER * ahead
        before = tip - BACK * ahead
        yield from self.reach(before, table.yaw, 1.5)
        yield from self.settle(before, table.yaw)
        yield from self.reach(tip, table.yaw, 1.2)
        aim = yield from self.settle(tip, table.yaw)
        yield from self.grip(0.0)
        if self.opening < HELD:
            raise Failed("the fingers closed beside the bottle")
        self.holding = True
        self.log("has the bottle, %.0f mm between the fingers" % (1000 * self.opening))
        yield from self.reach(aim + [0.0, 0.0, LIFT], table.yaw, 1.0)
        return bottle[2] - table.height

    def put(self, table, height):
        above = table.point(EDGE + DEEPER, 0.0, height + GAP + LIFT)
        yield from self.reach(above, table.yaw, 1.5)
        yield from self.settle(above, table.yaw)
        # On the way the bottle has moved between the fingers
        in_hand = self.tip - np.array(self.objects["bottle"].pos)
        tip = table.point(EDGE, 0.0, height + GAP) + in_hand
        yield from self.reach(tip, table.yaw, 1.2)
        aim = yield from self.settle(tip, table.yaw)
        self.holding = False
        yield from self.grip(1.0)
        ahead = np.array([math.cos(table.yaw), math.sin(table.yaw), 0.0])
        yield from self.reach(aim - BACK * ahead, table.yaw, 1.0)


if __name__ == "__main__":
    bus = rosio.connect("fetch_mission")
    FetchMission(bus)
    bus.spin()
