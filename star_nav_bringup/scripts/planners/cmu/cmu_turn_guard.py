#!/usr/bin/env python3
"""Gives a legged robot room before it turns on the spot (CMU backend).

CMU's path follower turns the robot on the spot wherever it stands when the
path leaves in another direction, and the local planner checks the path, not
the turn. A turn sweeps the robot's corners and legs round its centre: the
Lite3 reaches 0.40 m. Measured over 403 turns (skills/planner-lab, round 3):
a turn that began with 0.50 m between the robot's centre and the nearest
obstacle never came within 0.10 m of one; of those that began with less, a
third did, and all of them had the room a step of 0.18 m or less away.

This node stands between the path follower and the robot. While the planner
asks for a turn on the spot and an obstacle is nearer than ``turn_room`` to
the robot's centre, the command it sends has a velocity towards where the
room is larger, and the turn waits: no turn rate at ``reach`` or less of
room, all of it at ``turn_room``. Everything else passes unchanged, and so
does the turn when no step gives more room or after ``patience`` seconds.
With ``turn_room`` 0 every command passes unchanged.

Obstacles are the points of CMU's terrain map higher than
``obstacle_height`` above the ground.

It is also where a person takes the robot over: a command on cmd_manual goes
to the robot in place of the planner's, whose commands are dropped until
``manual_timeout`` seconds (of this computer's clock) after the last one. A
manual command walks the robot no nearer than ``manual_clearance`` to an
obstacle: where its way is not free it is sent the turn alone, and
manual_blocked says so. A turn is not checked.

And it stops the robot when the odometry ends: CMU's path follower goes on
with its last speed. Without an odometry message for ``odom_timeout`` seconds
(of this computer's clock, whatever the messages' stamps say) or before the
first one, the planner's command is replaced by zero (0: never). A person's
command still passes, checked against where the robot was last.

  cmd_planned (geometry_msgs/TwistStamped, body frame), odom (nav_msgs/Odometry),
  terrain_map (sensor_msgs/PointCloud2, intensity = height above the ground),
  cmd_manual (geometry_msgs/TwistStamped, body frame)
    ->  cmd_vel (geometry_msgs/TwistStamped: forward, sideways, turn rate),
        manual_blocked (std_msgs/Bool, with every manual command)

The same file is the node under ROS 1 and ROS 2: it meets ROS through the
bus of star_nav_lite.rosio.
"""

import math
import os
import sys
import time

import numpy as np

try:
    from star_nav_lite import rosio
except ImportError:  # from the source tree, without a built workspace
    sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                 "..", "..", "..", "..", "planner", "lite"))
    from star_nav_lite import rosio

# A turn on the spot, as the path follower commands it: no speed forward
# (m/s) and a turn rate (rad/s).
SLOW, TURNING = 0.05, 0.2


class Guard:
    """What to send for what the planner asked (no ROS)."""

    def __init__(self, turn_room=0.0, reach=0.40, step_speed=0.3, gain=3.0, patience=3.0,
                 probe=0.05):
        self.turn_room = turn_room
        self.reach = reach
        self.step_speed = step_speed
        self.gain = gain  # 1/s: room missing -> speed of the step
        self.patience = patience
        self.probe = probe  # m: how far it looks for more room
        self.since = None  # when this turn's waiting began
        angles = np.arange(16) * (math.pi / 8.0)
        self.ring = np.stack([np.cos(angles), np.sin(angles)], 1)

    def room(self, points, xy):
        """Distance from xy to the nearest of the points (m)."""
        return float(np.sqrt(((points - xy) ** 2).sum(1).min()))

    def command(self, now, forward, turn, pos, yaw, points):
        """(forward, sideways, turn) to send, and the room when it stepped (else None)."""
        asked = (forward, 0.0, turn)
        if self.turn_room <= 0.0 or abs(forward) >= SLOW or abs(turn) <= TURNING:
            self.since = None
            return asked, None
        if points is None or not len(points):
            return asked, None
        pos = np.asarray(pos, float)
        room = self.room(points, pos)
        if room >= self.turn_room:
            return asked, None
        if self.since is None:
            self.since = now
        if now - self.since > self.patience:
            return asked, None
        around = [self.room(points, pos + self.probe * d) for d in self.ring]
        best = int(np.argmax(around))
        if around[best] <= room + 1e-3:
            return asked, None  # no step gives more room: as the planner asked
        speed = min(self.step_speed, max(0.1, self.gain * (self.turn_room - room)))
        wx, wy = speed * self.ring[best]
        c, s = math.cos(yaw), math.sin(yaw)
        share = (room - self.reach) / max(self.turn_room - self.reach, 1e-6)
        return (c * wx + s * wy, -s * wx + c * wy, turn * min(max(share, 0.0), 1.0)), room


class Manual:
    """A person's commands: whether they hold the robot, and whether the way
    they point is free (no ROS)."""

    def __init__(self, timeout=0.5, clearance=0.1, length=0.6, width=0.4, stop_time=0.5):
        self.timeout = timeout
        self.clearance = clearance  # m kept to an obstacle; 0: not checked
        self.half = np.array([length, width]) / 2.0 + clearance
        self.stop_time = stop_time  # s: it looks this far ahead at the speed asked
        self.last = None  # when the last manual command came

    def given(self, now):
        self.last = now

    def holds(self, now):
        return self.last is not None and now - self.last < self.timeout

    def free(self, forward, sideways, pos, yaw, points):
        """Whether the robot can walk that way: no obstacle comes into its box
        (``clearance`` larger on every side) on the next ``stop_time`` seconds
        of the way. Only obstacles ahead on that way count, so it can always
        walk away from one. points: obstacles in the world frame, (n, 2)."""
        speed = math.hypot(forward, sideways)
        if self.clearance <= 0.0 or speed < 1e-3 or points is None or not len(points):
            return True
        c, s = math.cos(yaw), math.sin(yaw)
        d = np.asarray(points, float) - np.asarray(pos, float)
        body = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 1)
        way = np.array([forward, sideways]) / speed
        ahead = body[body @ way > 0.0]
        for along in np.arange(0.0, speed * self.stop_time + 0.05, 0.05):
            if (np.abs(ahead - along * way) < self.half).all(1).any():
                return False
        return True


class Fresh:
    """Whether something came within the last ``timeout`` seconds (no ROS)."""

    def __init__(self, timeout=0.5):
        self.timeout = timeout  # 0: always fresh
        self.last = None

    def came(self, now):
        self.last = now

    def ok(self, now):
        return self.timeout <= 0.0 or (self.last is not None and now - self.last < self.timeout)


class GuardNode:

    def __init__(self, bus):
        self.bus = bus
        param = bus.param
        self.guard = Guard(
            turn_room=param("turn_room", 0.0), reach=param("reach", 0.40),
            step_speed=param("step_speed", 0.3), patience=param("patience", 3.0))
        self.obstacle_height = param("obstacle_height", 0.15)
        self.pose = None  # x, y, yaw
        self.points = None  # obstacles round the robot, (n, 2)
        self.said = -1e9  # when the log last had a line of this node

        self.manual = Manual(
            timeout=param("manual_timeout", 0.5), clearance=param("manual_clearance", 0.1),
            length=param("length", 0.6), width=param("width", 0.4))

        self.odometry = Fresh(param("odom_timeout", 0.5))

        self.send = bus.advertise("velocity", "cmd_vel")
        self.send_blocked = bus.advertise("bool", "manual_blocked")
        bus.subscribe("velocity", "cmd_planned", self.on_command)
        bus.subscribe("velocity", "cmd_manual", self.on_manual)
        steps = self.guard.turn_room > 0.0 or self.manual.clearance > 0.0
        if steps or self.odometry.timeout > 0.0:
            bus.subscribe("odom", "odom", self.on_odom, sensor=True)
        if steps:
            bus.subscribe("terrain", "terrain_map", self.on_terrain, newest=True)

    def say(self, text):
        """One line in two seconds at most."""
        if time.monotonic() - self.said >= 2.0:
            self.said = time.monotonic()
            self.bus.log("[turn_guard] " + text)

    def on_odom(self, odom):
        self.odometry.came(time.monotonic())
        self.pose = (odom.pos[0], odom.pos[1], rosio.yaw_of(odom.quat))

    def on_terrain(self, cloud):
        if self.pose is None:
            return
        pts = cloud.points[cloud.points[:, 3] > self.obstacle_height, :2]
        # A step is a few cm: what is within reach of it and no more.
        near = ((pts - np.array(self.pose[:2])) ** 2).sum(1) < 1.5 ** 2
        self.points = pts[near].astype(float)

    def on_manual(self, cmd):
        self.manual.given(time.monotonic())
        pose = self.pose
        free = pose is None or self.manual.free(
            cmd.forward, cmd.sideways, pose[:2], pose[2], self.points)
        if not free:
            cmd = cmd._replace(forward=0.0, sideways=0.0)
            self.say("manual command stopped: an obstacle within %.2f m of the way"
                     % self.manual.clearance)
        self.send(cmd)
        self.send_blocked(not free)

    def on_command(self, cmd):
        if self.manual.holds(time.monotonic()):
            return
        if not self.odometry.ok(time.monotonic()):
            self.send(cmd._replace(forward=0.0, sideways=0.0, turn=0.0))
            self.say("no odometry for %.1f s: the robot is stopped" % self.odometry.timeout)
            return
        pose = self.pose
        if pose is None:
            self.send(cmd)
            return
        (forward, sideways, turn), room = self.guard.command(
            self.bus.now(), cmd.forward, cmd.turn, pose[:2], pose[2], self.points)
        if room is not None:
            self.say("%.2f m of room at (%.2f, %.2f): stepping away before the turn"
                     % (room, pose[0], pose[1]))
        self.send(cmd._replace(forward=forward, sideways=sideways, turn=turn))


if __name__ == "__main__":
    bus = rosio.connect("cmu_turn_guard")
    GuardNode(bus)
    bus.spin()
