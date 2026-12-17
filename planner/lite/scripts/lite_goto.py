#!/usr/bin/env python3
"""Sends the planner goals one after the other and waits at each for the
robot to arrive (by its odometry). The same file under ROS 1 and ROS 2:

    rosrun star_nav_lite lite_goto.py 3 0  3 2  0 0
    ros2 run star_nav_lite lite_goto.py 3 0  3 2  0 0 --ros-args -r odom:=/Odometry

Topics: goal (out), odom and lite_nav/state (in). Ends with 0 when the robot
came to every goal, with 1 when one took longer than --timeout.
"""

import argparse
import math
import os
import sys

_SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if os.path.isfile(os.path.join(_SRC, "star_nav_lite", "__init__.py")):
    sys.path.insert(0, _SRC)

from star_nav_lite import rosio  # noqa: E402


class Goto:

    def __init__(self, bus, goals, tolerance, timeout, frame):
        self.bus, self.goals, self.tolerance, self.timeout = bus, goals, tolerance, timeout
        self.frame = frame
        self.index, self.began, self.pos, self.state = 0, None, None, ""
        self.result = None
        self.send = bus.advertise("pose", "goal")
        bus.subscribe("odom", "odom", self.on_odom, sensor=True)
        bus.subscribe("string", "lite_nav/state", self.on_state, latched=True)
        bus.timer(0.5, self.tick)

    def on_odom(self, odom):
        self.pos = odom.pos

    def on_state(self, state):
        self.state = state

    def tick(self):
        if self.result is not None or self.pos is None:
            return
        now = self.bus.now()
        if self.began is None:
            self.began = now
        x, y = self.goals[self.index]
        left = math.hypot(x - self.pos[0], y - self.pos[1])
        if left < self.tolerance:
            self.bus.log("goal %d of %d (%.2f, %.2f): there after %.1f s" % (
                self.index + 1, len(self.goals), x, y, now - self.began))
            self.index, self.began = self.index + 1, None
            if self.index == len(self.goals):
                self.result = 0
            return
        if now - self.began > self.timeout:
            self.bus.log("goal %d of %d (%.2f, %.2f): %.2f m left after %.0f s, planner %s" % (
                self.index + 1, len(self.goals), x, y, left, self.timeout,
                self.state or "silent"), "error")
            self.result = 1
            return
        # Again and again: the planner may have started after this, and the
        # goal it has already changes nothing
        self.send(rosio.Pose(now, self.frame, (x, y, 0.0), (1.0, 0.0, 0.0, 0.0)))


def main():
    bus = rosio.connect("lite_goto")
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("xy", type=float, nargs="+", help="x y of each goal (m)")
    parser.add_argument("--tolerance", type=float, default=0.3, help="there within this (m)")
    parser.add_argument("--timeout", type=float, default=120.0, help="for each goal (s)")
    parser.add_argument("--frame", default="world")
    args = parser.parse_args(bus.argv())
    if len(args.xy) % 2:
        parser.error("x and y of each goal")
    goto = Goto(bus, list(zip(args.xy[0::2], args.xy[1::2])), args.tolerance, args.timeout,
                args.frame)
    bus.spin(until=lambda: goto.result is not None)
    sys.exit(goto.result if goto.result is not None else 1)


if __name__ == "__main__":
    main()
