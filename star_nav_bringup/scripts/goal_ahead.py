#!/usr/bin/env python3
"""Keeps the goal a few metres ahead of the robot.

Every ``period`` seconds it sends the planner the point ``distance`` metres
ahead of the robot, in the direction it faces, so the goal moves with the
robot and is never reached. It is for trying a planner on odometry and scans
from elsewhere, above all a recording's (docs/EXTERNAL_LOCALIZATION.md):
whoever carried the lidar decides where the robot is, and the planner is
asked for the way ahead all along. On a robot that follows the commands it
would walk on until something is in the way; it is not started by any robot's
launch file.

The point is not checked: it can be in a wall or behind one. What the planner
does then is its own. Without odometry no goal is sent.

  odom (nav_msgs/Odometry)
    ->  goal (geometry_msgs/PoseStamped, in the odometry's frame, at the
        robot's height and heading)

The same file is the node under ROS 1 and ROS 2: it meets ROS through the
bus of star_nav_lite.rosio.
"""

import math
import os
import sys

try:
    from star_nav_lite import rosio
except ImportError:  # from the source tree, without a built workspace
    sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                 "..", "..", "planner", "lite"))
    from star_nav_lite import rosio


class GoalAhead:

    def __init__(self, bus):
        self.bus = bus
        self.distance = bus.param("distance", 3.0)
        self.period = bus.param("period", 1.0)
        self.sent_at = None  # when the last goal was sent
        self.send = bus.advertise("pose", "goal")
        bus.subscribe("odom", "odom", self.on_odom, sensor=True)
        bus.log("the goal stays %.1f m ahead of the robot" % self.distance)

    def on_odom(self, odom):
        now = self.bus.now()
        # abs: a recording played again starts at an earlier time
        if self.sent_at is not None and abs(now - self.sent_at) < self.period:
            return
        self.sent_at = now
        yaw = rosio.yaw_of(odom.quat)
        x, y, z = odom.pos
        self.send(rosio.Pose(odom.t, odom.frame, (x + self.distance * math.cos(yaw),
                                                  y + self.distance * math.sin(yaw), z),
                             rosio.quat_of(yaw)))


if __name__ == "__main__":
    bus = rosio.connect("goal_ahead")
    GoalAhead(bus)
    bus.spin()
