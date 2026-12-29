#!/usr/bin/env python3
"""Tests of scripts/goal_ahead.py on a bus without ROS:

    python3 -B star_nav_bringup/test/test_goal_ahead.py
"""

import math
import os
import sys
import unittest

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, "..", "scripts"))
sys.path.append(os.path.join(here, "..", "..", "planner", "lite"))
import goal_ahead  # noqa: E402
from star_nav_lite import rosio  # noqa: E402
from star_nav_lite.rosio.local import Hub  # noqa: E402


class GoalAheadTest(unittest.TestCase):

    def setUp(self):
        self.hub, self.goals = Hub(), []
        bus = self.hub.bus("test")
        bus.subscribe("pose", "goal", self.goals.append)
        self.send = bus.advertise("odom", "odom")
        goal_ahead.GoalAhead(self.hub.bus("goal_ahead", distance=3.0, period=1.0))

    def odom(self, t, x=0.0, y=0.0, yaw=0.0):
        self.hub.t = t
        self.send(rosio.Odom(t, "local", (x, y, 0.34), rosio.quat_of(yaw), None, None))

    def test_ahead_in_the_direction_it_faces(self):
        self.odom(10.0, 1.0, 2.0, math.pi / 2)
        goal, = self.goals
        self.assertEqual(goal.frame, "local")
        for got, wanted in zip(goal.pos, (1.0, 5.0, 0.34)):
            self.assertAlmostEqual(got, wanted)
        self.assertAlmostEqual(rosio.yaw_of(goal.quat), math.pi / 2)

    def test_one_goal_a_period_and_it_moves_with_the_robot(self):
        for i in range(31):  # 10 Hz, walking at 1 m/s
            self.odom(10.0 + 0.1 * i + 1e-6 * i, 0.1 * i)
        self.assertEqual([round(g.pos[0], 3) for g in self.goals], [3.0, 4.0, 5.0, 6.0])

    def test_no_odometry_no_goal(self):
        self.hub.run(5.0)
        self.assertEqual(self.goals, [])

    def test_a_clock_that_starts_again(self):
        self.odom(10.0)
        self.odom(2.0)
        self.assertEqual(len(self.goals), 2)


if __name__ == "__main__":
    unittest.main()
