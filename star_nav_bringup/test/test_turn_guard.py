#!/usr/bin/env python3
"""Tests of scripts/planners/cmu/cmu_turn_guard.py's rule, without a ROS master:

    python3 -B star_nav_bringup/test/test_turn_guard.py

Obstacles are points on the ground, as the terrain map gives them; the
robot stands at the origin.
"""

import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts",
                                "planners", "cmu"))
import cmu_turn_guard  # noqa: E402
from star_nav_lite import rosio  # noqa: E402
from star_nav_lite.rosio.local import Hub  # noqa: E402


def wall(y, x0=-1.0, x1=1.0):
    """Points every 2 cm along a wall parallel to x."""
    xs = np.arange(x0, x1 + 1e-9, 0.02)
    return np.stack([xs, np.full_like(xs, y)], 1)


class TurnGuardTest(unittest.TestCase):

    def guard(self, **kw):
        return cmu_turn_guard.Guard(turn_room=0.5, reach=0.4, **kw)

    def test_off_passes_everything(self):
        guard = cmu_turn_guard.Guard(turn_room=0.0)
        sent, room = guard.command(0.0, 0.0, 0.7, (0.0, 0.0), 0.0, wall(0.3))
        self.assertEqual(sent, (0.0, 0.0, 0.7))
        self.assertIsNone(room)

    def test_walking_passes(self):
        sent, room = self.guard().command(0.0, 0.6, 0.3, (0.0, 0.0), 0.0, wall(0.3))
        self.assertEqual(sent, (0.6, 0.0, 0.3))
        self.assertIsNone(room)

    def test_a_turn_with_room_passes(self):
        sent, room = self.guard().command(0.0, 0.0, 0.7, (0.0, 0.0), 0.0, wall(0.55))
        self.assertEqual(sent, (0.0, 0.0, 0.7))
        self.assertIsNone(room)

    def test_a_turn_beside_a_wall_steps_away_and_waits(self):
        """A wall 0.42 m to the left: a step to the right, a fifth of the turn."""
        (forward, sideways, turn), room = self.guard().command(
            0.0, 0.0, 0.7, (0.0, 0.0), 0.0, wall(0.42))
        self.assertAlmostEqual(room, 0.42, 2)
        self.assertAlmostEqual(forward, 0.0, 2)
        self.assertLess(sideways, -0.09)
        self.assertAlmostEqual(turn, 0.7 * 0.2, 2)

    def test_no_turn_within_reach(self):
        (_, sideways, turn), _ = self.guard().command(0.0, 0.0, -0.7, (0.0, 0.0), 0.0, wall(0.35))
        self.assertEqual(turn, 0.0)
        self.assertLess(sideways, -0.2)

    def test_the_step_is_in_the_body_frame(self):
        """The same wall, the robot facing it: the step is backwards."""
        (forward, sideways, _), _ = self.guard().command(
            0.0, 0.0, 0.7, (0.0, 0.0), math.pi / 2, wall(0.42))
        self.assertLess(forward, -0.09)
        self.assertAlmostEqual(sideways, 0.0, 2)

    def test_between_two_walls_turns_as_asked(self):
        """No step gives more room: the planner's command."""
        points = np.concatenate([wall(0.42), wall(-0.42)])
        sent, room = self.guard().command(0.0, 0.0, 0.7, (0.0, 0.0), 0.0, points)
        self.assertEqual(sent, (0.0, 0.0, 0.7))
        self.assertIsNone(room)

    def test_patience(self):
        """After `patience` seconds of one turn: as asked. A new turn waits again."""
        guard, points = self.guard(patience=3.0), wall(0.42)
        self.assertIsNotNone(guard.command(10.0, 0.0, 0.7, (0.0, 0.0), 0.0, points)[1])
        self.assertIsNotNone(guard.command(12.9, 0.0, 0.7, (0.0, 0.0), 0.0, points)[1])
        self.assertEqual(guard.command(13.1, 0.0, 0.7, (0.0, 0.0), 0.0, points)[0],
                         (0.0, 0.0, 0.7))
        guard.command(13.2, 0.6, 0.0, (0.0, 0.0), 0.0, points)  # walks on
        self.assertIsNotNone(guard.command(13.3, 0.0, 0.7, (0.0, 0.0), 0.0, points)[1])

    def test_no_map_passes(self):
        sent, _ = self.guard().command(0.0, 0.0, 0.7, (0.0, 0.0), 0.0, None)
        self.assertEqual(sent, (0.0, 0.0, 0.7))


class ManualTest(unittest.TestCase):
    """A person's commands hold the robot until they stop coming, and walk it
    no nearer than the clearance to an obstacle."""

    def manual(self, **kw):
        # A Lite3: its box and 0.1 m reach 0.405 m ahead and 0.295 m to a side
        return cmu_turn_guard.Manual(timeout=0.5, clearance=0.1, length=0.61, width=0.39, **kw)

    def test_planner_until_a_manual_command(self):
        self.assertFalse(self.manual().holds(100.0))

    def test_holds_while_commands_come(self):
        manual = self.manual()
        manual.given(10.0)
        self.assertTrue(manual.holds(10.4))
        manual.given(10.4)
        self.assertTrue(manual.holds(10.8))

    def test_planner_again_after_the_timeout(self):
        manual = self.manual()
        manual.given(10.0)
        self.assertFalse(manual.holds(10.6))

    def test_stops_before_a_wall_ahead(self):
        """A wall across the way 0.6 m ahead: 0.2 m from the box. At 0.4 m/s the
        way of the next 0.5 s reaches it, at 0.1 m/s it does not."""
        across = wall(0.6)[:, ::-1]  # x = 0.6, y from -1 to 1
        self.assertFalse(self.manual().free(0.4, 0.0, (0.0, 0.0), 0.0, across))
        self.assertTrue(self.manual().free(0.1, 0.0, (0.0, 0.0), 0.0, across))

    def test_walks_away_from_a_wall_it_touches(self):
        across = wall(0.32)[:, ::-1]
        manual = self.manual()
        self.assertFalse(manual.free(0.1, 0.0, (0.0, 0.0), 0.0, across))
        self.assertFalse(manual.free(0.0, 0.2, (0.0, 0.0), 0.0, across))
        self.assertTrue(manual.free(-0.4, 0.0, (0.0, 0.0), 0.0, across))

    def test_walks_along_a_wall(self):
        """A wall 0.4 m to the left is clear of the box on the way forward and
        in the way of a step to the left."""
        manual = self.manual()
        self.assertTrue(manual.free(0.8, 0.0, (0.0, 0.0), 0.0, wall(0.4)))
        self.assertFalse(manual.free(0.0, 0.4, (0.0, 0.0), 0.0, wall(0.4)))

    def test_in_the_robots_frame(self):
        """The robot at (2, 1) facing +y; the wall is 0.6 m ahead of it."""
        ahead = wall(1.6, 1.0, 3.0)
        manual = self.manual()
        self.assertFalse(manual.free(0.4, 0.0, (2.0, 1.0), math.pi / 2, ahead))
        self.assertTrue(manual.free(-0.4, 0.0, (2.0, 1.0), math.pi / 2, ahead))
        self.assertTrue(manual.free(0.4, 0.0, (2.0, 1.0), 0.0, ahead))

    def test_not_checked(self):
        across = wall(0.6)[:, ::-1]
        manual = cmu_turn_guard.Manual(clearance=0.0)
        self.assertTrue(manual.free(0.4, 0.0, (0.0, 0.0), 0.0, across))
        self.assertTrue(self.manual().free(0.4, 0.0, (0.0, 0.0), 0.0, None))


class OdometryTest(unittest.TestCase):
    """The robot is stopped when the odometry ends: the path follower goes on
    with its last speed."""

    def setUp(self):
        self.clock = 100.0
        self.real, cmu_turn_guard.time.monotonic = cmu_turn_guard.time.monotonic, lambda: self.clock
        self.addCleanup(setattr, cmu_turn_guard.time, "monotonic", self.real)

    def node(self, **params):
        self.hub, self.sent = Hub(), []
        cmu_turn_guard.GuardNode(self.hub.bus("cmu_turn_guard", **params))
        bus = self.hub.bus("test")
        bus.subscribe("velocity", "cmd_vel", self.sent.append)
        self.odom = bus.advertise("odom", "odom")
        self.planned = bus.advertise("velocity", "cmd_planned")
        self.manual = bus.advertise("velocity", "cmd_manual")

    def pose(self):
        self.odom(rosio.Odom(0.0, "world", (0.0, 0.0, 0.3), (1.0, 0.0, 0.0, 0.0), None, None))

    def command(self):
        self.planned(rosio.Velocity(0.0, 0.6, 0.0, 0.2))
        return tuple(self.sent[-1][1:])

    def test_stops_without_odometry(self):
        self.node(odom_timeout=0.5)
        self.assertEqual(self.command(), (0.0, 0.0, 0.0))  # none came yet
        self.pose()
        self.clock += 0.4
        self.assertEqual(self.command(), (0.6, 0.0, 0.2))
        self.clock += 0.2
        self.assertEqual(self.command(), (0.0, 0.0, 0.0))
        self.pose()
        self.assertEqual(self.command(), (0.6, 0.0, 0.2))

    def test_stops_with_nothing_else_asked_of_it(self):
        """Neither room for a turn nor a manual clearance: it takes the
        odometry all the same."""
        self.node(odom_timeout=0.5, turn_room=0.0, manual_clearance=0.0)
        self.pose()
        self.assertEqual(self.command(), (0.6, 0.0, 0.2))
        self.clock += 1.0
        self.assertEqual(self.command(), (0.0, 0.0, 0.0))

    def test_a_person_walks_it_without_odometry(self):
        self.node(odom_timeout=0.5)
        self.manual(rosio.Velocity(0.0, 0.3, 0.0, 0.0))
        self.assertEqual(tuple(self.sent[-1][1:]), (0.3, 0.0, 0.0))

    def test_never(self):
        self.node(odom_timeout=0.0)
        self.assertEqual(self.command(), (0.6, 0.0, 0.2))


if __name__ == "__main__":
    unittest.main()
