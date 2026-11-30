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


if __name__ == "__main__":
    unittest.main()
