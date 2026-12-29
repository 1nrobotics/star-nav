#!/usr/bin/env python3
"""Tests of scripts/replay_check.py's measurements, without ROS:

    python3 -B star_nav_bringup/test/test_replay_check.py

A robot walks 10 m along x at 1 m/s; the scans show a wall beside it, or
across its way.
"""

import os
import sys
import unittest

import numpy as np

here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, "..", "scripts"))
sys.path.append(os.path.join(here, "..", "..", "planner", "lite"))
import replay_check  # noqa: E402
from star_nav_lite import rosio  # noqa: E402


def line(x0, y0, x1, y1, z=0.3):
    t = np.arange(0.0, 1.0, 0.004)[:, None]
    return np.hstack([(1 - t) * (x0, y0) + t * (x1, y1), np.full_like(t, z)]).astype(np.float32)


BESIDE = line(-2, 1.0, 14, 1.0)


class ReplayCheckTest(unittest.TestCase):

    def record(self, scan, route_y=0.0, known=None, cmd=(0.5, 0.0, 0.0), late=0.05):
        rec = replay_check.Record(stand_height=0.34)
        for i in range(101):
            t = 100.0 + 0.1 * i
            x = 0.1 * i
            rec.on_odom(t + late, rosio.Odom(t, "local", (x, 0.0, 0.34), rosio.quat_of(0.0),
                                             None, None))
            rec.on_scan(t + late, rosio.Cloud(t, "local", scan))
            rec.on_cmd(t + late + 0.01, rosio.Velocity(t, *cmd))
            if i % 10 == 0:
                rec.on_goal(t + late, rosio.Pose(t, "local", (x + 3.0, 0.0, 0.34), None))
                way = np.array([[x, 0.0], [x + 0.6, route_y], [x + 3.0, route_y]])
                rec.on_way(t + late, rosio.Route(t, "local", way), "route")
                rec.on_obstacles(t + late, scan if known is None else known)
        return rec

    def measure(self, *args, **kw):
        return replay_check.measure(self.record(*args, **kw).arrays())

    def test_a_free_way(self):
        got = self.measure(BESIDE)
        self.assertAlmostEqual(got["path_m"], 10.0)
        self.assertAlmostEqual(got["odometry_late_s"]["max"], 0.05, 3)
        self.assertAlmostEqual(got["odometry_age_at_command_s"]["max"], 0.06, 3)
        self.assertEqual(got["walking"], 1.0)
        self.assertEqual(got["route"]["through_an_obstacle"], 0.0)
        self.assertEqual(got["route"]["nearer_than_robot_radius"], 0.0)
        self.assertEqual(got["the_way_it_went"]["planner_has_it_blocked"], 0.0)
        self.assertEqual(got["goals_in_an_obstacle"], 0.0)

    def test_a_route_through_the_wall(self):
        got = self.measure(BESIDE, route_y=1.0)
        # Not the first one, planned on a single scan
        self.assertGreater(got["route"]["through_an_obstacle"], 0.9)

    def test_an_obstacle_that_is_not_there(self):
        """The planner has the way blocked where the robot then went, and the
        scans show nothing."""
        got = self.measure(BESIDE, known=line(5.0, -1.0, 5.0, 1.0))["the_way_it_went"]
        self.assertGreater(got["planner_has_it_blocked"], 0.2)
        self.assertEqual(got["blocked_and_scans_show_nothing"], got["planner_has_it_blocked"])

    def test_the_floor_and_the_ceiling_are_not_in_the_way(self):
        for z in (0.05, 1.8):
            got = self.measure(line(5.0, -1.0, 5.0, 1.0, z))
            self.assertEqual(got["route"]["through_an_obstacle"], 0.0)

    def test_standing(self):
        got = self.measure(BESIDE, cmd=(0.0, 0.0, 0.0))
        self.assertEqual(got["standing"], 1.0)
        self.assertGreater(got["longest_stand_s"], 9.0)

    def test_a_path_in_the_vehicle_frame(self):
        rec = replay_check.Record()
        rec.on_odom(1.0, rosio.Odom(1.0, "local", (2.0, 1.0, 0.3), rosio.quat_of(np.pi / 2),
                                    None, None))
        rec.on_way(1.0, rosio.Route(1.0, "vehicle", np.array([[0.0, 0.0], [1.0, 0.0]])), "path")
        np.testing.assert_allclose(rec.ways[0][2], [[2.0, 1.0], [2.0, 2.0]], atol=1e-6)

    def test_no_route(self):
        rec = replay_check.Record()
        rec.on_odom(1.0, rosio.Odom(1.0, "local", (2.0, 1.0, 0.3), rosio.quat_of(0.0), None, None))
        rec.on_way(1.0, rosio.Route(1.0, "local", np.zeros((0, 3))), "route")
        self.assertEqual(rec.ways[0][2].shape, (0, 2))

    def test_after_the_odometry(self):
        rec = self.record(BESIDE)
        for t, speed in ((110.2, 0.5), (110.4, 0.5), (110.6, 0.0), (111.0, 0.0)):
            rec.on_cmd(t, rosio.Velocity(t, speed, 0.0, 0.0))
        self.assertAlmostEqual(
            replay_check.measure(rec.arrays())["after_the_odometry"]["last_moving_s"], 0.35, 2)

    def test_nothing_came(self):
        self.assertEqual(replay_check.measure(replay_check.Record().arrays())["commands"], 0)


if __name__ == "__main__":
    unittest.main()
