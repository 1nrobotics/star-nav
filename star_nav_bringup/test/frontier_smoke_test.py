#!/usr/bin/env python3
"""End-to-end test of frontier exploration (scripts/frontier_explorer.py).

Triggers exploration and checks that it reaches FINISH without giving up a
frontier, that the explorer's map then covers ~min_coverage of ~area (xmin,
ymin, xmax, ymax: the floor of the place), that the robot ended where it
started and, with ~contacts_topic set, that it never bumped into anything.

~not_counted lists rectangles of ~area that are left out of the coverage
(xmin, ymin, xmax, ymax of each, one after another): the footprints of
furniture in a generated house, whose inside no lidar sees.
"""

import numpy as np

import mission_test
from mission_test import MissionTest

PKG = "star_nav_bringup"


class FrontierSmokeTest(MissionTest):
    EXPLORER = "/frontier_explorer"
    PROBLEMS = ("TIMEOUT", "Max exploration time")
    MISSION_TIMEOUT = 480.0

    def setUp(self):
        self.frontiers = 0
        self.pos = None
        self.track = 0.0
        self.map = None
        super().setUp()

        param = self.bus.param
        self.area = param("area", [-5.4, -5.4, 5.4, 5.4])
        self.not_counted = np.reshape(param("not_counted", []), (-1, 4))
        self.min_coverage = param("min_coverage", 0.95)
        self.home_tolerance = param("home_tolerance", 0.6)
        self.bus.subscribe("grid", "/frontier_explorer/map", self.map_cb, latched=True)

    def odom_cb(self, odom):
        pos = np.array(odom.pos[:2])
        with self.lock:
            if self.pos is not None:
                self.track += float(np.hypot(*(pos - self.pos)))
            self.pos = pos

    def map_cb(self, grid):
        with self.lock:
            self.map = grid

    def log_line(self, text):
        if "has been seen" in text or "reached frontier" in text:
            self.frontiers += 1

    def coverage(self, grid):
        """Fraction of the counted cells of ~area that are free or an obstacle."""
        cells, res = grid.cells, grid.res  # cells: along x, along y
        x = grid.origin[0] + (np.arange(cells.shape[0]) + 0.5) * res
        y = grid.origin[1] + (np.arange(cells.shape[1]) + 0.5) * res
        in_x = (x >= self.area[0]) & (x <= self.area[2])
        in_y = (y >= self.area[1]) & (y <= self.area[3])
        part = cells[np.ix_(in_x, in_y)]
        counted = np.ones(part.shape, bool)
        for x0, y0, x1, y1 in self.not_counted:
            counted[np.ix_((x[in_x] >= x0) & (x[in_x] <= x1),
                           (y[in_y] >= y0) & (y[in_y] <= y1))] = False
        return float((part[counted] >= 0).mean()), float((part == 0).sum()) * res * res

    def test_frontier_exploration(self):
        self.wait_for_explorer()
        # Where it starts, taken before the trigger: a quadrotor is most of a
        # metre away by the time EXEC_FRONTIER is seen below.
        with self.lock:
            home = self.pos.copy()

        self.trigger("EXEC_FRONTIER")
        with self.lock:
            self.track = 0.0
        start = self.bus.now()

        self.wait_for_finish()
        took = self.bus.now() - start

        with self.lock:
            frontiers = self.frontiers
            problems = list(self.problems)
            contacts = self.contacts
            last_map = self.map
            off_home = float(np.hypot(*(self.pos - home)))
            track = self.track
        self.assertIsNotNone(last_map, "no map from frontier_explorer")
        coverage, free_area = self.coverage(last_map)
        self.bus.log("[frontier_smoke] frontiers=%d coverage=%.3f free=%.1fm2 time=%.0fs track=%.1fm "
                     "home=%.2fm problems=%d contacts=%s"
                     % (frontiers, coverage, free_area, took, track, off_home, len(problems),
                        contacts))
        self.assertEqual(problems, [], "exploration reported: %s" % problems)
        self.assertGreaterEqual(coverage, self.min_coverage, "map does not cover the place")
        self.assertLessEqual(off_home, self.home_tolerance, "did not come back to the start")
        self.check_contacts(contacts)


if __name__ == "__main__":
    mission_test.run(PKG, "frontier_smoke", FrontierSmokeTest)
