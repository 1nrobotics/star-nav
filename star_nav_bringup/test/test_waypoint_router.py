#!/usr/bin/env python3
"""Tests of the grid of scripts/planners/cmu/cmu_waypoint_router.py, without a ROS master:

    python3 -B star_nav_bringup/test/test_waypoint_router.py

A terrain map is two sets of points on the ground: all of them (what the
lidar sees now, floor and obstacles) and the obstacles among them.
"""

import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts",
                                "planners", "cmu"))
import cmu_waypoint_router  # noqa: E402


def wall(x, y0, y1):
    """Points every 5 cm along a wall parallel to y."""
    ys = np.arange(y0, y1 + 1e-9, 0.05)
    return np.stack([np.full_like(ys, x), ys], 1)


def floor(x0, x1, y0, y1):
    """Points every 5 cm over a rectangle of floor."""
    xs, ys = np.meshgrid(np.arange(x0, x1 + 1e-9, 0.05), np.arange(y0, y1 + 1e-9, 0.05))
    return np.stack([xs.ravel(), ys.ravel()], 1)


class RouterTest(unittest.TestCase):

    def router(self):
        return cmu_waypoint_router.Router(size_x=20.0, size_y=20.0, floor_maps=5, obstacle_maps=10)

    def cells(self, router, points):
        return router.occ[router.cells(points)]

    def seen(self, router, robot, keep=True):
        """The robot saw a wall at x = 1; from ``robot`` it sees the floor west
        of x = 0.5 only (something hides the rest)."""
        w = wall(1.0, -2.0, 2.0)
        router.update(w, (0.0, 0.0), np.vstack([w, floor(-2.0, 0.9, -2.0, 2.0)]) if keep else None)
        self.assertTrue(self.cells(router, w).all())
        router.update(np.zeros((0, 2)), robot, floor(-2.0, 0.5, -2.0, 2.0) if keep else None)
        return w

    def test_a_wall_the_map_does_not_cover_stays(self):
        router = self.router()
        w = self.seen(router, (-0.5, 0.0))
        self.assertTrue(self.cells(router, w).all())

    def test_without_the_seen_points_every_near_cell_is_cleared(self):
        """The rule before (keep_unseen false): the wall is forgotten."""
        router = self.router()
        w = self.seen(router, (-0.5, 0.0), keep=False)
        self.assertFalse(self.cells(router, w).any())

    def test_floor_where_an_obstacle_was_clears_it(self):
        router = self.router()
        box = floor(1.0, 1.2, 0.0, 0.2)
        router.update(box, (0.0, 0.0), box)
        self.assertTrue(self.cells(router, box).all())
        router.update(np.zeros((0, 2)), (0.0, 0.0), floor(0.0, 2.0, -1.0, 1.0))
        self.assertFalse(router.occ.any())

    def test_an_obstacle_point_in_a_cell_with_floor_points_counts(self):
        router = self.router()
        w = wall(1.0, -1.0, 1.0)
        router.update(w, (0.0, 0.0), np.vstack([w, floor(0.0, 2.0, -1.0, 1.0)]))
        self.assertTrue(self.cells(router, w).all())

    def test_a_few_maps_do_not_make_floor_an_obstacle(self):
        """The terrain map has points that are floor from one place and an
        obstacle from the next: a cell that was floor needs floor_maps + 1
        maps in a row."""
        router = self.router()
        cell, ground = [[1.05, 0.05]], floor(0.0, 2.0, -1.0, 1.0)
        for _ in range(8):
            router.update(np.zeros((0, 2)), (0.0, 0.0), ground)
        for _ in range(5):
            router.update(cell, (0.0, 0.0), ground)
        self.assertFalse(router.occ.any())
        router.update(cell, (0.0, 0.0), ground)
        self.assertTrue(self.cells(router, cell).all())
        self.assertEqual(router.occ.sum(), 1)

    def test_a_wall_takes_obstacle_maps_floor_maps_to_go(self):
        """One map with floor points in a wall's cells does not open it."""
        router = self.router()
        w, ground = wall(1.0, -1.0, 1.0), floor(0.0, 2.0, -1.0, 1.0)
        for _ in range(30):
            router.update(w, (0.0, 0.0), np.vstack([w, ground]))
        for _ in range(9):
            router.update(np.zeros((0, 2)), (0.0, 0.0), ground)
        self.assertTrue(self.cells(router, w).all())
        router.update(np.zeros((0, 2)), (0.0, 0.0), ground)
        self.assertFalse(router.occ.any())

    def test_with_counts_of_0_and_1_the_last_map_decides(self):
        router = cmu_waypoint_router.Router(size_x=20.0, size_y=20.0, floor_maps=0, obstacle_maps=1)
        cell, ground = [[1.05, 0.05]], floor(0.0, 2.0, -1.0, 1.0)
        for _ in range(8):
            router.update(np.zeros((0, 2)), (0.0, 0.0), ground)
        router.update(cell, (0.0, 0.0), ground)
        self.assertTrue(self.cells(router, cell).all())
        for _ in range(8):
            router.update(cell, (0.0, 0.0), ground)
        router.update(np.zeros((0, 2)), (0.0, 0.0), ground)
        self.assertFalse(router.occ.any())

    def test_a_floor_map_counts_at_any_distance(self):
        """Points that are an obstacle from far away and floor from far away
        are floor when the floor maps are more: no radius in the count."""
        router = self.router()
        w = wall(5.0, -1.0, 1.0)
        for _ in range(3):
            router.update(w, (0.0, 0.0), w)
        for _ in range(2):
            router.update(np.zeros((0, 2)), (0.0, 0.0), floor(4.5, 5.5, -1.0, 1.0))
        self.assertTrue(self.cells(router, w).all())
        router.update(np.zeros((0, 2)), (0.0, 0.0), floor(4.5, 5.5, -1.0, 1.0))
        self.assertFalse(router.occ.any())

    def test_the_rule_before_keeps_what_is_far(self):
        """keep_unseen false: farther than refresh_radius nothing is cleared."""
        router = self.router()
        w = wall(5.0, -1.0, 1.0)
        router.update(w, (4.0, 0.0))
        router.update(np.zeros((0, 2)), (0.0, 0.0))
        self.assertTrue(self.cells(router, w).all())
        router.update(np.zeros((0, 2)), (4.0, 0.0))
        self.assertFalse(router.occ.any())

    def test_points_outside_the_grid_are_left_out(self):
        router = self.router()
        router.update([[50.0, 0.0], [0.0, -50.0]], (0.0, 0.0), [[50.0, 0.0], [-50.0, 3.0]])
        self.assertFalse(router.occ.any())

    def test_a_grid_that_is_not_round_the_origin(self):
        router = cmu_waypoint_router.Router(size_x=10.0, size_y=10.0, center_x=20.0,
                                            center_y=-3.0)
        self.assertEqual(len(router.cells(np.array([[20.0, -3.0], [15.1, 1.9]]))[0]), 2)
        self.assertEqual(len(router.cells(np.array([[0.0, 0.0]]))[0]), 0)
        way_point, route = router.plan((18.0, -3.0), (22.0, -3.0))
        self.assertIsNotNone(route)
        self.assertGreater(way_point[0], 20.0)

    def test_the_route_goes_round_a_remembered_wall(self):
        """A long wall between the robot and the goal, seen once and then
        hidden: the route goes round its end, and went through it before."""
        for keep in (True, False):
            router = self.router()
            w = wall(1.0, -6.0, 2.0)
            router.update(w, (0.0, 0.0), np.vstack([w, floor(-2.0, 0.9, -6.0, 3.0)]) if keep else None)
            router.update(np.zeros((0, 2)), (-0.5, 0.0), floor(-2.0, 0.5, -3.0, 3.0) if keep else None)
            way_point, route = router.plan((-0.5, 0.0), (3.0, 0.0))
            self.assertIsNotNone(route)
            crossing = [p for p in route if abs(p[0] - 1.0) < 0.1]
            if keep:
                self.assertTrue(all(p[1] > 2.0 for p in crossing))
                self.assertLess(way_point[0], 1.0)
            else:
                self.assertTrue(all(abs(p[1]) < 0.3 for p in crossing))


if __name__ == "__main__":
    unittest.main()
