#!/usr/bin/env python3
"""The lite planner without ROS: the grid, the height map, the navigator.

    python3 -B planner/lite/test/test_core.py
"""

import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from star_nav_lite.grid import Grid, dilate, find_route, line_free  # noqa: E402
from star_nav_lite.navigator import (DEFAULTS, Navigator, room, step_to_room,  # noqa: E402
                                     way_free)
from star_nav_lite.terrain import TerrainMap  # noqa: E402


def length(cells):
    return float(np.hypot(*np.diff(np.array(cells), axis=0).T).sum())


class GridTest(unittest.TestCase):

    def test_a_cell_and_its_point(self):
        grid = Grid(size=(10.0, 6.0), centre=(1.0, 0.0), resolution=0.1)
        self.assertEqual(grid.shape, (100, 60))
        self.assertEqual(grid.cell((-4.0, -3.0)), (0, 0))
        self.assertEqual(grid.cell((1.04, 0.01)), (50, 30))
        np.testing.assert_allclose(grid.point((50, 30)), (1.05, 0.05))
        # Outside: the nearest cell
        self.assertEqual(grid.cell((100.0, -100.0)), (99, 0))

    def test_dilate_grows_by_a_disc(self):
        mask = np.zeros((11, 11), bool)
        mask[5, 5] = True
        out = dilate(mask, 2.5)
        self.assertTrue(out[5, 7] and out[7, 5] and out[6, 7])
        self.assertFalse(out[7, 7] or out[5, 8])
        self.assertEqual(dilate(mask, 0).sum(), 1)

    def test_line_free(self):
        blocked = np.zeros((20, 20), bool)
        blocked[10, 5:15] = True
        self.assertFalse(line_free(blocked, (5, 10), (15, 10)))
        self.assertTrue(line_free(blocked, (5, 2), (15, 2)))

    def test_a_route_goes_round_a_wall(self):
        blocked = np.zeros((60, 60), bool)
        blocked[30, :50] = True
        costly = np.zeros((60, 60), np.uint8)
        cells, reached = find_route(blocked, costly, (10, 10), (50, 10))
        self.assertTrue(reached)
        self.assertEqual(cells[0], (10, 10))
        self.assertEqual(cells[-1], (50, 10))
        self.assertFalse(any(blocked[c] for c in cells))
        self.assertTrue(any(c[1] >= 50 for c in cells))
        # Every step to a neighbour
        steps = np.abs(np.diff(np.array(cells), axis=0))
        self.assertTrue((steps.max(1) == 1).all())

    def test_a_route_keeps_off_costly_cells_where_there_is_room(self):
        blocked = np.zeros((40, 40), bool)
        costly = np.zeros((40, 40), bool)
        costly[15:25, 5:22] = True  # the straight line crosses it
        cells, reached = find_route(blocked, costly, (5, 20), (35, 20))
        self.assertTrue(reached)
        self.assertFalse(any(costly[c] for c in cells))
        # No way round: through it
        costly[15:25, :] = True
        cells, reached = find_route(blocked, costly, (5, 20), (35, 20))
        self.assertTrue(reached)
        self.assertAlmostEqual(length(cells), 30.0, places=6)

    def test_where_the_goal_cannot_be_reached_the_route_ends_near_it(self):
        blocked = np.zeros((40, 40), bool)
        blocked[20, :] = True
        cells, reached = find_route(blocked, np.zeros((40, 40), bool), (5, 20), (35, 20))
        self.assertFalse(reached)
        self.assertEqual(cells[-1], (19, 20))

    def test_a_route_from_the_grids_edge(self):
        free = np.zeros((20, 20), bool)
        cells, reached = find_route(free, free, (0, 0), (10, 10))
        self.assertTrue(reached)
        cells, reached = find_route(free, free, (19, 19), (10, 10))
        self.assertTrue(reached)


def floor(x0, x1, y0, y1, z=0.0, step=0.05):
    x, y = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step), indexing="ij")
    zs = z(x, y) if callable(z) else np.full(x.shape, z)
    return np.stack([x.ravel(), y.ravel(), np.asarray(zs, float).ravel()], 1)


def wall(x, y0, y1, height, z0=0.0):
    y, z = np.meshgrid(np.arange(y0, y1, 0.05), np.arange(z0, height + 1e-6, 0.05), indexing="ij")
    return np.stack([np.full(y.size, x), y.ravel(), z.ravel()], 1)


class TerrainTest(unittest.TestCase):

    def terrain(self, **kwargs):
        return TerrainMap(size=(10.0, 10.0), **kwargs)

    def test_a_wall_is_an_obstacle_and_the_floor_is_not(self):
        m = self.terrain()
        m.insert(0.0, (0.0, 0.0), np.concatenate([floor(-2, 3, -2, 2), wall(2.02, -1, 1, 1.0)]))
        occ = m.obstacles()
        self.assertTrue(occ[m.cell((2.02, 0.0))])
        self.assertFalse(occ[m.cell((1.0, 0.0))])
        self.assertEqual(int(occ.sum()), 20)
        self.assertTrue(m.observed()[m.cell((1.0, 0.0))])
        self.assertFalse(m.observed()[m.cell((4.0, 4.0))])

    def test_a_ramp_and_a_low_step_are_not_obstacles(self):
        m = self.terrain()
        # 12 degrees up from x = 0, then steps of 7 cm down every 0.3 m
        slope = math.tan(math.radians(12.0))
        m.insert(0.0, (0.0, 0.0), np.concatenate([
            floor(-2, 0, -1, 1), floor(0, 1, -1, 1, lambda x, y: slope * x),
            floor(1.0, 1.3, -1, 1, 0.14), floor(1.3, 1.6, -1, 1, 0.07),
            floor(1.6, 3.0, -1, 1, 0.0)]))
        self.assertFalse(m.obstacles().any())

    def test_a_high_step_is_an_obstacle(self):
        m = self.terrain()
        m.insert(0.0, (0.0, 0.0), np.concatenate([floor(-2, 1, -1, 1), floor(1, 2, -1, 1, 0.2)]))
        occ = m.obstacles()
        self.assertTrue(occ[m.cell((1.05, 0.0))])
        self.assertFalse(occ[m.cell((0.5, 0.0))])
        # On top of it the robot could walk
        self.assertFalse(occ[m.cell((1.5, 0.0))])

    def test_what_is_above_the_robot_is_not_an_obstacle(self):
        m = self.terrain(robot_height=0.55)
        # A table top at 0.75 m over the floor, and one of its legs
        m.insert(0.0, (0.0, 0.0), np.concatenate([
            floor(-2, 3, -2, 2), floor(1, 2, -0.5, 0.5, 0.75),
            wall(1.02, -0.5, -0.45, 0.75)]))
        occ = m.obstacles()
        self.assertFalse(occ[m.cell((1.5, 0.0))])
        self.assertTrue(occ[m.cell((1.02, -0.48))])

    def test_what_is_seen_overhead_before_the_floor_under_it_is_not_an_obstacle(self):
        # A door's lintel in one scan, the floor under it in a later one
        m = self.terrain(robot_height=0.55)
        m.insert(0.0, (0.0, 0.0), floor(1, 2, -0.5, 0.5, 2.0))
        self.assertFalse(m.obstacles().any())
        for i in range(3):
            m.insert(0.1 * (i + 1), (0.0, 0.0), floor(-2, 3, -2, 2))
        self.assertFalse(m.obstacles().any())
        # And the other way round, and both at once
        m = self.terrain(robot_height=0.55)
        m.insert(0.0, (0.0, 0.0), floor(-2, 3, -2, 2))
        m.insert(0.1, (0.0, 0.0), floor(1, 2, -0.5, 0.5, 2.0))
        self.assertFalse(m.obstacles().any())

    def test_a_wall_whose_foot_is_seen_later_stays_an_obstacle(self):
        m = self.terrain(robot_height=0.55)
        m.insert(0.0, (0.0, 0.0), wall(2.02, -1, 1, 1.0, z0=0.25))
        m.insert(0.1, (0.0, 0.0), floor(-2, 3, -2, 2))
        occ = m.obstacles()
        self.assertTrue(occ[m.cell((2.02, 0.0))])
        self.assertFalse(occ[m.cell((1.0, 0.0))])

    def test_returns_far_from_the_robot_are_left_out(self):
        m = self.terrain(max_range=3.0)
        m.insert(0.0, (0.0, 0.0), np.concatenate([wall(2.02, -1, 1, 1.0), wall(4.02, -1, 1, 1.0)]))
        self.assertTrue(m.observed()[m.cell((2.02, 0.0))])
        self.assertFalse(m.observed()[m.cell((4.02, 0.0))])

    def test_an_obstacle_not_seen_again_is_forgotten_when_asked_to(self):
        ground = floor(-2, 4, -2, 2)
        for forget, still in ((0.0, True), (2.0, False)):
            m = self.terrain(forget=forget)
            m.insert(0.0, (0.0, 0.0), np.concatenate([ground, wall(2.52, -1, 1, 1.0)]))
            self.assertTrue(m.obstacles()[m.cell((2.52, 0.0))])
            m.insert(1.0, (0.0, 0.0), ground)
            self.assertTrue(m.obstacles()[m.cell((2.52, 0.0))])
            m.insert(3.0, (0.0, 0.0), ground)
            self.assertEqual(bool(m.obstacles()[m.cell((2.52, 0.0))]), still)

    def test_an_obstacle_near_the_robot_is_not_forgotten(self):
        # The lidar does not see what is right beside the robot
        m = self.terrain(forget=2.0)
        m.insert(0.0, (0.0, 0.0), np.concatenate([floor(-2, 4, -2, 2), wall(1.02, -1, 1, 1.0)]))
        m.insert(5.0, (0.0, 0.0), floor(-2, 4, -2, 2))
        self.assertTrue(m.obstacles()[m.cell((1.02, 0.0))])

    def test_a_window_of_the_obstacles_is_the_same_as_the_whole(self):
        m = self.terrain()
        m.insert(0.0, (0.0, 0.0), np.concatenate([
            floor(-3, 3, -3, 3), wall(2.02, -1, 1, 1.0), floor(-2, -1, -1, 1, 0.3)]))
        whole = m.obstacles()
        for xy, radius in (((0.0, 0.0), 2.5), ((2.0, 0.5), 0.3), ((-4.9, -4.9), 1.0)):
            win = m.window(xy, radius)
            np.testing.assert_array_equal(m.obstacles(win), whole[win])


class WayTest(unittest.TestCase):
    half = np.array([0.3, 0.2])

    def test_the_way_is_free_until_an_obstacle_is_in_the_robots_box(self):
        ahead = np.array([[0.5, 0.0]])
        self.assertFalse(way_free(0.5, 0.0, (0.0, 0.0), 0.0, ahead, self.half))
        self.assertTrue(way_free(0.5, 0.0, (0.0, 0.0), 0.0, np.array([[0.9, 0.0]]), self.half))
        # Beside the way
        self.assertTrue(way_free(0.5, 0.0, (0.0, 0.0), 0.0, np.array([[0.5, 0.3]]), self.half))
        # The robot looks the other way
        self.assertTrue(way_free(0.5, 0.0, (0.0, 0.0), math.pi, ahead, self.half))
        # It walks sideways at it
        self.assertFalse(way_free(0.0, 0.5, (0.0, 0.0), 0.0, np.array([[0.0, 0.4]]), self.half))

    def test_it_can_always_walk_away(self):
        behind = np.array([[-0.25, 0.0]])
        self.assertTrue(way_free(0.5, 0.0, (0.0, 0.0), 0.0, behind, self.half))

    def test_a_step_to_room_leads_away_from_the_obstacle(self):
        points = np.array([[0.3, 0.0]])
        self.assertAlmostEqual(room(points, np.zeros(2)), 0.3)
        forward, sideways = step_to_room(points, np.zeros(2), 0.0, 0.5)
        self.assertLess(forward, -0.25)
        self.assertAlmostEqual(sideways, 0.0, places=6)
        # In the body frame
        forward, sideways = step_to_room(points, np.zeros(2), math.pi / 2, 0.5)
        self.assertAlmostEqual(forward, 0.0, places=6)
        self.assertGreater(sideways, 0.25)

    def test_no_step_between_two_walls(self):
        y = np.arange(-1.0, 1.0, 0.01)
        walls = np.concatenate([np.stack([np.full(y.size, 0.3), y], 1),
                                np.stack([np.full(y.size, -0.3), y], 1)])
        self.assertIsNone(step_to_room(walls, np.zeros(2), 0.0, 0.5))


def scan(*parts):
    return np.concatenate(parts).astype(np.float32)


class NavigatorTest(unittest.TestCase):

    def navigator(self, **settings):
        return Navigator(**dict({"map_size_x": 20.0, "map_size_y": 20.0}, **settings))

    def test_an_unknown_setting_is_refused(self):
        with self.assertRaises(ValueError) as error:
            Navigator(max_speed=1.0)
        self.assertIn("max_speed", str(error.exception))

    def test_it_stops_without_odometry_and_without_scans(self):
        nav = self.navigator()
        self.assertEqual(nav.command(0.0), ((0.0, 0.0, 0.0), "no_odometry"))
        nav.on_odom(0.0, 0.0, 0.0, 0.0)
        self.assertEqual(nav.command(0.1), ((0.0, 0.0, 0.0), "idle"))
        nav.on_goal(3.0, 0.0)
        self.assertEqual(nav.command(0.1), ((0.0, 0.0, 0.0), "no_scan"))
        nav.on_scan(0.1, floor(-2, 4, -2, 2))
        self.assertEqual(nav.command(0.15)[1], "planning")
        self.assertTrue(nav.plan(0.15))
        cmd, state = nav.command(0.2)
        self.assertEqual(state, "moving")
        self.assertGreater(cmd[0], 0.0)
        # Odometry stops coming
        self.assertEqual(nav.command(0.2 + DEFAULTS["odom_timeout"] + 0.1),
                         ((0.0, 0.0, 0.0), "no_odometry"))
        nav.on_odom(2.0, 0.1, 0.0, 0.0)
        self.assertEqual(nav.command(2.0), ((0.0, 0.0, 0.0), "no_scan"))

    def test_a_ceiling_is_no_obstacle_where_the_floor_was_not_seen(self):
        # A lidar that sees little of the floor and all of a ceiling with
        # beams 0.2 m deep; a wall stays one
        x, y = np.meshgrid(np.arange(-4.0, 6.0, 0.05), np.arange(-2.0, 2.0, 0.05))
        beams = np.where(np.floor(x) % 2 == 0, 2.6, 2.4)
        ceiling = np.stack([x.ravel(), y.ravel(), beams.ravel()], 1)
        seen = scan(floor(3, 4, -2, 2), ceiling, wall(5.02, -2, 2, 2.4))
        nav = self.navigator()
        nav.on_odom(0.0, 0.0, 0.0, 0.0, 0.34)
        nav.on_scan(0.0, seen)
        occ = nav.map.obstacles()
        self.assertTrue(occ[nav.map.cell((5.02, 0.0))])
        self.assertFalse(occ[:nav.map.cell((4.8, 0.0))[0]].any())
        # On a platform the ceiling is as far above the floor as the odometry says
        nav = self.navigator()
        nav.on_odom(0.0, 0.0, 0.0, 0.0, 1.34)
        nav.on_scan(0.0, seen + np.array([0.0, 0.0, 1.0], np.float32))
        self.assertTrue((nav.map.obstacles() == occ).all())

    def test_a_new_goal_does_not_stop_it(self):
        nav = self.navigator()
        nav.on_odom(0.0, 0.05, 0.05, 0.0)
        nav.on_scan(0.0, floor(-4, 6, -2, 2))
        nav.on_goal(3.05, 0.05)
        self.assertEqual(nav.command(0.0), ((0.0, 0.0, 0.0), "planning"))
        nav.plan(0.0)
        self.assertEqual(nav.command(0.05)[1], "moving")
        # A goal further on: it walks on until its route is there
        nav.on_goal(3.25, 0.05)
        cmd, state = nav.command(0.1)
        self.assertEqual(state, "moving")
        self.assertGreater(cmd[0], 0.0)
        self.assertTrue(nav.plan(0.1))
        np.testing.assert_allclose(nav.route[-1], (3.25, 0.05))
        # At the last goal's route's end it has not arrived at the new one
        nav.on_odom(0.2, 3.2, 0.05, 0.0)
        self.assertEqual(nav.command(0.2)[1], "arrived")
        nav.on_goal(5.05, 0.05)
        self.assertEqual(nav.command(0.25), ((0.0, 0.0, 0.0), "planning"))
        nav.plan(0.25)
        self.assertEqual(nav.command(0.3)[1], "moving")
        # No goal any more: it stops at once
        nav.on_goal(None, None)
        self.assertEqual(nav.command(0.35), ((0.0, 0.0, 0.0), "idle"))

    def test_it_speeds_up_no_faster_than_max_acc(self):
        nav = self.navigator(max_vel=0.6, max_acc=1.0)
        nav.on_odom(0.0, 0.05, 0.05, 0.0)
        nav.on_scan(0.0, floor(-2, 6, -2, 2))
        nav.on_goal(5.05, 0.05)
        nav.plan(0.0)
        speeds = []
        for i in range(20):
            now = 0.05 * i
            nav.on_odom(now, 0.05, 0.05, 0.0)
            nav.on_scan(now, floor(-2, 6, -2, 2))
            speeds.append(nav.command(now)[0][0])
        self.assertLessEqual(max(np.diff(speeds)), 1.0 * 0.05 + 1e-9)
        self.assertAlmostEqual(speeds[-1], 0.6)

    def test_it_turns_on_the_spot_towards_a_goal_behind_it(self):
        nav = self.navigator()
        nav.on_odom(0.0, 0.0, 0.0, 0.0)
        nav.on_scan(0.0, floor(-4, 4, -2, 2))
        nav.on_goal(-3.0, 0.0)
        nav.plan(0.0)
        cmd, state = nav.command(0.0)
        self.assertEqual(state, "turning")
        self.assertEqual(cmd[:2], (0.0, 0.0))
        self.assertAlmostEqual(abs(cmd[2]), DEFAULTS["max_turn"])
        # Still turning at 0.4 rad off, walking at 0.1
        nav.on_odom(0.1, 0.0, 0.0, math.pi - 0.4)
        self.assertEqual(nav.command(0.1)[1], "turning")
        nav.on_odom(0.2, 0.0, 0.0, math.pi - 0.1)
        self.assertEqual(nav.command(0.2)[1], "moving")

    def test_before_a_turn_it_steps_to_where_it_has_room(self):
        # A wall 0.35 m to the robot's left; the goal is behind it
        ground = floor(-4, 4, -2, 2)
        x, z = np.meshgrid(np.arange(-2.0, 2.0, 0.05), np.arange(0.0, 1.0, 0.05))
        side = np.stack([x.ravel(), np.full(x.size, 0.36), z.ravel()], 1)
        for turn_room, steps in ((0.0, False), (0.5, True)):
            nav = self.navigator(turn_room=turn_room)
            nav.on_odom(0.0, 0.0, 0.0, 0.0)
            nav.on_scan(0.0, scan(ground, side))
            nav.on_goal(-3.0, -0.5)
            nav.plan(0.0)
            cmd, state = nav.command(0.0)
            self.assertEqual(state, "turning")
            if steps:
                # Away from the wall: to its right, and no turn yet
                self.assertLess(cmd[1], -0.09)
                self.assertEqual(cmd[2], 0.0)
            else:
                self.assertEqual(cmd[:2], (0.0, 0.0))
                self.assertNotEqual(cmd[2], 0.0)

    def test_it_does_not_walk_into_what_is_in_its_way(self):
        nav = self.navigator()
        nav.on_odom(0.0, 0.0, 0.0, 0.0)
        nav.on_scan(0.0, floor(-2, 6, -2, 2))
        nav.on_goal(4.0, 0.0)
        nav.plan(0.0)
        for i in range(20):  # up to its speed
            nav.on_odom(0.05 * i, 0.0, 0.0, 0.0)
            cmd, state = nav.command(0.05 * i)
        self.assertEqual(state, "moving")
        self.assertGreater(cmd[0], 0.4)
        # Something is put down in front of it, less than its stopping time away
        nav.on_scan(1.0, scan(floor(-2, 6, -2, 2), wall(0.52, -0.3, 0.3, 0.5)))
        cmd, state = nav.command(1.0)
        self.assertEqual(state, "blocked")
        self.assertLessEqual(cmd[0], 0.0)
        # The next look at the route leads round it
        self.assertTrue(nav.plan(1.1))
        self.assertGreater(np.abs(nav.route[:, 1]).max(), 0.3)

    def test_a_goal_in_an_obstacle_is_moved_to_the_free_cell_next_to_it(self):
        nav = self.navigator()
        nav.on_odom(0.0, 0.0, 0.0, 0.0)
        nav.on_scan(0.0, scan(floor(-2, 6, -2, 2), wall(3.02, -1, 1, 1.0)))
        nav.on_goal(3.0, 0.0)
        nav.plan(0.0)
        self.assertFalse(nav.reached)
        end = nav.route[-1]
        self.assertLess(abs(end[0] - 3.0), 0.5)
        self.assertFalse(nav.blocked[nav.map.cell(end)])

    def test_the_robots_own_returns_are_not_obstacles(self):
        nav = self.navigator(robot_length=0.6, robot_width=0.4)
        nav.on_odom(0.0, 1.0, 1.0, math.pi / 2)
        # A leg, 0.25 m ahead of the centre (the robot looks along y)
        leg = np.array([[1.0, 1.25, z] for z in np.arange(0.0, 0.3, 0.05)])
        nav.on_scan(0.0, scan(floor(-1, 3, -1, 3), leg))
        self.assertFalse(nav.map.obstacles().any())

    def test_a_persons_command_takes_the_planners_place(self):
        nav = self.navigator()
        nav.on_odom(0.0, 0.0, 0.0, 0.0)
        nav.on_scan(0.0, scan(floor(-2, 6, -2, 2), wall(0.55, -0.5, 0.5, 0.5)))
        nav.on_goal(0.0, 3.0)
        nav.plan(0.0)
        # Forward is at the wall: only the turn is sent
        self.assertEqual(nav.on_manual(1.0, 0.4, 0.0, 0.3), ((0.0, 0.0, 0.3), True))
        self.assertEqual(nav.command(1.1), (None, "manual"))
        # Backwards is free
        self.assertEqual(nav.on_manual(1.2, -0.4, 0.0, 0.0), ((-0.4, 0.0, 0.0), False))
        # The planner again when the person's commands stop
        nav.on_odom(2.0, 0.0, 0.0, 0.0)
        nav.on_scan(2.0, floor(-2, 6, -2, 2))
        self.assertNotEqual(nav.command(2.0)[1], "manual")

    def test_the_map_for_a_person_to_look_at(self):
        nav = self.navigator()
        nav.on_odom(0.0, 0.0, 0.0, 0.0)
        nav.on_scan(0.0, scan(floor(-2, 4, -2, 2), wall(3.02, -1, 1, 1.0)))
        grid = nav.grid()
        self.assertEqual(grid.dtype, np.int8)
        self.assertEqual(grid[nav.map.cell((3.02, 0.0))], 100)
        self.assertEqual(grid[nav.map.cell((1.0, 0.0))], 0)
        self.assertEqual(grid[nav.map.cell((-8.0, 8.0))], -1)


if __name__ == "__main__":
    unittest.main()
