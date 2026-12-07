#!/usr/bin/env python3
"""The lite planner's node as it runs, without ROS: on the local bus, with a
robot in a flat world of boxes (sim2d.py).

    python3 -B planner/lite/test/test_node.py
"""

import math
import os
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)

import sim2d  # noqa: E402
from star_nav_lite import rosio  # noqa: E402
from star_nav_lite.navigator import DEFAULTS  # noqa: E402
from star_nav_lite.node import NODE_DEFAULTS, LiteNav, load_profile, settings  # noqa: E402
from star_nav_lite.rosio.local import Hub  # noqa: E402

# A room of 12 m by 8 m
ROOM = [(-3.0, -4.2, 9.0, -4.0, 1.0), (-3.0, 4.0, 9.0, 4.2, 1.0),
        (-3.2, -4.2, -3.0, 4.2, 1.0), (9.0, -4.2, 9.2, 4.2, 1.0)]


class Run:
    """The node, a robot and what a test sees of them."""

    def __init__(self, boxes, pose=(0.0, 0.0, 0.0), robot=True, slowest=0.0, **params):
        self.hub = Hub()
        self.world = sim2d.World(ROOM + list(boxes), pose, slowest=slowest)
        self.robot = sim2d.Robot(self.hub.bus("robot"), self.world) if robot else None
        self.node = LiteNav(self.hub.bus("lite_nav", **params))
        self.bus = self.hub.bus("test")
        self.states, self.routes, self.cmds, self.maps, self.blocked = [], [], [], [], []
        self.bus.subscribe("string", "/lite_nav/state", self.states.append)
        self.bus.subscribe("path", "route", self.routes.append)
        self.bus.subscribe("velocity", "cmd_vel", self.cmds.append)
        self.bus.subscribe("grid", "/lite_nav/map", self.maps.append)
        self.bus.subscribe("bool", "manual_blocked", self.blocked.append)
        self.send_goal = self.bus.advertise("pose", "goal")
        self.send_manual = self.bus.advertise("velocity", "cmd_manual")
        self.hub.run(1.0)

    def goal(self, x, y):
        self.send_goal(rosio.Pose(self.hub.t, "world", (x, y, 0.0), (1.0, 0.0, 0.0, 0.0)))

    def run(self, seconds):
        self.hub.run(seconds)

    def left(self, x, y):
        return math.hypot(x - self.world.pose[0], y - self.world.pose[1])

    def clearance(self):
        """The nearest the robot's centre came to a box (m)."""
        path = np.array(self.robot.path)
        best = math.inf
        for x0, y0, x1, y1, _ in self.world.boxes:
            dx = np.maximum(np.maximum(x0 - path[:, 0], path[:, 0] - x1), 0.0)
            dy = np.maximum(np.maximum(y0 - path[:, 1], path[:, 1] - y1), 0.0)
            best = min(best, float(np.hypot(dx, dy).min()))
        return best


class NodeTest(unittest.TestCase):

    def test_it_walks_round_walls_to_the_goal(self):
        run = Run([(2.0, -4.0, 2.3, 1.0, 1.0), (5.0, -1.0, 5.3, 4.0, 1.0)])
        run.goal(7.5, 0.0)
        run.run(60.0)
        self.assertEqual(run.states[-1], "arrived")
        self.assertLess(run.left(7.5, 0.0), DEFAULTS["goal_tolerance"])
        # Not a straight line: round the first wall's end and under the second
        ys = np.array(run.robot.path)[:, 1]
        self.assertGreater(ys.max(), 1.2)
        self.assertLess(ys.min(), -1.2)
        self.assertFalse(run.world.touched)
        # It stands still at the goal
        self.assertEqual(run.cmds[-1][1:], (0.0, 0.0, 0.0))
        self.assertTrue(run.routes and run.maps)

    def test_where_there_is_room_it_keeps_its_clearance(self):
        run = Run([(2.0, -4.0, 2.3, 1.0, 1.0)])
        run.goal(5.0, -1.0)
        run.run(60.0)
        self.assertEqual(run.states[-1], "arrived")
        self.assertFalse(run.world.touched)
        self.assertGreater(run.clearance(), DEFAULTS["clearance"] - 0.15)

    def test_a_goal_behind_it_it_turns_to_first(self):
        run = Run([])
        run.goal(-2.0, 0.0)
        run.run(30.0)
        self.assertEqual(run.states[-3:], ["turning", "moving", "arrived"])
        # While it turned it stayed where it was
        turned = [c for c in run.cmds if c.forward == 0.0 and c.turn != 0.0]
        self.assertGreater(len(turned), 20)

    def test_a_goal_it_cannot_reach(self):
        # A closed room around the goal
        closed = [(4.0, -1.5, 4.2, 1.5, 1.0), (7.0, -1.5, 7.2, 1.5, 1.0),
                  (4.0, -1.5, 7.2, -1.3, 1.0), (4.0, 1.3, 7.2, 1.5, 1.0)]
        run = Run(closed)
        run.goal(5.5, 0.0)
        run.run(60.0)
        self.assertEqual(run.states[-1], "unreachable")
        self.assertFalse(run.world.touched)
        # It went as near as it gets (the room's wall is 1.5 m from the
        # goal), and stands still there
        self.assertLess(run.left(5.5, 0.0), 1.5 + DEFAULTS["robot_radius"] + 0.4)
        self.assertEqual(run.states.count("unreachable"), 1)
        self.assertTrue(all(c[1:] == (0.0, 0.0, 0.0) for c in run.cmds[-100:]))

    def test_at_a_goal_it_cannot_reach_it_stops_once(self):
        # The room's wall is between the robot and each goal, and the robot
        # comes to it at an angle, with a box longer than robot_radius: what
        # stops it is the wall ahead, short of the route's end. It stays
        # stopped, and does not start again and again to creep nearer
        lite3 = dict(robot_length=0.61, robot_width=0.39, robot_radius=0.25, max_vel=0.6)
        for goal in ((0.0, 6.0), (4.0, 6.0), (3.0, 5.0)):
            run = Run([], **lite3)
            run.goal(*goal)
            run.run(40.0)
            first = run.states.index("unreachable")
            self.assertEqual(run.states[first:], ["unreachable"], goal)
            self.assertTrue(all(c[1:] == (0.0, 0.0, 0.0) for c in run.cmds[-100:]), goal)
            self.assertFalse(run.world.touched)

    def test_a_robot_that_does_not_walk_slowly_still_comes_to_a_near_goal(self):
        # As the Lite3's walking policy: it stands still on 0.2 m/s or less
        for x, y in ((0.3, 0.0), (0.0, 0.3), (-0.25, 0.0), (1.5, 0.0)):
            with self.subTest(goal=(x, y)):
                run = Run([], slowest=0.2, min_vel=0.25)
                run.goal(x, y)
                run.run(20.0)
                self.assertEqual(run.states[-1], "arrived")
                self.assertLess(run.left(x, y), DEFAULTS["goal_tolerance"])
                # No command to walk that the robot would not follow
                walks = [math.hypot(c[1], c[2]) for c in run.cmds if c[1] or c[2]]
                self.assertGreater(min(walks), 0.2)

    def test_an_obstacle_that_appears_on_its_route(self):
        run = Run([])
        run.goal(7.0, 0.0)
        run.run(4.0)
        self.assertEqual(run.states[-1], "moving")
        x = run.world.pose[0]
        run.world.boxes.append((x + 1.5, -1.0, x + 1.8, 1.0, 1.0))
        run.run(60.0)
        self.assertEqual(run.states[-1], "arrived")
        self.assertFalse(run.world.touched)

    def test_the_robot_is_stopped_when_its_sensors_go_quiet(self):
        run = Run([])
        run.goal(7.0, 0.0)
        run.run(4.0)
        self.assertGreater(run.cmds[-1].forward, 0.3)
        run.robot.sending = False
        run.run(DEFAULTS["odom_timeout"] + 0.2)
        self.assertEqual(run.states[-1], "no_odometry")
        self.assertEqual(run.cmds[-1][1:], (0.0, 0.0, 0.0))
        # And goes on when they are back
        run.robot.sending = True
        run.run(30.0)
        self.assertEqual(run.states[-1], "arrived")

    def test_a_command_is_sent_all_the_time(self):
        # Also with nothing to do: a driver that stops the robot when the
        # commands stop need not tell an idle planner from a dead one
        run = Run([])
        before = len(run.cmds)
        run.run(2.0)
        self.assertGreaterEqual(len(run.cmds) - before, 38)
        self.assertTrue(all(c[1:] == (0.0, 0.0, 0.0) for c in run.cmds))

    def test_a_persons_command_goes_out_at_once_and_holds_the_planner_off(self):
        run = Run([(1.0, -1.0, 1.2, 1.0, 1.0)])
        run.goal(0.0, 3.0)
        run.run(0.3)
        sent = len(run.cmds)
        # Away from the wall ahead: as asked
        run.send_manual(rosio.Velocity(run.hub.t, -0.3, 0.0, 0.1))
        self.assertEqual(len(run.cmds), sent + 1)
        self.assertEqual(run.cmds[-1][1:], (-0.3, 0.0, 0.1))
        self.assertEqual(run.blocked[-1], False)
        run.run(0.3)
        self.assertEqual(run.states[-1], "manual")
        self.assertEqual(len(run.cmds), sent + 1)
        # At the wall, 0.7 m ahead of its centre: the turn only
        for _ in range(40):
            run.send_manual(rosio.Velocity(run.hub.t, 0.5, 0.0, 0.2))
            run.run(0.1)
        self.assertEqual(run.blocked[-1], True)
        self.assertEqual(run.cmds[-1][1:], (0.0, 0.0, 0.2))
        self.assertFalse(run.world.touched)
        self.assertGreater(run.clearance(), 0.3 + 0.1 - 0.05)
        # The planner again after manual_timeout
        run.run(DEFAULTS["manual_timeout"] + 0.2)
        self.assertNotEqual(run.states[-1], "manual")

    def test_scans_in_the_robots_frame(self):
        run = Run([(2.03, -1.0, 2.3, 1.0, 1.0)], pose=(0.0, 0.0, 1.0), robot=False,
                  cloud_frame="body")
        bus = run.hub.bus("lidar")
        x, y, yaw = run.world.pose
        pts = run.world.scan()
        c, s = math.cos(yaw), math.sin(yaw)
        body = np.stack([c * (pts[:, 0] - x) + s * (pts[:, 1] - y),
                         -s * (pts[:, 0] - x) + c * (pts[:, 1] - y), pts[:, 2] - 0.3], 1)
        bus.advertise("odom", "odom")(rosio.Odom(run.hub.t, "world", (x, y, 0.3),
                                                 rosio.quat_of(yaw), (0, 0, 0), (0, 0, 0)))
        bus.advertise("cloud", "cloud")(rosio.Cloud(run.hub.t, "body", body.astype(np.float32)))
        terrain = run.node.nav.map
        self.assertTrue(terrain.obstacles()[terrain.cell((2.05, 0.0))])
        self.assertFalse(terrain.obstacles()[terrain.cell((1.0, 0.0))])
        self.assertFalse(terrain.obstacles()[terrain.cell((0.0, 2.05))])


class SettingsTest(unittest.TestCase):
    example = os.path.join(HERE, "..", "config", "example.yaml")

    def test_the_example_profile_has_every_setting_with_its_default(self):
        self.assertEqual(load_profile(self.example), dict(DEFAULTS, **NODE_DEFAULTS))

    def test_a_parameter_replaces_the_profile_which_replaces_the_default(self):
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
            f.write("max_vel: 0.3\nturn_room: 0.5\n")
        try:
            got = settings(Hub().bus("lite_nav", profile=f.name, turn_room=0.6, cmd_stamped="false"))
        finally:
            os.unlink(f.name)
        self.assertEqual(got["max_vel"], 0.3)
        self.assertEqual(got["turn_room"], 0.6)
        self.assertEqual(got["max_turn"], DEFAULTS["max_turn"])
        self.assertIs(got["cmd_stamped"], False)

    def test_a_profile_with_an_unknown_setting_is_refused(self):
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
            f.write("max_speed: 0.3\n")
        try:
            with self.assertRaises(ValueError) as error:
                load_profile(f.name)
        finally:
            os.unlink(f.name)
        self.assertIn("max_speed", str(error.exception))


if __name__ == "__main__":
    unittest.main()
