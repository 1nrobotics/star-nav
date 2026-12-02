#!/usr/bin/env python3
"""Unit tests of the console without ROS and without a robot:

  python3 -B star_nav_console/test/test_console.py

The rules of console_core (one source of commands, the route, manual control
of each kind of robot, the hold), the map, the camera's images, the gRPC
service with a client of its own, gRPC-Web over HTTP as the page speaks it, and the page's protobuf
reader against Python's (with Node, when there is one).
"""

import http.client
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(PACKAGE, "scripts"))
import console_core  # noqa: E402
from console_camera import Camera, to_rgb  # noqa: E402
from console_core import Console  # noqa: E402
from console_map import Seen  # noqa: E402

try:
    import console_rpc
    import console_web
    PB = console_rpc.load_proto(os.path.join(PACKAGE, "proto", "console.proto"))
    NO_GRPC = None
except ImportError as error:  # python3-grpcio, python3-grpc-tools
    PB = None
    NO_GRPC = "no gRPC for Python (%s)" % error

try:
    import cv2
    NO_CV2 = None
except ImportError as error:  # python3-opencv
    NO_CV2 = "no OpenCV for Python (%s)" % error


def picture(width=64, height=48):
    """Red on the left, green on the right, blue below: red, green, blue
    (height, width, 3)."""
    rgb = np.zeros((height, width, 3), np.uint8)
    rgb[:, :width // 2, 0] = 200
    rgb[:, width // 2:, 1] = 200
    rgb[height // 2:, :, 2] = 200
    return rgb


class Out:
    """What the console sent, in order."""

    def __init__(self):
        self.sent = []

    def goal(self, x, y, z):
        self.sent.append(("goal", round(x, 3), round(y, 3), round(z, 3)))

    def trigger(self):
        self.sent.append(("trigger",))

    def finish(self):
        self.sent.append(("finish",))

    def manual(self, forward, sideways, turn):
        self.sent.append(("manual", forward, sideways, turn))

    def take(self, kind=None):
        sent, self.sent = self.sent, []
        return [s for s in sent if kind is None or s[0] == kind]


class Rig:
    """A console with a clock the test moves, and a robot that reports its
    odometry and its mission's state as long as the test lets it."""

    def __init__(self, robot_type="legged", **options):
        self.t = 100.0
        self.out = Out()
        self.console = Console(self.out, lambda: self.t, lambda: self.t, **options)
        self.console.robot_type = robot_type
        self.console.altitude = 1.0 if robot_type == "aerial" else 0.3
        self.pose = [0.0, 0.0, self.console.altitude, 0.0]
        self.velocity = (0.0, 0.0)
        self.mission = None
        self.odom = True
        self.report()

    def report(self):
        if self.odom:
            self.console.on_odom(*self.pose, math.hypot(*self.velocity), 0.0, 0.0)
        if self.mission is not None:
            self.console.on_mission_state(self.mission)

    def run(self, seconds):
        for _ in range(int(round(seconds / 0.05))):
            self.t += 0.05
            self.pose[0] += self.velocity[0] * 0.05
            self.pose[1] += self.velocity[1] * 0.05
            self.report()
            self.console.tick()

    def status(self):
        return self.console.state()["route"]["status"]


class RouteTest(unittest.TestCase):

    def test_goes_point_by_point(self):
        rig = Rig()
        self.assertEqual(rig.console.send_waypoints([(2.0, 0.0, 0.0), (2.0, 2.0, 0.0)]),
                         (True, "2 waypoints"))
        self.assertEqual(rig.status(), console_core.PENDING)
        rig.run(0.5)
        # z = 0: the height the robot travels at
        self.assertEqual(rig.out.take("goal"), [("goal", 2.0, 0.0, 0.3)])
        self.assertEqual(rig.status(), console_core.RUNNING)
        rig.pose[:2] = [1.8, 0.1]
        rig.run(0.1)
        self.assertEqual(rig.out.take("goal"), [("goal", 2.0, 2.0, 0.3)])
        self.assertEqual(rig.console.state()["route"]["reached"], 1)
        rig.pose[:2] = [2.0, 1.9]
        rig.run(0.1)
        self.assertEqual(rig.status(), console_core.DONE)
        self.assertEqual(rig.console.state()["route"]["reached"], 2)
        self.assertEqual(rig.out.take("goal"), [])

    def test_a_waypoint_not_reached_in_time_ends_it(self):
        rig = Rig(waypoint_timeout=5.0)
        rig.console.send_waypoints([(9.0, 0.0, 0.0), (9.0, 9.0, 0.0)])
        rig.run(4.0)
        self.assertEqual(rig.status(), console_core.RUNNING)
        rig.out.take()
        rig.run(3.0)
        route = rig.console.state()["route"]
        self.assertEqual(route["status"], console_core.FAILED)
        self.assertIn("waypoint 1", route["note"])
        # ... and the robot is held where it is
        self.assertEqual(rig.out.take("goal"), [("goal", 0.0, 0.0, 0.3)])

    def test_the_quadrotor_arrives_at_the_height_too(self):
        rig = Rig("aerial")
        rig.console.arrive = 0.5
        rig.console.send_waypoints([(2.0, 0.0, 2.0)])
        rig.run(0.1)
        # 1 mm a metre further (2.24 m): not at the round distance
        self.assertEqual(rig.out.take("goal"), [("goal", 2.002, 0.0, 2.001)])
        rig.pose[:3] = [2.0, 0.0, 1.0]
        rig.run(0.1)
        self.assertEqual(rig.status(), console_core.RUNNING)
        rig.pose[2] = 1.8
        rig.run(0.1)
        self.assertEqual(rig.status(), console_core.DONE)

    def test_a_waypoint_the_quadrotor_does_not_leave_its_place_for_is_sent_again(self):
        rig = Rig("aerial")
        rig.console.send_waypoints([(0.0, 3.0, 1.0)])
        rig.run(1.9)
        self.assertEqual(rig.out.take(), [("goal", 0.0, 3.003, 1.0)])
        rig.run(0.3)
        self.assertEqual(rig.out.take(), [("goal", 0.0, 3.023, 1.0)])  # 2 cm further
        rig.velocity = (0.0, 1.0)
        rig.run(2.5)
        self.assertEqual(rig.out.take(), [])
        self.assertEqual(rig.status(), console_core.RUNNING)
        # A legged robot's planner has no such fault
        rig = Rig()
        rig.console.send_waypoints([(0.0, 3.0, 0.0)])
        rig.run(5.0)
        self.assertEqual(len(rig.out.take()), 1)

    def test_a_new_route_replaces_the_old(self):
        rig = Rig()
        rig.console.send_waypoints([(2.0, 0.0, 0.0)])
        rig.run(0.1)
        rig.console.send_waypoints([(0.0, 3.0, 0.0)])
        rig.out.take()
        rig.run(0.1)
        self.assertEqual(rig.out.take("goal"), [("goal", 0.0, 3.0, 0.3)])
        self.assertEqual(rig.console.state()["route"]["waypoints"], [(0.0, 3.0, 0.3)])

    def test_what_is_refused(self):
        rig = Rig()
        self.assertEqual(rig.console.send_waypoints([]), (False, "no waypoints"))
        self.assertFalse(rig.console.send_waypoints([(0.0, 0.0, 0.0)] * 201)[0])
        self.assertFalse(rig.console.send_waypoints([(float("nan"), 0.0, 0.0)])[0])
        rig.odom = False
        rig.run(1.5)
        self.assertEqual(rig.console.send_waypoints([(1.0, 0.0, 0.0)]), (False, "no odometry"))
        self.assertFalse(rig.console.state()["odom_ok"])
        rig = Rig("")
        self.assertEqual(rig.console.send_waypoints([(1.0, 0.0, 0.0)]),
                         (False, "the navigation is not running"))


class MissionTest(unittest.TestCase):

    def test_needs_a_mission_manager(self):
        rig = Rig()
        self.assertEqual(rig.console.start_mission(), (False, "no mission manager is running"))

    def test_is_triggered_until_it_runs(self):
        rig = Rig()
        rig.mission = "WAIT_TRIGGER"
        rig.report()
        self.assertEqual(rig.console.start_mission(), (True, "mission started"))
        rig.run(1.0)
        self.assertIn(len(rig.out.take("trigger")), (4, 5, 6))
        rig.mission = "PLAN_TO_WAYPOINT"
        rig.run(1.0)
        self.assertEqual(rig.out.take(), [])
        self.assertTrue(rig.console.state()["mission_active"])
        self.assertEqual(rig.console.start_mission(), (True, "the mission is running already"))

    def test_ends_a_route(self):
        rig = Rig()
        rig.mission = "WAIT_TRIGGER"
        rig.console.send_waypoints([(2.0, 0.0, 0.0)])
        rig.run(0.2)
        rig.console.start_mission()
        route = rig.console.state()["route"]
        self.assertEqual((route["status"], route["note"]),
                         (console_core.CANCELLED, "the mission was started"))
        rig.out.take()
        rig.run(0.5)
        self.assertEqual(rig.out.take("goal"), [])

    def test_waypoints_wait_for_its_end(self):
        rig = Rig()
        rig.mission = "EXEC_WAYPOINT"
        rig.run(0.1)
        rig.console.send_waypoints([(2.0, 0.0, 0.0)])
        rig.run(1.0)
        sent = rig.out.take()
        self.assertIn(("finish",), sent)
        self.assertEqual([s for s in sent if s[0] == "goal"], [])
        self.assertEqual(rig.status(), console_core.PENDING)
        rig.mission = "WAIT_TRIGGER"
        rig.run(0.2)
        self.assertEqual(rig.out.take(), [("goal", 2.0, 0.0, 0.3)])
        self.assertEqual(rig.status(), console_core.RUNNING)

    def test_a_mission_that_does_not_end_fails_the_route(self):
        rig = Rig()
        rig.mission = "EXEC_WAYPOINT"
        rig.run(0.1)
        rig.console.send_waypoints([(2.0, 0.0, 0.0)])
        rig.run(4.0)
        route = rig.console.state()["route"]
        self.assertEqual((route["status"], route["note"]),
                         (console_core.FAILED, "the mission did not end"))
        self.assertEqual(rig.out.take("goal"), [])

    def test_stop_ends_it_then_holds(self):
        rig = Rig()
        rig.mission = "EXEC_WAYPOINT"
        rig.run(0.1)
        self.assertEqual(rig.console.stop(), (True, "stopped"))
        rig.run(0.5)
        sent = rig.out.take()
        self.assertIn(("finish",), sent)
        # A legged robot is stopped while the mission ends
        self.assertIn(("manual", 0.0, 0.0, 0.0), sent)
        self.assertEqual([s for s in sent if s[0] == "goal"], [])
        rig.mission = "WAIT_TRIGGER"
        rig.run(1.5)
        sent = rig.out.take()
        self.assertEqual([s for s in sent if s[0] == "goal"], [("goal", 0.0, 0.0, 0.3)])
        self.assertNotIn(("finish",), sent)
        rig.run(1.0)
        self.assertEqual(rig.out.take(), [])


class LeggedManualTest(unittest.TestCase):

    def drive(self, rig, seconds, *command):
        """Commands ten times a second, as the page sends them."""
        for _ in range(int(round(seconds / 0.1))):
            self.assertEqual(rig.console.teleop(*command), (True, ""))
            rig.run(0.1)

    def test_the_velocity_goes_to_the_robot(self):
        rig = Rig()
        self.drive(rig, 0.5, 0.3, 0.0, 0.2)
        sent = rig.out.take()
        self.assertEqual(set(sent), {("manual", 0.3, 0.0, 0.2)})
        self.assertEqual(len(sent), 10)
        self.assertTrue(rig.console.state()["manual"])

    def test_no_more_than_the_robot_may(self):
        rig = Rig()
        rig.console.max_speed, rig.console.max_turn = 0.5, 0.8
        self.drive(rig, 0.1, 3.0, 4.0, -9.0)
        kind, forward, sideways, turn = rig.out.take("manual")[-1]
        self.assertAlmostEqual(math.hypot(forward, sideways), 0.5)
        self.assertAlmostEqual(forward / sideways, 0.75)
        self.assertEqual(turn, -0.8)

    def test_it_ends_when_the_commands_do(self):
        rig = Rig()
        self.drive(rig, 0.5, 0.3, 0.0, 0.0)
        rig.out.take()
        rig.pose[0] = 1.0
        rig.run(0.3)
        self.assertTrue(rig.console.state()["manual"])
        rig.run(0.3)
        self.assertFalse(rig.console.state()["manual"])
        # Stopped first, then held where it stands by then
        rig.pose[0] = 1.2
        rig.run(0.5)
        sent = rig.out.take()
        self.assertEqual(sent[-1], ("manual", 0.0, 0.0, 0.0))
        self.assertEqual([s for s in sent if s[0] == "goal"], [])
        rig.run(1.0)
        self.assertEqual(rig.out.take("goal"), [("goal", 1.2, 0.0, 0.3)])
        rig.run(1.0)
        self.assertEqual(rig.out.take(), [])

    def test_a_command_of_nothing_ends_it_at_once(self):
        rig = Rig()
        self.drive(rig, 0.3, 0.3, 0.0, 0.0)
        rig.console.teleop(0.0, 0.0, 0.0)
        self.assertFalse(rig.console.state()["manual"])
        self.assertEqual(rig.out.take()[-1], ("manual", 0.0, 0.0, 0.0))
        # ... and without manual control it does nothing
        rig = Rig()
        self.assertEqual(rig.console.teleop(0.0, 0.0, 0.0), (True, ""))
        rig.run(2.0)
        self.assertEqual(rig.out.take(), [])

    def test_it_takes_the_robot_from_the_route_and_the_mission(self):
        rig = Rig()
        rig.mission = "EXEC_WAYPOINT"
        rig.console.send_waypoints([(2.0, 0.0, 0.0)])
        rig.mission = "WAIT_TRIGGER"
        rig.run(0.2)
        rig.mission = "EXEC_WAYPOINT"  # as if started by another program
        rig.run(0.1)
        rig.out.take()
        self.drive(rig, 0.5, 0.0, 0.0, 0.5)
        route = rig.console.state()["route"]
        self.assertEqual((route["status"], route["note"]),
                         (console_core.CANCELLED, "manual control"))
        sent = rig.out.take()
        self.assertIn(("finish",), sent)
        self.assertIn(("manual", 0.0, 0.0, 0.5), sent)
        self.assertEqual([s for s in sent if s[0] == "goal"], [])

    def test_a_route_takes_the_robot_from_it(self):
        rig = Rig()
        self.drive(rig, 0.3, 0.3, 0.0, 0.0)
        rig.console.send_waypoints([(2.0, 0.0, 0.0)])
        rig.out.take()
        rig.run(1.0)
        # No hold in between: the route's goal alone
        self.assertEqual(rig.out.take(), [("goal", 2.0, 0.0, 0.3)])

    def test_what_is_refused(self):
        rig = Rig()
        self.assertFalse(rig.console.teleop(float("inf"), 0.0, 0.0)[0])
        rig.odom = False
        rig.run(1.5)
        self.assertEqual(rig.console.teleop(0.3, 0.0, 0.0), (False, "no odometry"))
        self.assertEqual(rig.out.take(), [])

    def test_blocked_is_told(self):
        rig = Rig()
        rig.console.on_blocked(True)
        self.assertFalse(rig.console.state()["blocked"])  # not driven by hand
        self.drive(rig, 0.6, 0.3, 0.0, 0.0)
        self.assertFalse(rig.console.state()["blocked"])  # that was 0.6 s ago
        rig.console.on_blocked(True)
        self.assertTrue(rig.console.state()["blocked"])
        rig.console.on_blocked(False)
        self.assertFalse(rig.console.state()["blocked"])


class AerialManualTest(unittest.TestCase):

    def drive(self, rig, seconds, forward, sideways):
        for _ in range(int(round(seconds / 0.1))):
            self.assertEqual(rig.console.teleop(forward, sideways, 0.0), (True, ""))
            rig.run(0.1)

    def test_the_planner_gets_goals_ahead_at_the_same_height(self):
        rig = Rig("aerial")
        rig.velocity = (1.0, 0.0)
        self.drive(rig, 1.2, 1.0, 0.0)
        goals = rig.out.take()
        # One every 0.5 s, 1.5 s ahead at the velocity asked; nothing else
        self.assertEqual([g[0] for g in goals], ["goal"] * 3)
        self.assertEqual(goals[0][2:], (0.0, 1.0))
        self.assertAlmostEqual(goals[0][1], 1.55 * 1.001, delta=0.001)  # 1 mm a metre further
        self.assertIn(round(goals[1][1] - goals[0][1], 2), (0.5, 0.55))
        rig.pose[2] = 1.3  # the planner's own way up and down is not followed
        self.drive(rig, 0.5, 0.0, -1.0)
        goal = rig.out.take("goal")[-1]
        self.assertAlmostEqual(goal[2], -1.5, delta=0.002)
        self.assertEqual(goal[3], 1.0)

    def test_a_goal_is_never_too_near_for_the_planner(self):
        rig = Rig("aerial")
        self.drive(rig, 0.1, 0.05, 0.0)
        self.assertEqual(rig.out.take(), [("goal", 0.3, 0.0, 1.0)])

    def test_a_goal_it_does_not_leave_its_place_for_is_sent_again_further(self):
        rig = Rig("aerial")
        self.drive(rig, 0.7, 1.0, 0.0)
        # ... and sooner: after 0.25 s, not 0.5 s
        goals = rig.out.take()
        self.assertEqual([g[0::2] for g in goals], [("goal", 0.0)] * 3)
        for goal, x in zip(goals, (1.5015, 1.5215, 1.5415)):
            self.assertAlmostEqual(goal[1], x, delta=0.001)
        rig.velocity = (1.0, 0.0)  # it flies
        self.drive(rig, 0.5, 1.0, 0.0)
        self.assertAlmostEqual(rig.out.take()[-1][1] - rig.pose[0], 1.5, places=1)
        rig.velocity = (0.0, 0.0)  # it cannot go on: no further than 10 cm
        self.drive(rig, 3.0, 1.0, 0.0)
        self.assertAlmostEqual(rig.out.take()[-1][1] - rig.pose[0], 1.6, places=2)

    def test_it_does_not_turn_on_command(self):
        rig = Rig("aerial")
        self.assertEqual(rig.console.teleop(0.0, 0.0, 0.5), (True, ""))
        self.assertFalse(rig.console.state()["manual"])

    def test_released_in_flight_it_is_held_ahead(self):
        rig = Rig("aerial")
        rig.velocity = (0.0, 1.0)
        self.drive(rig, 1.0, 0.0, 1.0)
        rig.out.take()
        rig.console.teleop(0.0, 0.0, 0.0)
        rig.run(0.05)
        # 0.3 m and what it flies in 0.5 s: 0.8 m ahead on its way
        (kind, x, y, z), = rig.out.take()
        self.assertEqual((kind, x, z), ("goal", 0.0, 1.0))
        self.assertAlmostEqual(y - rig.pose[1], 0.8, places=2)
        rig.run(1.0)
        self.assertEqual(rig.out.take(), [])

    def test_hovering_at_its_goal_it_is_left_alone(self):
        rig = Rig("aerial")
        rig.console.on_goal(0.1, 0.0, 1.0)
        rig.console.stop()
        rig.run(1.0)
        self.assertEqual(rig.out.take(), [])
        rig = Rig("aerial")  # no goal yet
        rig.console.stop()
        rig.run(1.0)
        self.assertEqual(rig.out.take(), [])

    def test_hovering_short_of_its_goal_it_is_held_near(self):
        rig = Rig("aerial")
        rig.console.on_goal(0.0, -5.0, 1.0)
        rig.console.stop()
        rig.run(0.1)
        self.assertEqual(rig.out.take(), [("goal", 0.0, -0.3, 1.0)])


class StateTest(unittest.TestCase):

    def test_before_anything_is_heard(self):
        console = Console(Out(), lambda: 5.0, lambda: 5.0)
        state = console.state()
        self.assertFalse(state["odom_ok"])
        self.assertEqual(state["mission_state"], "")
        self.assertIsNone(state["goal"])
        self.assertIsNone(state["contacts"])
        console.tick()  # nothing to do, nothing to fail on

    def test_what_the_robot_reports(self):
        rig = Rig()
        rig.mission = "FINISH"
        rig.console.on_odom(1.0, 2.0, 0.3, 0.5, 0.4, 0.0, 0.1)
        rig.console.on_goal(3.0, 4.0, 0.3)
        rig.console.on_contacts(7)
        rig.report()
        state = rig.console.state()
        self.assertEqual(state["goal"], (3.0, 4.0, 0.3))
        self.assertEqual(state["contacts"], 7)
        self.assertEqual(state["mission_state"], "FINISH")
        self.assertFalse(state["mission_active"])
        # A mission manager not heard for 2 s is gone
        rig.mission = None
        rig.run(2.5)
        self.assertEqual(rig.console.state()["mission_state"], "")


class MapTest(unittest.TestCase):

    def test_nothing_seen(self):
        self.assertIsNone(Seen().grid())

    def test_cells_between_the_heights(self):
        seen = Seen(min_z=0.3, max_z=2.0, resolution=0.5)
        seen.add([[0.1, 0.1, 1.0], [1.2, 0.1, 1.0], [0.1, -0.6, 1.0],
                  [5.0, 5.0, 0.1], [5.0, 5.0, 2.5], [float("nan"), 0.0, 1.0]])
        grid = seen.grid()
        self.assertEqual((grid["width"], grid["height"]), (3, 3))
        self.assertEqual((grid["origin_x"], grid["origin_y"]), (0.0, -1.0))
        # Row by row along y from the origin, x along a row
        cells = np.frombuffer(grid["cells"], np.uint8).reshape(3, 3)
        self.assertEqual(cells.tolist(), [[1, 0, 0], [0, 0, 0], [1, 0, 1]])

    def test_more_is_added_and_far_points_are_not_kept(self):
        seen = Seen(resolution=0.1, reach=10.0)
        seen.add([[0.0, 0.0, 1.0]])
        first = seen.grid()
        self.assertIs(seen.grid(), first)  # not made again while nothing changes
        seen.add([[0.05, 0.05, 1.0], [50.0, 0.0, 1.0]])
        self.assertIs(seen.grid(), first)
        seen.add([[1.0, 0.0, 1.0]])
        self.assertEqual(seen.grid()["width"], 11)


class CameraPixelsTest(unittest.TestCase):
    """An image's bytes as the robot's camera sends them, read."""

    def test_encodings(self):
        rgb = picture(4, 2)
        bgr = rgb[:, :, ::-1]
        alpha = np.full((2, 4, 1), 255, np.uint8)
        np.testing.assert_array_equal(to_rgb("rgb8", 4, 2, 12, rgb.tobytes()), rgb)
        np.testing.assert_array_equal(to_rgb("bgr8", 4, 2, 12, bgr.tobytes()), rgb)
        np.testing.assert_array_equal(
            to_rgb("rgba8", 4, 2, 16, np.concatenate([rgb, alpha], 2).tobytes()), rgb)
        np.testing.assert_array_equal(
            to_rgb("bgra8", 4, 2, 16, np.concatenate([bgr, alpha], 2).tobytes()), rgb)
        grey = np.array([[0, 50, 100, 150], [200, 250, 1, 2]], np.uint8)
        np.testing.assert_array_equal(to_rgb("mono8", 4, 2, 4, grey.tobytes()),
                                      np.repeat(grey[:, :, None], 3, 2))

    def test_rows_longer_than_the_pixels(self):
        rgb = picture(3, 2)
        rows = b"".join(row.tobytes() + b"\x07" * 3 for row in rgb)
        np.testing.assert_array_equal(to_rgb("rgb8", 3, 2, 12, rows), rgb)

    def test_what_is_not_read(self):
        for args in (("16UC1", 2, 2, 4, bytes(8)),  # a depth image
                     ("rgb8", 2, 2, 6, bytes(11)),  # cut short
                     ("rgb8", 2, 2, 5, bytes(12)),  # rows too short
                     ("rgb8", 0, 2, 0, b"")):
            self.assertRaises(ValueError, to_rgb, *args)


@unittest.skipIf(NO_CV2, NO_CV2)
class CameraTest(unittest.TestCase):
    """The last image as JPEG."""

    def setUp(self):
        self.t = 0.0
        self.camera = Camera(lambda: self.t)

    def test_the_last_image_as_jpeg_once(self):
        self.assertIsNone(self.camera.latest())
        self.assertFalse(self.camera.fresh())
        self.camera.put(12.5, "rgb8", 64, 48, 192, picture().tobytes())
        self.assertTrue(self.camera.fresh())
        seq, image = self.camera.latest()
        self.assertEqual((seq, image["stamp"], image["width"], image["height"], image["format"]),
                         (1, 12.5, 64, 48, "image/jpeg"))
        back = cv2.imdecode(np.frombuffer(image["data"], np.uint8), cv2.IMREAD_COLOR)[:, :, ::-1]
        self.assertLess(np.abs(back.astype(int) - picture()).mean(), 8)
        self.assertIs(self.camera.latest()[1], image)  # not encoded again
        self.t = 1.5
        self.assertFalse(self.camera.fresh())
        self.camera.put(13.0, "bgr8", 64, 48, 192, picture()[:, :, ::-1].tobytes())
        self.assertEqual(self.camera.latest()[0], 2)

    def test_an_image_it_cannot_show(self):
        self.camera.put(1.0, "16UC1", 2, 2, 4, bytes(8))
        self.assertIsNone(self.camera.latest())
        self.assertIn("16UC1", self.camera.problem)
        self.camera.put(2.0, "mono8", 2, 2, 2, bytes(4))
        self.assertEqual(self.camera.latest()[0], 2)
        self.assertIsNone(self.camera.problem)


@unittest.skipIf(NO_GRPC, NO_GRPC)
class RpcTest(unittest.TestCase):
    """The service with a client of its own, over a real connection."""

    def setUp(self):
        self.rig = Rig()
        self.info = {"robot": "lite3", "robot_type": "legged", "planner": "cmu",
                     "max_speed": 0.8, "max_turn": 1.0, "altitude": 0.3,
                     "length": 0.6, "width": 0.4,
                     "mission_waypoints": [(1.0, 2.0, 0.3), (3.0, 4.0, 0.3)]}
        self.world = None
        self.t = 0.0
        self.camera = Camera(lambda: self.t)
        self.service = console_rpc.Service(PB, self.rig.console, lambda: self.info,
                                           lambda: self.world, self.camera)
        self.server, port = console_rpc.serve(PB, self.service, port=0)
        self.address = "127.0.0.1:%d" % port
        self.client = console_rpc.Client(PB, self.address)

    def tearDown(self):
        self.service.closed.set()
        self.client.close()
        self.server.stop(0)

    def test_info(self):
        info = self.client.GetInfo(PB.Empty(), timeout=5.0)
        self.assertEqual((info.robot, info.robot_type, info.planner), ("lite3", "legged", "cmu"))
        self.assertEqual(info.teleop_frame, PB.BODY)
        self.assertEqual([(p.x, p.y) for p in info.mission_waypoints], [(1.0, 2.0), (3.0, 4.0)])
        self.info = {"robot_type": "aerial"}
        self.assertEqual(self.client.GetInfo(PB.Empty(), timeout=5.0).teleop_frame, PB.WORLD)

    def test_commands_and_the_state(self):
        reply = self.client.SendWaypoints(
            PB.Waypoints(points=[PB.Point(x=2.0, y=1.0), PB.Point(x=3.0, y=1.0)]), timeout=5.0)
        self.assertEqual((reply.ok, reply.note), (True, "2 waypoints"))
        self.rig.run(0.1)
        self.rig.console.on_goal(2.0, 1.0, 0.3)
        self.rig.console.on_contacts(0)
        stream = self.client.StreamState(PB.StateRequest(rate=50.0), timeout=5.0)
        states = [next(stream) for _ in range(3)]
        stream.cancel()
        state = states[-1]
        self.assertTrue(state.odom_ok)
        self.assertEqual(state.route.status, PB.Route.RUNNING)
        self.assertEqual([(p.x, p.y, p.z) for p in state.route.waypoints],
                         [(2.0, 1.0, 0.3), (3.0, 1.0, 0.3)])
        self.assertTrue(state.has_goal)
        self.assertEqual(state.goal.x, 2.0)
        self.assertTrue(state.has_contacts)
        self.assertEqual(state.contacts, 0)

        reply = self.client.Teleop(PB.Velocity(forward=0.2, turn=0.3), timeout=5.0)
        self.assertTrue(reply.ok)
        state = next(self.client.StreamState(PB.StateRequest(), timeout=5.0))
        self.assertTrue(state.manual)
        self.assertEqual(state.route.status, PB.Route.CANCELLED)
        self.assertEqual(state.route.note, "manual control")

        reply = self.client.Stop(PB.Empty(), timeout=5.0)
        self.assertEqual((reply.ok, reply.note), (True, "stopped"))
        self.assertFalse(self.rig.console.state()["manual"])
        reply = self.client.StartMission(PB.Empty(), timeout=5.0)
        self.assertEqual((reply.ok, reply.note), (False, "no mission manager is running"))

    def test_map(self):
        self.assertEqual(self.client.GetMap(PB.Empty(), timeout=5.0).width, 0)
        seen = Seen(resolution=0.5)
        seen.add([[0.1, 0.1, 1.0], [1.2, 0.1, 1.0]])
        self.world = seen.grid()
        world = self.client.GetMap(PB.Empty(), timeout=5.0)
        self.assertEqual((world.width, world.height, world.cells), (3, 1, b"\x01\x00\x01"))

    @unittest.skipIf(NO_CV2, NO_CV2)
    def test_camera(self):
        state = next(self.client.StreamState(PB.StateRequest(), timeout=5.0))
        self.assertFalse(state.camera)
        stream = self.client.StreamImage(PB.ImageRequest(rate=30.0), timeout=5.0)
        self.camera.put(7.0, "rgb8", 64, 48, 192, picture().tobytes())
        image = next(stream)
        self.assertEqual((image.stamp, image.width, image.height, image.format),
                         (7.0, 64, 48, "image/jpeg"))
        self.assertEqual(image.data[:2], b"\xff\xd8")  # a JPEG
        # The same image is not sent twice; a new one is
        self.camera.put(8.0, "rgb8", 64, 48, 192, picture().tobytes())
        self.assertEqual(next(stream).stamp, 8.0)
        stream.cancel()
        state = next(self.client.StreamState(PB.StateRequest(), timeout=5.0))
        self.assertTrue(state.camera)

    def test_the_schema_has_the_whole_interface(self):
        schema = json.loads(json.dumps(console_rpc.schema(PB)))
        self.assertEqual(schema["service"], "star_nav.console.v1.Console")
        self.assertEqual(set(schema["methods"]), {
            "GetInfo", "StreamState", "StartMission", "SendWaypoints", "Stop", "Teleop",
            "GetMap", "StreamImage"})
        self.assertEqual(sorted(n for n, m in schema["methods"].items() if m["stream"]),
                         ["StreamImage", "StreamState"])
        for method in schema["methods"].values():
            self.assertIn(method["request"], schema["messages"])
            self.assertIn(method["reply"], schema["messages"])
        for fields in schema["messages"].values():
            for field in fields:
                if field["type"] == "message":
                    self.assertIn(field["of"], schema["messages"])
                if field["type"] == "enum":
                    self.assertIn(field["of"], schema["enums"])
        self.assertEqual(schema["enums"]["Route.Status"]["4"], "FAILED")
        self.assertEqual(schema["enums"]["Frame"], {"0": "BODY", "1": "WORLD"})


@unittest.skipIf(NO_GRPC, NO_GRPC)
class WebTest(unittest.TestCase):
    """What a browser asks: the page's files, and the calls as gRPC-Web."""

    def setUp(self):
        self.rig = Rig()
        self.service = console_rpc.Service(
            PB, self.rig.console, lambda: {"robot": "lite3", "robot_type": "legged"})
        self.server, port = console_rpc.serve(PB, self.service, port=0)
        self.schema = console_rpc.schema(PB)
        self.web = console_web.serve(os.path.join(PACKAGE, "web"), self.schema,
                                     "127.0.0.1:%d" % port, port=0)
        self.http = http.client.HTTPConnection("127.0.0.1", self.web.server_port, timeout=10.0)

    def tearDown(self):
        self.service.closed.set()
        self.http.close()
        self.web.shutdown()
        self.web.server_close()
        self.server.stop(0)

    def get(self, path):
        self.http.request("GET", path)
        response = self.http.getresponse()
        return response, response.read()

    def post(self, method, message, headers=None, body=None):
        send = {"Content-Type": "application/grpc-web+proto", "X-Grpc-Web": "1"}
        send.update(headers or {})
        if body is None:
            body = console_web.frame(message.SerializeToString())
        self.http.request("POST", "/%s/%s" % (self.schema["service"], method), body, send)
        return self.http.getresponse()

    def frames(self, data):
        out = []
        while data:
            flags, length = struct.unpack(">BI", data[:5])
            out.append((flags, data[5:5 + length]))
            data = data[5 + length:]
        return out

    def test_the_pages_files(self):
        response, body = self.get("/")
        self.assertEqual(response.status, 200)
        self.assertIn(b"console.mjs", body)
        self.assertEqual(response.getheader("Content-Security-Policy"), "default-src 'self'")
        for name in ("console.mjs", "grpcweb.mjs", "pbcodec.mjs", "console.css", "favicon.svg"):
            response, body = self.get("/" + name)
            self.assertEqual(response.status, 200, name)
            self.assertTrue(body, name)
        response, body = self.get("/schema.json")
        self.assertEqual(json.loads(body.decode()), json.loads(json.dumps(self.schema)))
        # Nothing but the page's own files
        for path in ("/../scripts/console_core.py", "/%2e%2e/package.xml", "/nothing.html",
                     "/index.html/x", "/console.proto"):
            response, body = self.get(path)
            self.assertEqual(response.status, 404, path)

    def test_a_call(self):
        response = self.post("GetInfo", PB.Empty())
        self.assertEqual(response.status, 200)
        self.assertEqual(response.getheader("Content-Type"), "application/grpc-web+proto")
        (flags, message), (end, status) = self.frames(response.read())
        self.assertEqual((flags, end), (0, 0x80))
        self.assertEqual(PB.Info.FromString(message).robot, "lite3")
        self.assertIn(b"grpc-status: 0\r\n", status)

        response = self.post("SendWaypoints", PB.Waypoints(points=[PB.Point(x=1.0)]))
        reply = PB.Reply.FromString(self.frames(response.read())[0][1])
        self.assertEqual((reply.ok, reply.note), (True, "1 waypoint"))
        self.assertEqual(self.rig.status(), console_core.PENDING)

    def test_the_state_comes_as_a_stream(self):
        response = self.post("StreamState", PB.StateRequest(rate=50.0))
        self.assertEqual(response.status, 200)
        self.assertEqual(response.getheader("Transfer-Encoding"), "chunked")
        for _ in range(3):
            flags, length = struct.unpack(">BI", response.read(5))
            self.assertEqual(flags, 0)
            self.assertTrue(PB.State.FromString(response.read(length)).odom_ok)
        # The stream ends with the gateway: a status frame closes it
        self.service.closed.set()
        rest = self.frames(response.read())
        self.assertEqual(rest[-1][0], 0x80)
        self.assertIn(b"grpc-status: 0", rest[-1][1])

    def test_what_is_refused(self):
        def status(response):
            response.read()
            return response.status

        self.assertEqual(status(self.post("Nothing", PB.Empty())), 404)
        self.assertEqual(status(self.post("Stop", PB.Empty(), {"Content-Type": "text/plain"})), 415)
        self.assertEqual(status(self.post("Stop", PB.Empty(), body=b"\x00\x00")), 400)
        self.assertEqual(status(self.post("Stop", PB.Empty(), body=b"\x00\x00\x00\x00\x09x")), 400)
        # Another site's page in the operator's browser
        self.assertEqual(status(self.post("Stop", PB.Empty(), {"Origin": "http://example.com"})), 403)
        own = "http://127.0.0.1:%d" % self.web.server_port
        self.assertEqual(status(self.post("Stop", PB.Empty(), {"Origin": own})), 200)

    def test_a_failed_call_says_so_in_its_status(self):
        self.server.stop(0)
        response = self.post("GetInfo", PB.Empty())
        (flags, status), = self.frames(response.read())
        self.assertEqual(flags, 0x80)
        self.assertNotIn(b"grpc-status: 0\r\n", status)

    def test_frames(self):
        self.assertEqual(console_web.frame(b"ab"), b"\x00\x00\x00\x00\x02ab")
        self.assertEqual(console_web.unframe(console_web.frame(b"ab")), b"ab")
        self.assertEqual(console_web.unframe(console_web.frame(b"")), b"")
        for bad in (b"", b"\x00\x00\x00\x00\x02a", b"\x80\x00\x00\x00\x00"):
            self.assertRaises(ValueError, console_web.unframe, bad)
        self.assertEqual(console_web.status_frame(2, "no: 100%")[5:],
                         b"grpc-status: 2\r\ngrpc-message: no%3A%20100%25\r\n")


@unittest.skipIf(NO_GRPC, NO_GRPC)
@unittest.skipUnless(shutil.which("node"), "no node")
class CodecTest(unittest.TestCase):
    """The page's protobuf reader and writer against Python's."""

    def run_node(self, decode, encode):
        cases = {"schema": console_rpc.schema(PB),
                 "decode": [{"type": t, "hex": m.SerializeToString().hex()} for t, m in decode],
                 "encode": [{"type": t, "message": m} for t, m in encode]}
        done = subprocess.run(["node", os.path.join(HERE, "test_codec.mjs")],
                              input=json.dumps(cases).encode(), stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, timeout=60)
        self.assertEqual(done.returncode, 0, done.stderr.decode())
        return json.loads(done.stdout.decode())

    def test_both_ways(self):
        state = PB.State(stamp=1234.5, odom_ok=True, position=PB.Point(x=-1.5, y=2.25, z=0.3),
                         yaw=-3.0, speed=0.4, mission_state="EXEC_WAYPOINT",
                         mission_active=True, manual=True, blocked=True, has_contacts=True,
                         contacts=3000000000)
        state.route.status = PB.Route.FAILED
        state.route.waypoints.extend([PB.Point(x=1.0), PB.Point(y=-2.0, z=1.5)])
        state.route.reached = 1
        state.route.note = "路点 1 was not reached"
        world = PB.Map(origin_x=-0.5, resolution=0.1, width=300, height=2,
                       cells=bytes(range(256)) * 2)
        image = PB.Image(stamp=3.5, width=320, height=240, format="image/jpeg",
                         data=b"\xff\xd8" + bytes(range(256)) * 300)
        result = self.run_node(
            [("State", state), ("Map", world), ("Info", PB.Info(teleop_frame=PB.WORLD)),
             ("State", PB.State()), ("Image", image)],
            [("Waypoints", {"points": [{"x": 1.5, "y": -2.0, "z": 0}, {"x": 0, "y": 0, "z": 2}]}),
             ("Velocity", {"forward": 0.25, "sideways": 0, "turn": -0.5}),
             ("StateRequest", {"rate": 10}), ("Empty", {}),
             ("Route", {"status": "DONE", "reached": 300, "note": "好", "waypoints": []})])

        seen, seen_map, info, blank, seen_image = result["decoded"]
        self.assertEqual((seen_image["width"], seen_image["format"]), (320, "image/jpeg"))
        self.assertEqual(seen_image["data"], [0xff, 0xd8] + list(range(256)) * 300)
        self.assertEqual(seen["stamp"], 1234.5)
        self.assertEqual(seen["position"], {"x": -1.5, "y": 2.25, "z": 0.3})
        self.assertEqual((seen["odom_ok"], seen["manual"], seen["blocked"]), (True, True, True))
        self.assertEqual(seen["contacts"], 3000000000)
        self.assertEqual(seen["route"]["status"], "FAILED")
        self.assertEqual(seen["route"]["waypoints"],
                         [{"x": 1, "y": 0, "z": 0}, {"x": 0, "y": -2, "z": 1.5}])
        self.assertEqual(seen["route"]["note"], "路点 1 was not reached")
        self.assertEqual((seen["has_goal"], seen["goal"]), (False, {"x": 0, "y": 0, "z": 0}))
        self.assertEqual((seen_map["width"], seen_map["height"]), (300, 2))
        self.assertEqual(seen_map["cells"], list(range(256)) * 2)
        self.assertEqual(info["teleop_frame"], "WORLD")
        self.assertEqual((blank["route"]["status"], blank["mission_state"], blank["yaw"]),
                         ("NONE", "", 0))

        waypoints, velocity, request, empty, route = [bytes.fromhex(h) for h in result["encoded"]]
        self.assertEqual([(p.x, p.y, p.z) for p in PB.Waypoints.FromString(waypoints).points],
                         [(1.5, -2.0, 0.0), (0.0, 0.0, 2.0)])
        velocity = PB.Velocity.FromString(velocity)
        self.assertEqual((velocity.forward, velocity.sideways, velocity.turn), (0.25, 0.0, -0.5))
        self.assertEqual(PB.StateRequest.FromString(request).rate, 10.0)
        self.assertEqual(empty, b"")
        route = PB.Route.FromString(route)
        self.assertEqual((route.status, route.reached, route.note), (PB.Route.DONE, 300, "好"))


if __name__ == "__main__":
    unittest.main()
