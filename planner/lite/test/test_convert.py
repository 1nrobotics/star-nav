#!/usr/bin/env python3
"""Messages to the planner's values and back, with the messages of the ROS
version whose environment is sourced (ROS 1 or ROS 2; no master, no nodes).
Without ROS the tests are skipped.

    python3 -B planner/lite/test/test_convert.py
"""

import os
import struct
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from star_nav_lite import rosio  # noqa: E402

try:
    from sensor_msgs.msg import PointCloud2, PointField
    from star_nav_lite.rosio import convert
    ROS = os.environ.get("ROS_VERSION", "?")
except ImportError:
    ROS = None


@unittest.skipIf(ROS is None, "no ROS messages: source ROS 1 or ROS 2 first")
class ConvertTest(unittest.TestCase):

    def there_and_back(self, kind, value):
        msg = convert.to_msg(kind, value)
        self.assertIsInstance(msg, convert.msg_class(kind))
        return convert.from_msg(kind, msg)

    def test_odometry(self):
        odom = rosio.Odom(12.25, "world", (1.0, -2.0, 0.3), rosio.quat_of(0.7), (0.5, 0.0, 0.0),
                          (0.0, 0.0, 0.2))
        back = self.there_and_back("odom", odom)
        self.assertEqual(back.t, 12.25)
        self.assertEqual(back.frame, "world")
        np.testing.assert_allclose(back.pos, odom.pos)
        np.testing.assert_allclose(back.quat, odom.quat)
        np.testing.assert_allclose(back.vel, odom.vel)
        np.testing.assert_allclose(back.omega, odom.omega)
        self.assertAlmostEqual(rosio.yaw_of(back.quat), 0.7)

    def test_a_time_keeps_its_nanoseconds(self):
        back = self.there_and_back("pose", rosio.Pose(1796648903.617589148, "map", (0, 0, 0),
                                                      (1, 0, 0, 0)))
        self.assertAlmostEqual(back.t, 1796648903.617589148, places=6)
        self.assertEqual(back.frame, "map")

    def test_a_stamp_read_and_written_again_is_the_same_stamp(self):
        """The turn guard sends a command on with the stamp it came with,
        and the trace recorder pairs the two by it."""
        msg = convert.msg_class("velocity")()

        def stamp(of, value=None):
            names = ("secs", "nsecs") if ROS == "1" else ("sec", "nanosec")
            if value is not None:
                setattr(of.header.stamp, names[0], value[0])
                setattr(of.header.stamp, names[1], value[1])
            return tuple(getattr(of.header.stamp, n) for n in names)

        # Every 2 ms of five minutes of the simulator's time, and the ends
        stamps = [(ms // 1000, ms % 1000 * 1000000) for ms in range(0, 300000, 2)]
        stamps += [(7, 1), (7, 999999999), (0, 0)]
        for sent in stamps:
            stamp(msg, sent)
            back = convert.to_msg("velocity", convert.from_msg("velocity", msg))
            self.assertEqual(stamp(back), sent)
        # A time of the clock on the wall has no nanoseconds to spare in a
        # float: the value read is the value read again
        stamp(msg, (1796648903, 617589148))
        t = convert.from_msg("velocity", msg).t
        again = convert.to_msg("velocity", convert.from_msg("velocity", msg))
        self.assertEqual(convert.from_msg("velocity", again).t, t)
        self.assertLess(abs(stamp(again)[1] - 617589148), 250)

    def test_a_goal_from_numpy_numbers(self):
        # ROS 2 takes only Python's own float in a field
        goal = rosio.Pose(np.float64(3.0), "world", tuple(np.array([1.5, 2.5, 0.0], np.float32)),
                          (1.0, 0.0, 0.0, 0.0))
        back = self.there_and_back("pose", goal)
        np.testing.assert_allclose(back.pos, (1.5, 2.5, 0.0))

    def test_hands(self):
        poses = {"left": ((0.1, 0.2, 0.9), rosio.quat_of(0.3)),
                 "right": ((0.1, -0.2, 0.9), (1.0, 0.0, 0.0, 0.0))}
        back = self.there_and_back("hands", rosio.Hands(2.0, "world", poses))
        self.assertEqual((back.t, back.frame), (2.0, "world"))
        self.assertEqual(back.poses, poses)
        back = self.there_and_back("reach", rosio.Reach(
            2.0, "base", {"right": (np.array(poses["right"][0]), poses["right"][1])}, 1.25))
        self.assertEqual((back.frame, back.seconds), ("base", 1.25))
        self.assertEqual(back.poses, {"right": poses["right"]})
        self.assertEqual(self.there_and_back("reach", rosio.Reach(2.0, "base", {}, 1.0)).poses, {})
        back = self.there_and_back("joints", rosio.Joints(3.0, {"right": np.float64(0.06)}))
        self.assertEqual(back.positions, {"right": 0.06})

    def test_a_cloud(self):
        pts = np.random.RandomState(0).uniform(-5, 5, (1000, 3)).astype(np.float32)
        back = self.there_and_back("cloud", rosio.Cloud(2.5, "world", pts))
        self.assertEqual(back.frame, "world")
        self.assertEqual(back.points.dtype, np.float32)
        np.testing.assert_array_equal(back.points, pts)
        self.assertEqual(self.there_and_back("cloud", rosio.Cloud(0.0, "w", pts[:0])).points.shape,
                         (0, 3))

    def test_a_cloud_with_more_fields_and_points_that_are_not_numbers(self):
        # As a lidar's driver sends it: x, y, z, intensity, 16 bytes a point
        msg = PointCloud2()
        msg.header.frame_id = "body"
        msg.height, msg.width, msg.point_step, msg.row_step = 1, 3, 16, 48
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate(["x", "y", "z", "intensity"])]
        data = struct.pack("<12f", 1, 2, 3, 9, float("nan"), 0, 0, 9, 4, 5, 6, 9)
        msg.data = data if ROS == "1" else list(data)
        cloud = convert.from_msg("cloud", msg)
        np.testing.assert_array_equal(cloud.points, [[1, 2, 3], [4, 5, 6]])

    def test_a_velocity_with_and_without_its_time(self):
        v = rosio.Velocity(4.5, 0.5, -0.1, 0.3)
        self.assertEqual(self.there_and_back("velocity", v), v)
        self.assertEqual(self.there_and_back("twist", v), rosio.Velocity(0.0, 0.5, -0.1, 0.3))

    def test_a_route(self):
        points = np.array([[0.0, 0.0], [1.0, 0.5], [2.0, 0.5]])
        back = self.there_and_back("path", rosio.Route(1.0, "world", points))
        np.testing.assert_allclose(back.points[:, :2], points)
        np.testing.assert_allclose(back.points[:, 2], 0.0)

    def test_a_map(self):
        cells = np.full((30, 20), -1, np.int8)
        cells[3, 5], cells[4, 5] = 100, 0
        back = self.there_and_back("grid", rosio.Map(1.0, "world", (-2.0, 3.0), 0.1, cells))
        self.assertEqual(back.origin, (-2.0, 3.0))
        self.assertAlmostEqual(back.res, 0.1, places=6)
        np.testing.assert_array_equal(back.cells, cells)
        # As RViz reads it: row-major, a row along x
        msg = convert.to_msg("grid", rosio.Map(1.0, "world", (-2.0, 3.0), 0.1, cells))
        self.assertEqual((msg.info.width, msg.info.height), (30, 20))
        self.assertEqual(msg.data[5 * 30 + 3], 100)

    def test_a_word_and_a_yes_or_no(self):
        self.assertEqual(self.there_and_back("string", "moving"), "moving")
        self.assertIs(self.there_and_back("bool", np.bool_(True)), True)

    def test_nothing_but_the_message(self):
        self.assertIsNone(self.there_and_back("empty", None))

    def test_a_cameras_picture(self):
        data = bytes(range(24))
        image = rosio.Image(3.5, "camera", "rgb8", 4, 2, 12, data)
        back = self.there_and_back("image", image)
        self.assertEqual(back, image)
        self.assertIsInstance(back.data, bytes)

    def test_a_parameter_by_its_full_name(self):
        params = {"/planner/backend": "cmu", "/robot/name": "lite3", "/robot/gait/rate": 2.0,
                  "/robots": 1}
        self.assertEqual(rosio.param_of(params, "/planner/backend", ""), "cmu")
        self.assertEqual(rosio.param_of(params, "/planner/max_vel", 0.5), 0.5)
        # A group: the ones below it, and not a name that only begins so
        self.assertEqual(rosio.param_of(params, "/robot", {}),
                         {"name": "lite3", "gait": {"rate": 2.0}})
        self.assertEqual(rosio.param_of(params, "/planners", {}), {})

    def test_a_clocks_time(self):
        # The simulator's time, as lite_sim_bridge.py gives it to /clock
        self.assertAlmostEqual(self.there_and_back("clock", np.float64(123.456)), 123.456,
                               places=6)

    def test_a_point(self):
        # The CMU planner's way point
        back = self.there_and_back("point", rosio.Point(4.5, "world", (1.0, -2.0, 0.25)))
        self.assertEqual((back.t, back.frame), (4.5, "world"))
        np.testing.assert_allclose(back.pos, (1.0, -2.0, 0.25))

    def test_a_terrain_map(self):
        # x, y, z and the height above the ground in "intensity"; a point
        # whose height is not a number is left out
        pts = np.array([[0.0, 1.0, 2.0, 0.05], [3.0, 4.0, 5.0, 0.30],
                        [6.0, 7.0, 8.0, np.nan]], np.float32)
        back = self.there_and_back("terrain", rosio.Cloud(2.0, "world", pts))
        self.assertEqual(back.points.shape, (2, 4))
        np.testing.assert_allclose(back.points, pts[:2])
        msg = convert.to_msg("terrain", rosio.Cloud(2.0, "world", pts))
        self.assertEqual([f.name for f in msg.fields], ["x", "y", "z", "intensity"])
        self.assertEqual((msg.point_step, msg.row_step, len(msg.data)), (16, 48, 48))
        # and its x, y, z alone, as the lite planner reads a cloud
        self.assertEqual(convert.from_msg("cloud", msg).points.shape, (3, 3))

    def test_a_count(self):
        self.assertEqual(self.there_and_back("count", np.int64(7)), 7)

    def test_a_frame(self):
        frame = rosio.Frame(8.5, "world", "vehicle", (1.0, 2.0, 0.3), rosio.quat_of(-1.2))
        back = self.there_and_back("tf", frame)
        self.assertEqual((back.t, back.frame, back.child), (8.5, "world", "vehicle"))
        np.testing.assert_allclose(back.pos, frame.pos)
        np.testing.assert_allclose(back.quat, frame.quat)

    def test_shapes_to_draw(self):
        shapes = rosio.Shapes(2.5, "world", [
            rosio.Shape("sphere", "frontiers", (1.0, 2.0, 0.3), (0.2, 0.2, 0.2),
                        (1.0, 0.25, 0.85, 0.7), []),
            rosio.Shape("sphere", "frontiers", (3.0, 2.0, 0.3), (0.2, 0.2, 0.2),
                        (1.0, 0.25, 0.85, 0.7), []),
            rosio.Shape("boxes", "cells", (0.0, 0.0, 0.0), (0.1, 0.1, 0.02),
                        (1.0, 0.6, 0.0, 0.9), np.array([[1.0, 1.0, 0.02], [1.1, 1.0, 0.02]]))])
        msg = convert.to_msg("shapes", shapes)
        # What was drawn before goes; a group's shapes are numbered
        self.assertEqual(msg.markers[0].action, type(msg.markers[0]).DELETEALL)
        self.assertEqual([(m.ns, m.id) for m in msg.markers[1:]],
                         [("frontiers", 0), ("frontiers", 1), ("cells", 0)])
        back = convert.from_msg("shapes", msg)
        self.assertEqual((back.t, back.frame, len(back.shapes)), (2.5, "world", 3))
        self.assertEqual([s.kind for s in back.shapes], ["sphere", "sphere", "boxes"])
        np.testing.assert_allclose(back.shapes[1].pos, (3.0, 2.0, 0.3))
        np.testing.assert_allclose(back.shapes[0].color, (1.0, 0.25, 0.85, 0.7), atol=1e-6)
        np.testing.assert_allclose(back.shapes[2].size, (0.1, 0.1, 0.02))
        np.testing.assert_allclose(back.shapes[2].points, shapes.shapes[2].points)
        self.assertEqual(back.shapes[0].points.shape, (0, 3))

    def test_a_line_of_a_nodes_log(self):
        # /rosout: a message of its own in each ROS version
        msg = convert.msg_class("log")()
        msg.msg = "TIMEOUT at waypoint 3"
        if ROS == "1":
            msg.name, msg.level = "/exploration_node", 4
            msg.header.stamp.secs = 7
        else:
            msg.name, msg.level = "exploration_node", 30
            msg.stamp.sec = 7
        self.assertEqual(convert.from_msg("log", msg),
                         rosio.Line(7.0, "/exploration_node", "warn", "TIMEOUT at waypoint 3"))


if __name__ == "__main__":
    unittest.main()
