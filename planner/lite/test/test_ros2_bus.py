#!/usr/bin/env python3
"""The bus on rclpy (rosio/ros2.py), with ROS 2 sourced; nothing else has to
run. Under ROS 1 there is nothing to test here: every test is skipped.

    python3 -B planner/lite/test/test_ros2_bus.py
"""

import os
import signal
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import numpy as np

ROS2 = os.environ.get("ROS_VERSION") == "2"
if ROS2:
    import rclpy
    from star_nav_lite import rosio


@unittest.skipUnless(ROS2, "ROS 2 is not sourced")
class Ros2BusTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        sys.argv += ["--ros-args", "-p", "given:=0.25", "-p", "name:=lite3"]
        cls.bus = rosio.connect("lite_bus_test")

    def turn(self, until, seconds=5.0):
        end = time.monotonic() + seconds
        while not until() and time.monotonic() < end:
            rclpy.spin_once(self.bus.node, timeout_sec=0.02)
        return until()

    def test_every_severity_logs_and_again(self):
        # rclpy refuses a severity from a line that logged with another one:
        # the planner went down at its first warning after a message
        for level in ("info", "warn", "error", "info", "error", "warn"):
            self.bus.log("a line at %s" % level, level)

    def test_parameters(self):
        self.assertEqual(self.bus.param("given", 1.0), 0.25)
        self.assertEqual(self.bus.param("name", ""), "lite3")
        self.assertEqual(self.bus.param("not_given", 0.7), 0.7)
        self.assertIs(self.bus.param("flag", True), True)
        # Asked for again: the same
        self.assertEqual(self.bus.param("not_given", 0.1), 0.7)
        self.assertEqual(self.bus.argv(), [])

    def test_a_parameter_of_the_launch_files(self):
        # As star_nav_ros.roslaunch sends them: each launch file its own
        self.assertEqual(self.bus.global_param("/planner/backend", ""), "")
        send = self.bus.advertise("string", rosio.PARAMS_TOPIC, latched=True)
        send('{"/planner/backend": "cmu", "/robot/name": "lite3", "/robot/length": 0.6}')
        self.assertTrue(self.turn(lambda: self.bus.global_param("/planner/backend", "")))
        send('{"/console_gateway/web_port": 8090}')
        self.assertTrue(self.turn(lambda: self.bus.global_param("/console_gateway/web_port", 0)))
        self.assertEqual(self.bus.global_param("/planner/backend", ""), "cmu")
        self.assertEqual(self.bus.global_param("/robot", {}), {"name": "lite3", "length": 0.6})
        self.assertEqual(self.bus.global_param("/planner/max_vel", 1.5), 1.5)

    def test_a_latched_topic_reaches_who_subscribes_later(self):
        got = []
        send = self.bus.advertise("string", "~state", latched=True)
        send("idle")
        self.bus.subscribe("string", "~state", got.append, latched=True)
        self.assertTrue(self.turn(lambda: got))
        self.assertEqual(got, ["idle"])

    def test_a_sensor_subscriber_takes_from_a_reliable_publisher(self):
        got = []
        self.bus.subscribe("bool", "sensor_topic", got.append, sensor=True)
        send = self.bus.advertise("bool", "sensor_topic")
        self.assertTrue(self.turn(lambda: (send(True), got)[1]))

    def test_a_newest_subscriber_gets_megabytes_whole(self):
        # A terrain map is 1 to 4 MB and goes in pieces: best effort lost 15
        # of 16 in a mission, and the router and the turn guard worked from
        # a map seconds old
        got = []
        self.bus.subscribe("terrain", "big_topic", got.append, newest=True)
        send = self.bus.advertise("terrain", "big_topic")
        points = np.zeros((200000, 4), np.float32)
        points[:, 3] = np.arange(len(points)) % 7
        sent = [0]

        def turn():
            sent[0] += 1
            send(rosio.Cloud(float(sent[0]), "map", points))
            return len(got) >= 5
        self.assertTrue(self.turn(turn, seconds=20.0))
        # Depth 1 may skip one while this process is busy; none is lost on the way
        self.assertLessEqual(sent[0], 2 * len(got) + 2)
        self.assertEqual(got[-1].points.shape, points.shape)
        self.assertTrue((got[-1].points[:, 3] == points[:, 3]).all())
        # In one process nothing is lost either way: what it asked for
        mine = self.bus.node.get_subscriptions_info_by_topic(
            self.bus.node.resolve_topic_name("big_topic"))
        self.assertEqual([s.qos_profile.reliability for s in mine],
                         [rclpy.qos.ReliabilityPolicy.RELIABLE])

    def test_a_timer_and_the_time(self):
        calls = []
        self.bus.timer(0.05, lambda: calls.append(self.bus.now()))
        self.assertTrue(self.turn(lambda: len(calls) >= 4))
        self.assertAlmostEqual(calls[3] - calls[0], 0.15, delta=0.08)
        self.assertAlmostEqual(self.bus.now(), time.time(), delta=1.0)

    def test_z_a_signal_ends_the_spin(self):
        # Last: ROS is shut down when spin() returns. SIGTERM as "ros2
        # launch" and docker send it
        self.assertTrue(self.bus.ok())
        self.bus.timer(0.1, lambda: os.kill(os.getpid(), signal.SIGTERM))
        began = time.monotonic()
        self.bus.spin()
        self.assertLess(time.monotonic() - began, 2.0)
        self.assertFalse(self.bus.ok())
        self.assertFalse(rclpy.ok())


if __name__ == "__main__":
    unittest.main()
