#!/usr/bin/env python3
"""End-to-end test of the console on a simulated robot, through gRPC alone.

It asks what an operator asks, in this order, and checks what the robot does
from the state the console streams (docs/TESTING.md lists the limits):

  1. the console answers and serves its page;
  2. manual control moves the robot, ends when the commands do, and the
     robot then stays where it is;
  3. a route of waypoints is walked or flown to its end; the console streams
     the robot's camera when the simulation sends images (~camera);
  4. the mission starts, and the robot goes;
  5. Stop ends the mission and the robot stays where it is;
  6. the robot touched nothing (MuJoCo), and the console has a map.
"""

import json
import math
import os
import sys
import threading
import time
import unittest
import urllib.request

import cv2
import grpc
import numpy as np
from star_nav_lite import rosio

PKG = "star_nav_console"
HERE = os.path.dirname(os.path.abspath(__file__))
# The console's modules: in the repository, or installed beside this file
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
import console_rpc  # noqa: E402


class ConsoleSmokeTest(unittest.TestCase):

    bus = None  # set where the test starts

    def setUp(self):
        param = self.bus.param
        self.grpc_address = param("grpc_address", "127.0.0.1:50051")
        self.web_address = param("web_address", "127.0.0.1:8090")
        # "x y z; x y z": waypoints; without z, or z = 0: the travel height
        self.route = [[float(v) for v in point.split()]
                      for point in param("route", "").split(";") if point.strip()]
        self.expected_waypoints = param("expected_waypoints", 12)
        self.startup_timeout = param("startup_timeout", 90.0)
        self.settle_time = param("settle_time", 5.0)
        self.route_timeout = param("route_timeout", 120.0)
        # Manual control: a legged robot turns, then walks; the quadrotor flies
        self.turn = param("turn", 0.5)  # rad/s, to the left
        self.turn_angle = param("turn_angle", 1.45)  # rad, within 8 s
        self.walk = param("walk", 0.3)  # m/s
        self.min_walk = param("min_walk", 0.4)  # m in 3 s
        self.min_flight = param("min_flight", 1.5)  # m in 3 s
        self.hold_radius = param("hold_radius", 0.15)  # m
        self.camera = param("camera", False)  # the simulation sends images

        self.pb = console_rpc.load_proto(
            param("proto", os.path.join(HERE, "..", "proto", "console.proto")))
        self.client = console_rpc.Client(self.pb, self.grpc_address)
        self.latest = None
        self.closed = False
        thread = threading.Thread(target=self.watch)
        thread.daemon = True
        thread.start()

    def tearDown(self):
        self.closed = True
        try:
            self.client.Stop(self.pb.Empty(), timeout=5.0)
        except grpc.RpcError:
            pass
        self.client.close()

    def watch(self):
        """Keeps the last state of the console's stream."""
        while not self.closed:
            try:
                for state in self.client.StreamState(self.pb.StateRequest(rate=20.0)):
                    self.latest = state
                    if self.closed:
                        return
            except grpc.RpcError:
                self.latest = None  # the gateway is not up yet, or gone
                time.sleep(0.5)

    # -- helpers ---------------------------------------------------------------

    def wait_for(self, what, test, timeout):
        """Waits until test(state) holds; fails with ``what`` when it does not
        in time. Returns the state."""
        end = time.monotonic() + timeout
        while time.monotonic() < end and self.bus.ok():
            state = self.latest
            if state is not None and test(state):
                return state
            time.sleep(0.05)
        self.fail("%s: not within %.0f s (last state: %s)" % (
            what, timeout, str(self.latest).replace("\n", " ")))

    def position(self):
        p = self.latest.position
        return (p.x, p.y, p.z)

    def drive(self, seconds, forward=0.0, sideways=0.0, turn=0.0, until=None):
        """Commands ten times a second, as the page sends them, for that long
        or until until() holds."""
        end = time.monotonic() + seconds
        while time.monotonic() < end and not (until and until()):
            reply = self.client.Teleop(
                self.pb.Velocity(forward=forward, sideways=sideways, turn=turn), timeout=5.0)
            self.assertTrue(reply.ok, reply.note)
            time.sleep(0.1)

    def assert_holds(self, what):
        """The robot comes to rest and stays there. Judged from where it is:
        the lightweight simulator's odometry keeps the last velocity
        commanded while the quadrotor hovers."""
        end = time.monotonic() + 8.0
        a = self.position()
        time.sleep(0.5)
        while math.dist(a, self.position()) > 0.02:
            self.assertLess(time.monotonic(), end, "%s: the robot did not come to rest" % what)
            a = self.position()
            time.sleep(0.5)
        time.sleep(1.0)
        a = self.position()
        time.sleep(3.0)
        moved = math.dist(a, self.position())
        self.assertLess(moved, self.hold_radius,
                        "%s: the robot moved %.2f m in 3 s after it stopped" % (what, moved))

    def check_camera(self):
        """Images of the camera come, as JPEG, each once, and the last one
        is not all one colour."""
        stream = self.client.StreamImage(self.pb.ImageRequest(rate=10.0), timeout=30.0)
        images = []
        start = time.monotonic()
        try:
            for image in stream:
                images.append(image)
                if len(images) == 10:
                    break
        except grpc.RpcError as e:
            self.fail("camera: %d images, then %s" % (len(images), e.code()))
        finally:
            stream.cancel()
        span = time.monotonic() - start
        self.assertGreaterEqual(len(images), 10, "camera: %d images" % len(images))
        image = images[-1]
        self.assertEqual(image.format, "image/jpeg")
        self.assertEqual(image.data[:2], b"\xff\xd8", "camera: not a JPEG")
        pixels = cv2.imdecode(np.frombuffer(image.data, np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(pixels.shape, (image.height, image.width, 3))
        self.assertGreater(pixels.std(), 10.0, "camera: a blank image")
        self.assertTrue(self.latest.camera)
        stamps = [i.stamp for i in images]
        self.assertEqual(stamps, sorted(set(stamps)), "camera: an image sent twice")
        self.bus.log("[console_smoke] camera: %d x %d, %d images in %.1f s, %d bytes"
                     % (image.width, image.height, len(images), span, len(image.data)))

    # -- the test ----------------------------------------------------------------

    def test_console(self):
        pb, client = self.pb, self.client

        # 1. It answers
        self.wait_for("the console's state with odometry and a waiting mission",
                      lambda s: s.odom_ok and s.mission_state == "WAIT_TRIGGER",
                      self.startup_timeout)
        end = time.monotonic() + 10.0
        info = client.GetInfo(pb.Empty(), timeout=5.0)
        while not info.robot_type and time.monotonic() < end:
            time.sleep(0.5)
            info = client.GetInfo(pb.Empty(), timeout=5.0)
        self.assertIn(info.robot_type, ("aerial", "legged"))
        aerial = info.robot_type == "aerial"
        self.assertEqual(info.teleop_frame, pb.WORLD if aerial else pb.BODY)
        self.assertGreater(info.max_speed, 0.0)
        self.bus.log("[console_smoke] %s %s, planner %s, at most %.2f m/s"
                     % (info.robot_type, info.robot or "robot", info.planner, info.max_speed))
        with urllib.request.urlopen("http://%s/" % self.web_address, timeout=5.0) as page:
            self.assertIn(b"console.mjs", page.read())
        with urllib.request.urlopen("http://%s/schema.json" % self.web_address,
                                    timeout=5.0) as reply:
            self.assertIn("Teleop", json.loads(reply.read().decode())["methods"])
        time.sleep(self.settle_time)

        # 2. Manual control
        start = self.position()
        yaw = self.latest.yaw
        if aerial:
            self.drive(3.0, forward=info.max_speed)
            self.assertTrue(self.latest.manual)
            here = self.position()
            flown = math.dist(start[:2], here[:2])
            self.assertGreater(flown, self.min_flight, "manual flight: %.2f m in 3 s" % flown)
            # The planner may pass an obstacle a little above or below it
            self.assertLess(abs(here[2] - start[2]), 0.5, "manual flight changed the height")
            self.assertGreater(here[0] - start[0], 0.8 * flown, "manual flight: not along x")
            reply = client.Teleop(pb.Velocity(), timeout=5.0)  # released
            self.assertTrue(reply.ok, reply.note)
        else:
            def turned():
                return (self.latest.yaw - yaw + math.pi) % (2.0 * math.pi) - math.pi

            self.drive(8.0, turn=self.turn, until=lambda: turned() >= self.turn_angle)
            self.assertTrue(self.latest.manual)
            self.assertGreaterEqual(turned(), self.turn_angle,
                                    "manual turn: %.2f rad in 8 s" % turned())
            here = self.position()
            self.drive(3.0, forward=self.walk)
            walked = math.dist(here[:2], self.position()[:2])
            self.assertGreater(walked, self.min_walk, "manual walk: %.2f m in 3 s" % walked)
            # No command of nothing: the connection is lost, the commands end
        self.wait_for("manual control ends", lambda s: not s.manual, 2.0)
        self.assert_holds("after manual control")
        self.bus.log("[console_smoke] manual control: from (%.2f %.2f) to (%.2f %.2f)"
                     % (start[0], start[1], *self.position()[:2]))

        # 3. A route
        points = [pb.Point(x=p[0], y=p[1], z=p[2] if len(p) > 2 else 0.0) for p in self.route]
        reply = client.SendWaypoints(pb.Waypoints(points=points), timeout=5.0)
        self.assertTrue(reply.ok, reply.note)
        self.wait_for("the route starts",
                      lambda s: s.route.status in (pb.Route.PENDING, pb.Route.RUNNING), 5.0)
        state = self.wait_for(
            "the route of %d waypoints ends" % len(points),
            lambda s: s.route.status not in (pb.Route.PENDING, pb.Route.RUNNING),
            self.route_timeout)
        self.assertEqual(state.route.status, pb.Route.DONE,
                         "route: %s after %d of %d waypoints %s" % (
                             pb.Route.Status.Name(state.route.status), state.route.reached,
                             len(points), state.route.note))
        self.assertEqual(state.route.reached, len(points))
        last = state.route.waypoints[-1]
        away = math.dist(self.position()[:2], (last.x, last.y))
        self.assertLess(away, 0.6, "route done %.2f m from its last waypoint" % away)
        self.bus.log("[console_smoke] route done at (%.2f %.2f %.2f)" % self.position())
        if self.camera:
            # Where it now looks along the house, not at a wall
            self.check_camera()

        # 4. The mission
        start = self.position()
        reply = client.StartMission(pb.Empty(), timeout=5.0)
        self.assertTrue(reply.ok, reply.note)
        self.wait_for("the mission runs", lambda s: s.mission_active, 10.0)
        self.wait_for("the robot goes on the mission",
                      lambda s: math.dist(start[:2], (s.position.x, s.position.y)) > 0.3, 30.0)
        if self.expected_waypoints >= 0:
            info = client.GetInfo(pb.Empty(), timeout=5.0)
            self.assertEqual(len(info.mission_waypoints), self.expected_waypoints)
        reply = client.StartMission(pb.Empty(), timeout=5.0)
        self.assertEqual((reply.ok, reply.note), (True, "the mission is running already"))

        # 5. Stop
        reply = client.Stop(pb.Empty(), timeout=5.0)
        self.assertTrue(reply.ok, reply.note)
        self.wait_for("the mission ends", lambda s: not s.mission_active, 5.0)
        self.assert_holds("after Stop")
        self.assertEqual(self.latest.mission_state, "WAIT_TRIGGER")
        self.bus.log("[console_smoke] stopped at (%.2f %.2f %.2f)" % self.position())

        # 6. Contacts and the map
        state = self.latest
        if state.has_contacts:
            self.assertEqual(state.contacts, 0, "the robot touched an obstacle")
        world = client.GetMap(pb.Empty(), timeout=5.0)
        self.assertGreater(world.width * world.height, 0, "no map")
        self.assertEqual(len(world.cells), world.width * world.height)
        self.assertGreater(sum(world.cells), 0)


if __name__ == "__main__":
    # Under rostest with ROS 1; with ROS 2 a program that ends with 0 when
    # it passed (star_nav_ros.rostest starts it)
    ConsoleSmokeTest.bus = rosio.connect("console_smoke_test")
    if ConsoleSmokeTest.bus.version == 1:
        import rostest
        rostest.rosrun(PKG, "console_smoke", ConsoleSmokeTest)
    else:
        passed = unittest.TextTestRunner(verbosity=2).run(
            unittest.defaultTestLoader.loadTestsFromTestCase(ConsoleSmokeTest)).wasSuccessful()
        sys.exit(0 if passed else 1)
