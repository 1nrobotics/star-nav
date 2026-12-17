"""What the mission tests share (sim_smoke_test.py, frontier_smoke_test.py).

Both trigger an exploration, wait for FINISH on /exploration/state, read the
explorer's log for problems and, with ~contacts_topic set (MuJoCo simulator),
check that the robot never touched an obstacle.

The same files are the tests under ROS 1 (rostest) and ROS 2
(star_nav_ros.rostest): they meet ROS through the bus of star_nav_lite.rosio.
"""

import os
import sys
import threading
import time
import unittest

try:
    from star_nav_lite import rosio
except ImportError:  # from the source tree, without a built workspace
    sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                 "..", "..", "planner", "lite"))
    from star_nav_lite import rosio


class MissionTest(unittest.TestCase):
    EXPLORER = None  # name of the node whose log is read
    PROBLEMS = ("TIMEOUT",)  # a log line with one of these fails the mission
    MISSION_TIMEOUT = 180.0  # default of ~mission_timeout (s)
    bus = None  # set by run()

    def setUp(self):
        """Subscribes; a test sets what its odom_cb writes before calling it."""
        bus = self.bus
        self.lock = threading.Lock()
        self.states = []
        self.problems = []
        self.contacts = None
        self.odometry = False

        self.odom_topic = bus.param("odom_topic", "/drone_0_visual_slam/odom")
        self.startup_timeout = bus.param("startup_timeout", 60.0)
        self.settle_time = bus.param("settle_time", 5.0)
        self.mission_timeout = bus.param("mission_timeout", self.MISSION_TIMEOUT)
        self.contacts_topic = bus.param("contacts_topic", "")

        bus.subscribe("string", "/exploration/state", self.state_cb)
        bus.subscribe("odom", self.odom_topic, self.on_odom)
        # /rosout, not /rosout_agg: rostest runs no rosout node to aggregate.
        bus.subscribe("log", "/rosout", self.log_cb)
        self.send_trigger = bus.advertise("pose", "/exploration/trigger")
        if self.contacts_topic:
            # Latched: the simulator's bridge sends the count when it changes
            bus.subscribe("count", self.contacts_topic, self.contacts_cb, latched=True)

    def state_cb(self, state):
        # The state is republished periodically; keep transitions only.
        with self.lock:
            if not self.states or self.states[-1] != state:
                self.states.append(state)

    def on_odom(self, odom):
        self.odometry = True
        self.odom_cb(odom)

    def odom_cb(self, odom):
        raise NotImplementedError

    def contacts_cb(self, contacts):
        with self.lock:
            self.contacts = contacts

    def log_cb(self, line):
        if line.name != self.EXPLORER:
            return
        with self.lock:
            if any(word in line.text for word in self.PROBLEMS):
                self.problems.append(line.text)
            else:
                self.log_line(line.text)

    def log_line(self, text):
        """A line of the explorer's log that is no problem (the lock is held)."""

    def sleep(self, seconds):
        """ROS time (the simulator's, where it gives the clock)."""
        end = self.bus.now() + seconds
        while self.bus.ok() and self.bus.now() < end:
            self.bus.wait(0.05)

    def wait_for(self, predicate, timeout, what):
        deadline = self.bus.now() + timeout
        while self.bus.ok() and self.bus.now() < deadline:
            with self.lock:
                if predicate():
                    return
            self.bus.wait(0.1)
        self.fail("Timed out after %.0f s waiting for %s" % (timeout, what))

    def wait_for_explorer(self):
        # This computer's clock: a simulator's has no time before its first
        # message
        end = time.monotonic() + self.startup_timeout
        while not (self.odometry and self.states and self.bus.now() > 0.0):
            if not self.bus.ok() or time.monotonic() > end:
                self.fail("Timed out after %.0f s waiting for odometry on %s and for %s's state"
                          % (self.startup_timeout, self.odom_topic, self.EXPLORER))
            self.bus.wait(0.1)
        # Give the planner time to receive the map before the first goal arrives.
        self.sleep(self.settle_time)

    def trigger(self, state):
        """Publishes the trigger until ``state`` is seen; it is not latched."""
        deadline = self.bus.now() + self.startup_timeout
        while self.bus.ok() and self.bus.now() < deadline:
            with self.lock:
                if state in self.states:
                    break
            self.send_trigger(rosio.Pose(0.0, "", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)))
            self.sleep(1.0)
        with self.lock:
            self.assertIn(state, self.states, "exploration was never triggered")

    def wait_for_finish(self):
        self.wait_for(lambda: "FINISH" in self.states, self.mission_timeout, "FINISH state")

    def check_contacts(self, contacts):
        if self.contacts_topic:
            self.assertIsNotNone(contacts, "no message on %s" % self.contacts_topic)
            self.assertEqual(contacts, 0, "the robot collided with an obstacle")


def run(package, name, case):
    """The test as a node called ``name``_test: under rostest with ROS 1; with
    ROS 2 a program that ends with 0 when it passed."""
    MissionTest.bus = rosio.connect(name + "_test")
    if MissionTest.bus.version == 1:
        import rostest
        rostest.rosrun(package, name, case)
    else:
        suite = unittest.defaultTestLoader.loadTestsFromTestCase(case)
        passed = unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful()
        sys.exit(0 if passed else 1)
