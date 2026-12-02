"""What the mission tests share (sim_smoke_test.py, frontier_smoke_test.py).

Both trigger an exploration, wait for FINISH on /exploration/state, read the
explorer's log for problems and, with ~contacts_topic set (MuJoCo simulator),
check that the robot never touched an obstacle.
"""

import threading
import unittest

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Log
from std_msgs.msg import String, UInt32


class MissionTest(unittest.TestCase):
    EXPLORER = None  # name of the node whose log is read
    PROBLEMS = ("TIMEOUT",)  # a log line with one of these fails the mission
    MISSION_TIMEOUT = 180.0  # default of ~mission_timeout (s)

    def setUp(self):
        """Subscribes; a test sets what its odom_cb writes before calling it."""
        self.lock = threading.Lock()
        self.states = []
        self.problems = []
        self.contacts = None

        self.odom_topic = rospy.get_param("~odom_topic", "/drone_0_visual_slam/odom")
        self.startup_timeout = rospy.get_param("~startup_timeout", 60.0)
        self.settle_time = rospy.get_param("~settle_time", 5.0)
        self.mission_timeout = rospy.get_param("~mission_timeout", self.MISSION_TIMEOUT)
        self.contacts_topic = rospy.get_param("~contacts_topic", "")

        rospy.Subscriber("/exploration/state", String, self.state_cb, queue_size=100)
        rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb, queue_size=10)
        # /rosout, not /rosout_agg: rostest runs no rosout node to aggregate.
        rospy.Subscriber("/rosout", Log, self.log_cb, queue_size=100)
        self.trigger_pub = rospy.Publisher("/exploration/trigger", PoseStamped, queue_size=1)
        if self.contacts_topic:
            rospy.Subscriber(self.contacts_topic, UInt32, self.contacts_cb, queue_size=10)

    def state_cb(self, msg):
        # The state is republished periodically; keep transitions only.
        with self.lock:
            if not self.states or self.states[-1] != msg.data:
                self.states.append(msg.data)

    def odom_cb(self, msg):
        raise NotImplementedError

    def contacts_cb(self, msg):
        with self.lock:
            self.contacts = msg.data

    def log_cb(self, msg):
        if msg.name != self.EXPLORER:
            return
        with self.lock:
            if any(word in msg.msg for word in self.PROBLEMS):
                self.problems.append(msg.msg)
            else:
                self.log_line(msg.msg)

    def log_line(self, text):
        """A line of the explorer's log that is no problem (the lock is held)."""

    def wait_for(self, predicate, timeout, what):
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        rate = rospy.Rate(10)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            with self.lock:
                if predicate():
                    return
            rate.sleep()
        self.fail("Timed out after %.0f s waiting for %s" % (timeout, what))

    def wait_for_explorer(self):
        rospy.wait_for_message(self.odom_topic, Odometry, timeout=self.startup_timeout)
        self.wait_for(lambda: self.trigger_pub.get_num_connections() > 0,
                      self.startup_timeout, "%s to subscribe to the trigger" % self.EXPLORER)
        # Give the planner time to receive the map before the first goal arrives.
        rospy.sleep(self.settle_time)

    def trigger(self, state):
        """Publishes the trigger until ``state`` is seen; it is not latched."""
        deadline = rospy.Time.now() + rospy.Duration(self.startup_timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            with self.lock:
                if state in self.states:
                    break
            self.trigger_pub.publish(PoseStamped())
            rospy.sleep(1.0)
        with self.lock:
            self.assertIn(state, self.states, "exploration was never triggered")

    def wait_for_finish(self):
        self.wait_for(lambda: "FINISH" in self.states, self.mission_timeout, "FINISH state")

    def check_contacts(self, contacts):
        if self.contacts_topic:
            self.assertIsNotNone(contacts, "no message on %s" % self.contacts_topic)
            self.assertEqual(contacts, 0, "the robot collided with an obstacle")
