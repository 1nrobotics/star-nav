"""The bus under ROS 1 (rospy)."""

import time

import rospy

from star_nav_lite.rosio import convert


class Ros1Bus:
    version = 1
    threads = True

    def __init__(self, name):
        rospy.init_node(name)
        self.name = rospy.get_name()
        self._log = {"info": rospy.loginfo, "warn": rospy.logwarn, "error": rospy.logerr}

    def argv(self):
        return rospy.myargv()[1:]

    def param(self, name, default):
        return rospy.get_param("~" + name, default)

    def global_param(self, name, default):
        return rospy.get_param(name, default)

    def now(self):
        return rospy.get_time()

    def subscribe(self, kind, topic, callback, sensor=False, latched=False, newest=False):
        """sensor, newest: only the newest message counts (odometry, scans;
        a terrain map): one way to subscribe here, two under ROS 2. latched:
        nothing to ask for, rospy hands a latched topic's last message over."""
        rospy.Subscriber(topic, convert.msg_class(kind),
                         lambda msg: callback(convert.from_msg(kind, msg)),
                         queue_size=1 if sensor or newest else 10, buff_size=2 ** 24,
                         tcp_nodelay=True)

    def advertise(self, kind, topic, latched=False):
        """latched: who subscribes later still gets the last message."""
        pub = rospy.Publisher(topic, convert.msg_class(kind), queue_size=5, latch=latched,
                              tcp_nodelay=True)
        return lambda value: pub.publish(convert.to_msg(kind, value))

    def timer(self, period, callback):
        rospy.Timer(rospy.Duration(period), lambda _event: callback())

    def log(self, text, level="info"):
        self._log[level](text)

    def ok(self):
        return not rospy.is_shutdown()

    def wait(self, seconds):
        """rospy's threads are at work meanwhile."""
        time.sleep(seconds)

    def spin(self, until=None):
        """Until ROS shuts down, or until() is true."""
        while not rospy.is_shutdown() and not (until and until()):
            time.sleep(0.05)
