"""The bus under ROS 2 (rclpy)."""

import json
import signal
import sys
import threading
import time

import rclpy
import rclpy.utilities
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions

from star_nav_lite.rosio import PARAMS_TOPIC, convert, param_of


def _name(topic):
    """rospy's private name (~state) as ROS 2 writes it (~/state)."""
    return "~/" + topic[1:] if topic.startswith("~") and not topic.startswith("~/") else topic


class Ros2Bus:
    version = 2
    threads = True

    def __init__(self, name):
        # Ctrl-C and SIGTERM end spin() in its own time: rclpy's handlers
        # shut ROS down under a running callback, and under "ros2 launch" a
        # Ctrl-C comes twice (from the terminal and from launch)
        self._stop = False
        rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
        if threading.current_thread() is threading.main_thread():
            for sig in (signal.SIGINT, signal.SIGTERM):
                signal.signal(sig, self._on_signal)
        # A parameter given on the command line or in a launch file exists
        # with the type it was given with; the others are declared in param()
        self.node = Node(name, automatically_declare_parameters_from_overrides=True)
        self.name = self.node.get_fully_qualified_name()
        self._keep = []  # rclpy drops what nothing refers to
        # A node's own threads send too (the console's calls)
        self._sending = threading.Lock()
        # What the launch files set, by full names: for global_param()
        self._launch_params = {}
        self.subscribe("string", PARAMS_TOPIC, self._on_launch_params, latched=True)

    def argv(self):
        return rclpy.utilities.remove_ros_args(sys.argv)[1:]

    def param(self, name, default):
        if not self.node.has_parameter(name):
            if default is None or (isinstance(default, (list, tuple)) and not default):
                return default  # nothing to declare: it has no type
            self.node.declare_parameter(name, default)
        return self.node.get_parameter(name).value

    def _on_launch_params(self, text):
        try:
            params = json.loads(text)
        except ValueError:
            return
        if isinstance(params, dict):
            # A new dictionary: global_param() may be reading the old one
            self._launch_params = dict(self._launch_params, **params)

    def global_param(self, name, default):
        return param_of(self._launch_params, name, default)

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def subscribe(self, kind, topic, callback, sensor=False, latched=False, newest=False):
        """sensor: only the newest message counts (odometry, scans). Best
        effort, which takes from reliable and best-effort publishers both.
        latched: the last message of a latched topic, sent before this
        subscribed; takes nothing from a publisher that is not latched.
        newest: only the newest message counts, and it has to arrive: a
        topic that a node of ours sends reliably (a terrain map). A message
        of megabytes travels in pieces, and best effort drops all of it when
        one piece is lost: of the terrain maps of a Lite3 mission (1.3 to
        3.7 MB, ten a second) one in 16 reached a best-effort subscriber and
        every one a reliable one."""
        qos = (QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT) if sensor
               else QoSProfile(depth=1 if newest else 10))
        if latched:
            qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._keep.append(self.node.create_subscription(
            convert.msg_class(kind), _name(topic),
            lambda msg: callback(convert.from_msg(kind, msg)), qos))

    def advertise(self, kind, topic, latched=False):
        """latched: who subscribes later still gets the last message."""
        qos = QoSProfile(depth=1 if latched else 5)
        if latched:
            qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        pub = self.node.create_publisher(convert.msg_class(kind), _name(topic), qos)
        self._keep.append(pub)

        def send(value):
            msg = convert.to_msg(kind, value)
            with self._sending:
                pub.publish(msg)
        return send

    def timer(self, period, callback):
        self._keep.append(self.node.create_timer(period, callback))

    def log(self, text, level="info"):
        # A line of its own for each: rclpy refuses a call that logs with
        # another severity than the same line did before
        logger = self.node.get_logger()
        if level == "error":
            logger.error(text)
        elif level == "warn":
            logger.warning(text)
        else:
            logger.info(text)

    def _on_signal(self, _signal, _frame):
        self._stop = True

    def ok(self):
        return rclpy.ok() and not self._stop

    def wait(self, seconds):
        """The node's callbacks run meanwhile; ROS stays up afterwards."""
        end = time.monotonic() + seconds
        try:
            while self.ok() and time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=max(end - time.monotonic(), 0.0))
        except ExternalShutdownException:
            self._stop = True

    def spin(self, until=None):
        """Until ROS shuts down, a signal asks to stop, or until() is true."""
        try:
            while self.ok() and not (until and until()):
                rclpy.spin_once(self.node, timeout_sec=0.05)
        except ExternalShutdownException:
            pass
        finally:
            self._stop = True
            rclpy.try_shutdown()
