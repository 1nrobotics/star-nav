#!/usr/bin/env python3
"""RViz under ROS 2 with the repository's ROS 1 configurations:

    python3 -B utils/star_nav_ros/test/test_rviz2.py

Under ROS 2 only (rviz2), on a display without a screen (Xvfb): rviz2 loads
each configuration as star_nav_ros.rviz rewrites it, with no class it does
not know, and takes the topics of the displays that are on, a latched one
as a latched one; and a launch file's RViz node is started that way. The
rewriting alone, without ROS, is test_rviz.py's.
"""

import glob
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2

from star_nav_ros import roslaunch, rviz

SHARE = get_package_share_directory("star_nav_bringup")
CONFIGS = sorted(glob.glob(os.path.join(SHARE, "config", "*.rviz")))
LEGGED = os.path.join(SHARE, "config", "star_nav_legged.rviz")
# The panel that starts the quadrotor's mission: not built for ROS 2
NOT_BUILT = {"rviz_gcs_plugin/GCSPanel"}
NAME = "rviz_under_test"


class Rviz2Test(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        # A display of its own: Xvfb picks a free number and writes it
        cls.screen = subprocess.Popen(
            ["Xvfb", "-displayfd", "1", "-screen", "0", "1280x800x24", "-nolisten", "tcp"],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        cls.env = dict(os.environ, DISPLAY=":%d" % int(cls.screen.stdout.readline()))
        cls.env.pop("XAUTHORITY", None)
        rclpy.init()
        cls.node = rclpy.create_node("rviz2_test")
        cls.folder = tempfile.mkdtemp(prefix="star_nav_rviz2_test_")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.screen.terminate()
        cls.screen.wait()

    def start(self, config, wait):
        """rviz2 with a configuration: (the process, the file it prints to)."""
        log = open(os.path.join(self.folder, "%s.%d.log" % (os.path.basename(config),
                                                           time.monotonic() * 1000)), "w+")
        proc = subprocess.Popen(
            [sys.executable, "-m", "star_nav_ros.rviz", "-d", config, "--wait", str(wait),
             "--", "--ros-args", "-r", "__node:=" + NAME],
            stdout=log, stderr=subprocess.STDOUT, env=self.env)
        self.addCleanup(self.stop, proc, log)
        return proc, log

    def stop(self, proc, log):
        """Stops rviz2; what it printed."""
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(20)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        if log.closed:
            return ""
        log.seek(0)
        text = log.read()
        log.close()
        return text

    def taken(self, topic):
        """rviz2's subscriptions to a topic."""
        return [i for i in self.node.get_subscriptions_info_by_topic(topic)
                if i.node_name == NAME]

    def wait_for(self, topics, proc, seconds=60.0):
        """Until rviz2 takes every one of the topics; those it does not."""
        end = time.monotonic() + seconds
        while True:
            missing = [t for t in topics if not self.taken(t)]
            if not missing or proc.poll() is not None or time.monotonic() > end:
                return missing
            rclpy.spin_once(self.node, timeout_sec=0.2)

    def test_rviz2_loads_each_configuration(self):
        self.assertTrue(CONFIGS)
        for config in CONFIGS:
            with open(config) as f:
                topics = rviz.topics_of(f.read())
            proc, log = self.start(config, wait=0)
            missing = self.wait_for(topics, proc)
            running = proc.poll() is None
            # A moment more: what it does not know of a view or a panel it
            # says after the displays
            end = time.monotonic() + 3.0
            while time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.2)
            printed = self.stop(proc, log)
            name = os.path.basename(config)
            self.assertTrue(running, "%s: rviz2 ended\n%s" % (name, printed))
            self.assertEqual(missing, [], "%s: topics not taken\n%s" % (name, printed))
            self.assertNotIn("[ERROR]", printed, name)
            left_out = {line.split(": ", 1)[1] for line in printed.splitlines()
                        if line.startswith("[rviz] left out")}
            self.assertTrue(left_out <= NOT_BUILT, "%s: %s" % (name, left_out))

    def test_a_topic_is_taken_as_it_is_sent(self):
        """The houses' walls are sent once, latched, before RViz starts:
        rviz2 asks for the last message there, and not of the terrain map,
        which is not latched (it would get nothing of it)."""
        latched = self.node.create_publisher(
            PointCloud2, "/map_generator/global_cloud",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        common = self.node.create_publisher(PointCloud2, "/terrain_map", 5)
        proc, log = self.start(LEGGED, wait=5)
        topics = ["/map_generator/global_cloud", "/terrain_map"]
        missing = self.wait_for(topics, proc)
        how = {t: [i.qos_profile.durability for i in self.taken(t)] for t in topics}
        printed = self.stop(proc, log)
        self.node.destroy_publisher(latched)
        self.node.destroy_publisher(common)
        self.assertEqual(missing, [], printed)
        self.assertEqual(how["/map_generator/global_cloud"], [DurabilityPolicy.TRANSIENT_LOCAL])
        self.assertEqual(how["/terrain_map"], [DurabilityPolicy.VOLATILE])

    def test_a_launch_files_rviz_is_rviz2(self):
        from launch import LaunchContext
        from launch.actions import ExecuteProcess
        from launch.utilities import perform_substitutions

        def commands(**args):
            launch = roslaunch.read(os.path.join(SHARE, "launch", "exploration_lite3.launch"),
                                    args)
            context = LaunchContext()
            return [[perform_substitutions(context, part) for part in action.cmd]
                    for action in roslaunch.actions(launch, self.folder)
                    if type(action) is ExecuteProcess]  # not a node, which is one too

        found = [c for c in commands(use_rviz="true", start_sim="false")
                 if "star_nav_ros.rviz" in c]
        self.assertEqual(len(found), 1)
        cmd = found[0]
        self.assertEqual(cmd[cmd.index("-d") + 1], LEGGED)
        # rviz2's own arguments: the node's name and its remappings
        rest = cmd[cmd.index("--") + 1:]
        self.assertIn("__node:=rviz", rest)
        self.assertIn("/mavros/local_position/odom:=/drone_0_visual_slam/odom", rest)
        self.assertEqual([c for c in commands(start_sim="false") if "star_nav_ros.rviz" in c],
                         [])


if __name__ == "__main__":
    unittest.main()
