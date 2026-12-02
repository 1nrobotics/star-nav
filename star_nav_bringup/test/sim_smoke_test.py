#!/usr/bin/env python3
"""End-to-end smoke test for the waypoint exploration simulation.

Triggers exploration and checks that the mission reaches FINISH, visits the
expected number of waypoints without timeouts, and that the path covers the
exploration area. It is the test of every robot (docs/TESTING.md lists what
each one must show). With ~contacts_topic set (MuJoCo simulator), it also
checks that the robot never touched an obstacle; with ~min_peak_height, that
a walking robot got onto the platform. With ~obstacles_topic set (the
quadrotor in MuJoCo), it also checks the sensor cloud and EGO's map against
the true world (map_accuracy.py).
"""

import rospy
import rostest

from map_accuracy import MapAccuracyMonitor
from mission_test import MissionTest

PKG = "star_nav_bringup"


class SimSmokeTest(MissionTest):
    EXPLORER = "/exploration_node"

    def setUp(self):
        self.min_xy = [float("inf"), float("inf")]
        self.max_xy = [float("-inf"), float("-inf")]
        self.peak_height = -1e9
        super().setUp()

        self.expected_waypoints = rospy.get_param("~expected_waypoints", 12)
        self.width = rospy.get_param("~exploration_width", 9.0)
        self.height = rospy.get_param("~exploration_height", 9.0)
        self.coverage_ratio = rospy.get_param("~coverage_ratio", 0.8)
        # The robot must get this high at least once (e.g. onto a platform);
        # off by default.
        self.min_peak_height = rospy.get_param("~min_peak_height", -1e9)

        self.accuracy = None
        obstacles_topic = rospy.get_param("~obstacles_topic", "")
        if obstacles_topic:
            self.accuracy = MapAccuracyMonitor(
                obstacles_topic,
                rospy.get_param("~map_topic", "/drone_0_ego_planner_node/grid_map/occupancy_inflate"),
                self.odom_topic,
                cloud_topic=rospy.get_param("~sensor_cloud_topic", ""),
                # Inflated voxels lie up to ~sqrt(3) x the inflation from the
                # surface: 0.45 m suits 0.2 m inflation.
                phantom_tol=rospy.get_param("~phantom_tol", 0.45))
            self.max_cloud_error_ratio = rospy.get_param("~max_cloud_error_ratio", 0.001)
            self.max_phantom_ratio = rospy.get_param("~max_phantom_ratio", 0.01)
            self.min_map_recall = rospy.get_param("~min_map_recall", -1.0)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        with self.lock:
            self.min_xy = [min(self.min_xy[0], p.x), min(self.min_xy[1], p.y)]
            self.max_xy = [max(self.max_xy[0], p.x), max(self.max_xy[1], p.y)]
            self.peak_height = max(self.peak_height, p.z)

    def test_exploration_mission(self):
        self.wait_for_explorer()
        self.trigger("GENERATE_WAYPOINTS")
        with self.lock:
            self.min_xy = [float("inf"), float("inf")]
            self.max_xy = [float("-inf"), float("-inf")]
        if self.accuracy:
            self.accuracy.start()

        self.wait_for_finish()

        with self.lock:
            reached = self.states.count("EXEC_WAYPOINT")
            span_x = self.max_xy[0] - self.min_xy[0]
            span_y = self.max_xy[1] - self.min_xy[1]
            problems = list(self.problems)
            contacts = self.contacts
            peak = self.peak_height
        rospy.loginfo("[sim_smoke] waypoints=%d span=(%.2f, %.2f) problems=%d contacts=%s peak_z=%.2f",
                      reached, span_x, span_y, len(problems), contacts, peak)
        self.assertGreaterEqual(peak, self.min_peak_height, "never got high enough")
        self.assertEqual(problems, [], "exploration reported: %s" % problems)
        self.assertEqual(reached, self.expected_waypoints, "unexpected number of waypoints")
        self.assertGreaterEqual(span_x, self.coverage_ratio * self.width, "x coverage too small")
        self.assertGreaterEqual(span_y, self.coverage_ratio * self.height, "y coverage too small")
        self.check_contacts(contacts)
        if self.accuracy:
            self.check_accuracy(self.accuracy.stop())

    def check_accuracy(self, s):
        rospy.loginfo("[sim_smoke] map accuracy: %s", s)
        self.assertGreater(s["voxels"], 0, "no planner map received")
        phantom_ratio = float(s["phantoms"]) / s["voxels"]
        self.assertLessEqual(phantom_ratio, self.max_phantom_ratio,
                             "map has occupied voxels away from any obstacle")
        if self.accuracy.cloud_topic:
            self.assertGreater(s["cloud_points"], 0, "no sensor cloud received")
            bad_ratio = float(s["cloud_bad"]) / s["cloud_points"]
            self.assertLessEqual(bad_ratio, self.max_cloud_error_ratio,
                                 "sensor points off the obstacle surfaces (max %.3f m)"
                                 % s["cloud_max"])
        if self.min_map_recall >= 0:
            self.assertGreater(s["pillars"], 0, "no pillars passed near the drone")
            recall = float(s["pillars_seen"]) / s["pillars"]
            self.assertGreaterEqual(recall, self.min_map_recall,
                                    "pillars near the drone missing from the map")


if __name__ == "__main__":
    rospy.init_node("sim_smoke_test")
    rostest.rosrun(PKG, "sim_smoke", SimSmokeTest)
