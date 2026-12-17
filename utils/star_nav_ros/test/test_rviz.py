#!/usr/bin/env python3
"""Tests of star_nav_ros.rviz, which rewrites an RViz configuration written
under ROS 1 for rviz2:

    python3 -B utils/star_nav_ros/test/test_rviz.py

Without ROS: the rewriting only, on small configurations and on the
repository's own. That rviz2 loads what comes out is test_rviz2.py's, under
ROS 2.
"""

import glob
import os
import sys
import unittest

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(HERE, "..", "python"))
from star_nav_ros import rviz  # noqa: E402

CONFIGS = sorted(glob.glob(os.path.join(REPO, "star_nav_bringup", "config", "*.rviz")))

SMALL = """
Panels:
  - Class: rviz/Displays
    Name: Displays
  - Class: rviz_gcs_plugin/GCSPanel
    Name: GCS Control
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz/Grid
      Enabled: true
      Name: Grid
    - Class: rviz/Group
      Displays:
        - Class: rviz/PointCloud2
          Color: 29; 108; 212
          Enabled: true
          Name: map
          Queue Size: 10
          Topic: /map
          Unreliable: false
        - Class: rviz/Marker
          Enabled: true
          Marker Topic: /goal
          Name: goal
          Queue Size: 100
        - Class: rviz/Image
          Enabled: false
          Image Topic: /depth
          Name: depth
          Queue Size: 2
          Transport Hint: raw
          Unreliable: true
      Enabled: true
      Name: robot
    - Class: rviz/Group
      Displays:
        - Class: rviz/Path
          Enabled: true
          Name: old
          Topic: /old_path
      Enabled: false
      Name: off
  Tools:
    - Class: rviz/SetGoal
      Topic: /move_base_simple/goal
  Views:
    Current:
      Class: rviz/Orbit
"""


def classes(item):
    if isinstance(item, dict):
        return ([item["Class"]] if item.get("Class") else []) + [
            c for v in item.values() for c in classes(v)]
    if isinstance(item, list):
        return [c for v in item for c in classes(v)]
    return []


def displays(item):
    """Every display of a configuration, by its name."""
    out = {}
    for d in item if isinstance(item, list) else []:
        out[d["Name"]] = d
        out.update(displays(d.get("Displays")))
    return out


class RvizTest(unittest.TestCase):

    def converted(self, **more):
        text, left_out = rviz.convert(SMALL, **more)
        return yaml.safe_load(text), left_out

    def test_the_classes_are_ros_2s(self):
        config, _ = self.converted()
        self.assertEqual(sorted(set(classes(config))), [
            "rviz_common/Displays", "rviz_common/Group", "rviz_default_plugins/Grid",
            "rviz_default_plugins/Image", "rviz_default_plugins/Marker",
            "rviz_default_plugins/Orbit", "rviz_default_plugins/Path",
            "rviz_default_plugins/PointCloud2", "rviz_default_plugins/SetGoal",
            "rviz_gcs_plugin/GCSPanel"])

    def test_a_class_of_a_package_that_is_not_there_is_left_out(self):
        config, left_out = self.converted(have=lambda package: False)
        self.assertEqual(left_out, ["rviz_gcs_plugin/GCSPanel"])
        self.assertEqual([p["Name"] for p in config["Panels"]], ["Displays"])
        config, left_out = self.converted(have=lambda package: package == "rviz_gcs_plugin")
        self.assertEqual(left_out, [])
        self.assertEqual(len(config["Panels"]), 2)

    def test_a_topic_carries_how_it_is_taken(self):
        config, _ = self.converted()
        shown = displays(config["Visualization Manager"]["Displays"])
        self.assertEqual(shown["map"]["Topic"], {
            "Depth": 10, "Durability Policy": "Volatile", "History Policy": "Keep Last",
            "Reliability Policy": "Reliable", "Value": "/map"})
        # A marker's and an image's topic are "Topic" too
        self.assertEqual(shown["goal"]["Topic"]["Value"], "/goal")
        self.assertEqual(shown["goal"]["Topic"]["Depth"], 100)
        self.assertEqual(shown["depth"]["Topic"]["Value"], "/depth")
        self.assertEqual(shown["depth"]["Topic"]["Reliability Policy"], "Best Effort")
        for display in shown.values():
            for key in ("Marker Topic", "Image Topic", "Queue Size", "Unreliable",
                        "Transport Hint"):
                self.assertNotIn(key, display)
        # What is not the topic's stays
        self.assertEqual(shown["map"]["Color"], "29; 108; 212")
        self.assertEqual(config["Visualization Manager"]["Tools"][0]["Topic"]["Value"],
                         "/move_base_simple/goal")

    def test_a_topic_is_taken_as_it_is_sent(self):
        sent = {"/map": (rviz.LATCHED, rviz.RELIABLE), "/goal": (rviz.VOLATILE, rviz.BEST_EFFORT)}
        config, _ = self.converted(how=lambda topic: sent.get(topic, (rviz.VOLATILE,
                                                                       rviz.RELIABLE)))
        shown = displays(config["Visualization Manager"]["Displays"])
        self.assertEqual(shown["map"]["Topic"]["Durability Policy"], "Transient Local")
        self.assertEqual(shown["map"]["Topic"]["Reliability Policy"], "Reliable")
        self.assertEqual(shown["goal"]["Topic"]["Durability Policy"], "Volatile")
        self.assertEqual(shown["goal"]["Topic"]["Reliability Policy"], "Best Effort")
        self.assertEqual(shown["old"]["Topic"]["Durability Policy"], "Volatile")

    def test_the_topics_are_those_of_the_displays_that_are_on(self):
        """Not a display that is off, nor one in a group that is off, nor a
        tool's."""
        self.assertEqual(rviz.topics_of(SMALL), ["/goal", "/map"])

    def test_what_is_no_configuration_is_refused(self):
        for text in ("", "a: 1", "- 1"):
            with self.assertRaises(ValueError):
                rviz.convert(text)

    def test_the_repositorys_configurations(self):
        self.assertTrue(CONFIGS)
        for path in CONFIGS:
            with open(path) as f:
                text = f.read()
            converted, left_out = rviz.convert(text, have=lambda package: False)
            config = yaml.safe_load(converted)
            for name in classes(config):
                self.assertIn(name.split("/")[0], ("rviz_common", "rviz_default_plugins"),
                              "%s: %s" % (os.path.basename(path), name))
            self.assertTrue(set(left_out) <= {"rviz_gcs_plugin/GCSPanel"}, left_out)
            before = displays(yaml.safe_load(text)["Visualization Manager"]["Displays"])
            after = displays(config["Visualization Manager"]["Displays"])
            self.assertEqual(sorted(before), sorted(after))
            for name, display in after.items():
                was = [before[name][k] for k in rviz.TOPIC_KEYS if k in before[name]]
                if was:
                    self.assertEqual(display["Topic"]["Value"], was[0], name)
            self.assertTrue(rviz.topics_of(text))
            self.assertEqual(config["Visualization Manager"]["Global Options"]["Fixed Frame"],
                             "world")


if __name__ == "__main__":
    unittest.main()
