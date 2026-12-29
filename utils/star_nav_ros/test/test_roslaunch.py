#!/usr/bin/env python3
"""Tests of star_nav_ros.roslaunch, the reader that starts the ROS 1 launch
files under ROS 2:

    python3 -B utils/star_nav_ros/test/test_roslaunch.py

Reads every robot's launch file and every test's, with the arguments the
tests and the documents use, and holds the result to roslaunch's own: the
same nodes, with the same arguments and remappings, and the same parameters
with the same values and types. Needs the ROS 1 environment (roslaunch, the
workspace's packages).
"""

import glob
import json
import os
import sys
import unittest

import roslaunch.config
import rospkg

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(HERE, "..", "python"))
from star_nav_ros import roslaunch as reader  # noqa: E402

PACKAGES = rospkg.RosPack()
# roscore's own, which roslaunch adds to every launch
CORE_PARAMS = ("/rosversion", "/rosdistro", "/run_id", "/roslaunch/")
ARGUMENTS = {
    "exploration_lite3.launch": [
        [], ["planner:=lite"], ["planner:=cmu", "world:=forest", "lidar:=mid360"],
        ["explore:=frontier", "viewer:=false", "start_sim:=false"],
        ["world:=rooms", "seed:=7", "explore:=frontier", "use_rviz:=true"],
        # Arguments of the file it includes with pass_all_args
        ["map_size_x:=30.0", "cmu_path_scale:=0.8", "use_sim_time:=false"]],
    "exploration_t1.launch": [[], ["planner:=lite"], ["explore:=frontier"]],
    "exploration_as2.launch": [[], ["planner:=lite"], ["world:=forest"]],
    "exploration_g1.launch": [[], ["planner:=lite"], ["world:=forest"], ["explore:=fetch", "seed:=3"]],
    "exploration_mujoco.launch": [
        [], ["sensor:=lidar"], ["explore:=frontier"], ["viewer:=false", "start_sim:=false"]],
    "exploration_sim.launch": [[], ["use_rviz:=false"]],
    "lite3_smoke.test": [[], ["planner:=lite"], ["world:=forest"]],
    "mujoco_smoke.test": [[], ["sensor:=lidar"]],
}


def launch_files():
    files = []
    for package in ("star_nav_bringup", "star_nav_console", "star_nav_lite"):
        folder = PACKAGES.get_path(package)
        files += glob.glob(os.path.join(folder, "launch", "*.launch"))
        files += glob.glob(os.path.join(folder, "test", "*.test"))
    return sorted(files)


def by_roslaunch(path, args):
    cfg = roslaunch.config.load_config_default([(path, list(args))], None, verbose=False)
    params = {k: p.value for k, p in cfg.params.items() if not k.startswith(CORE_PARAMS)}
    nodes = [n for n in cfg.nodes if n.package != "rosgraph" and n.type != "rosout"]
    return params, nodes, cfg.tests


def plain(node, ours):
    """A node as a tuple, roslaunch's or the reader's."""
    if ours:
        return (node.package, node.type, node.name, node.ns.rstrip("/") + "/", node.args,
                node.remaps, sorted(node.env.items()), node.required, node.output, node.prefix)
    return (node.package, node.type, node.name, node.namespace.rstrip("/") + "/", node.args,
            [tuple(r) for r in node.remap_args], sorted(tuple(e) for e in node.env_args),
            bool(node.required), node.output or "log", node.launch_prefix or "")


class ReaderTest(unittest.TestCase):

    def check(self, path, args):
        what = "%s %s" % (os.path.basename(path), " ".join(args))
        params, nodes, tests = by_roslaunch(path, args)
        ours = reader.read(path, dict(a.split(":=", 1) for a in args), find=PACKAGES.get_path)
        self.assertEqual(sorted(ours.params), sorted(params), what)
        for name, value in params.items():
            self.assertEqual(ours.params[name], value, "%s: %s" % (what, name))
            self.assertIs(type(ours.params[name]), type(value), "%s: %s" % (what, name))
        self.assertEqual([plain(n, True) for n in ours.nodes],
                         [plain(n, False) for n in nodes], what)
        self.assertEqual([plain(n, True)[:6] for n in ours.tests],
                         [(t.package, t.type, t.name, t.namespace.rstrip("/") + "/", t.args,
                           [tuple(r) for r in t.remap_args]) for t in tests], what)
        return ours

    def test_same_as_roslaunch(self):
        """Every launch and test file, with nothing given and with the
        arguments above."""
        files = launch_files()
        self.assertGreater(len(files), 10)
        count = 0
        for path in files:
            for args in ARGUMENTS.get(os.path.basename(path), [[]]):
                try:
                    by_roslaunch(path, args)
                except Exception:
                    # A file that needs an argument: roslaunch refuses it
                    # and so must the reader
                    with self.assertRaises(reader.LaunchError, msg=path):
                        reader.read(path, dict(a.split(":=", 1) for a in args),
                                    find=PACKAGES.get_path)
                    continue
                self.check(path, args)
                count += 1
        self.assertGreater(count, 15)

    def test_a_node_gets_its_own_parameters(self):
        path = os.path.join(PACKAGES.get_path("star_nav_bringup"), "launch",
                            "exploration_lite3.launch")
        environ = dict(os.environ, STAR_NAV_PARAMS="{cmu_waypoint_router: {clearance: 0.7}}")
        launch = reader.read(path, {}, find=PACKAGES.get_path, environ=environ)
        nodes = {n.name: n for n in launch.nodes}
        # Set outside the node, under its name: the node's own
        self.assertEqual(nodes["cmu_waypoint_router"].params["clearance"], 0.7)
        # A group in the name: nested, a dot under ROS 2
        self.assertEqual(nodes["exploration_node"].params["fsm"]["replan_time"], 0.05)
        self.assertEqual(nodes["exploration_node"].params["exploration"]["width"], 9.0)
        # Every parameter by its full name, as ROS 1's parameter server has
        # them: what belongs to no node, and each node's own
        self.assertEqual(launch.params["/planner/backend"], "cmu")
        self.assertEqual(launch.params["/use_sim_time"], True)
        self.assertEqual(launch.params["/robot/name"], "lite3")
        self.assertEqual(launch.params["/cmu_waypoint_router/clearance"], 0.7)
        self.assertEqual(launch.params["/exploration_node/exploration/width"], 9.0)
        # As it is sent under ROS 2
        self.assertEqual(json.loads(json.dumps(launch.params)), launch.params)

    def test_what_it_refuses(self):
        path = os.path.join(PACKAGES.get_path("star_nav_bringup"), "launch",
                            "exploration_lite3.launch")
        with self.assertRaises(reader.LaunchError):
            reader.read(path, {"planner": "ego"}, find=PACKAGES.get_path)  # legged:ego
        with self.assertRaises(reader.LaunchError):
            reader.read(os.path.join(PACKAGES.get_path("star_nav_bringup"), "launch",
                                     "exploration_ground.launch"), {}, find=PACKAGES.get_path)

    def test_arguments(self):
        path = os.path.join(PACKAGES.get_path("star_nav_bringup"), "launch",
                            "exploration_lite3.launch")
        args = {name: default for name, default, _ in reader.arguments(path)}
        self.assertEqual(args["planner"], "auto")
        self.assertEqual(args["world"], "house")

    def test_the_arguments_given_under_ros_2(self):
        """What ros2 launch was given, for the reader: not an argument at
        the file's default; one the file does not declare too, for a file
        it includes with pass_all_args."""
        path = os.path.join(PACKAGES.get_path("star_nav_bringup"), "launch",
                            "exploration_lite3.launch")
        declared = reader.arguments(path)
        self.assertNotIn("map_size_x", [name for name, _, _ in declared])
        given = reader.given_arguments(declared, {
            "planner": "auto", "world": "forest", "start_sim": "false", "map_size_x": "30.0"})
        self.assertEqual(given, {"world": "forest", "start_sim": "false", "map_size_x": "30.0"})
        launch = reader.read(path, given, find=PACKAGES.get_path)
        router = [n for n in launch.nodes if n.name == "cmu_waypoint_router"][0]
        self.assertEqual(router.params["map_size_x"], 30.0)


if __name__ == "__main__":
    unittest.main()
