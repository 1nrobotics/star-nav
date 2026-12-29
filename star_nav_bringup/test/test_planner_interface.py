#!/usr/bin/env python3
"""Tests of the planner interface (launch/planner.xml), without starting ROS:

    python3 -B star_nav_bringup/test/test_planner_interface.py

Loads each robot's launch file the way roslaunch does (under ROS 2: with
what starts the launch files there, star_nav_ros.roslaunch) and checks which
planner it would start, that the planner is wired to the robot's topics,
that it is given the robot's sizes (config/robots/<robot>.yaml, written from
the robot's module in the simulator), and that a walking robot uses nothing
of the quadrotor's simulator and RViz panel (utils/uav_simulator,
utils/rviz_gcs_plugin).
Needs the ROS environment (roslaunch or star_nav_ros, the workspace's
packages).
"""

import glob
import math
import os
import re
import unittest

import yaml

ROS2 = os.environ.get("ROS_VERSION") == "2"
if ROS2:
    from ament_index_python.packages import get_package_share_directory
    from star_nav_ros import roslaunch as reader
else:
    import roslaunch.config

LAUNCH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "launch")
EGO = {"drone_0_ego_planner_node", "drone_0_traj_server"}
CMU = {"terrainAnalysis", "localPlanner", "pathFollower", "cmu_turn_guard",
       "cmu_waypoint_router"}
LITE = {"lite_nav"}
# backend -> its nodes
NODES = {"ego": EGO, "cmu": CMU, "lite": LITE}
# robot type -> its planner, and the planners it runs when asked for by name
PLANNERS = {"aerial": "ego", "legged": "cmu"}
BY_NAME = {"aerial": ["ego"], "legged": ["cmu", "lite"]}
ROBOTS = {"sim": "aerial", "mujoco": "aerial", "lite3": "legged", "t1": "legged",
          "as2": "legged", "g1": "legged"}
COMMAND = {"ego": "position", "cmu": "velocity", "lite": "velocity"}
# launch file -> the robot's description (the simulator's robots; "sim" is
# EGO-Planner's own simulator, which has none)
DESCRIPTIONS = {"mujoco": "quadrotor", "lite3": "lite3", "t1": "t1", "as2": "as2",
                "g1": "g1"}
ROBOTS_DIR = os.path.join(LAUNCH, "..", "config", "robots")
UTILS = os.path.join(LAUNCH, "..", "..", "utils")
# Used by the quadrotor's launch files only
QUADROTOR_ONLY = [os.path.join(UTILS, "uav_simulator"), os.path.join(UTILS, "rviz_gcs_plugin")]
PLANNER_XML = os.path.join(LAUNCH, "planner.xml")
PLANNER_ARGS = ["drone_id:=0", "odom_topic:=odom", "map_size_x:=50", "map_size_y:=50",
                "map_size_z:=5", "max_vel:=1", "max_acc:=1", "obstacles_inflation:=0.2",
                "cx:=320", "cy:=240", "fx:=387", "fy:=387"]


def lite_settings():
    """The names of the lite planner's settings: the keys of its example
    file (planner/lite/config/example.yaml), which its own tests hold to
    what the planner takes."""
    with open(os.path.join(LAUNCH, "..", "..", "planner", "lite", "config", "example.yaml")) as f:
        return set(yaml.safe_load(f))


LITE_SETTINGS = lite_settings()


def load(path, args):
    if ROS2:
        return reader.read(path, dict(a.split(":=", 1) for a in args))
    return roslaunch.config.load_config_default([(path, list(args))], None, verbose=False)


class Launch:
    """What ``roslaunch exploration_<robot>.launch args`` would start, or
    another launch file by its name."""

    def __init__(self, robot, *args):
        name = robot if robot.endswith(".launch") else "exploration_%s.launch" % robot
        cfg = load(os.path.join(LAUNCH, name), args)
        self.nodes = {n.name: n for n in cfg.nodes}
        self.params = dict(cfg.params) if ROS2 else {k: p.value for k, p in cfg.params.items()}

    def remaps(self, node):
        return dict(self.nodes[node].remaps if ROS2 else self.nodes[node].remap_args)

    def under(self, ns):
        """The parameters below a namespace, by their names in it."""
        return {k[len(ns):]: v for k, v in self.params.items() if k.startswith(ns)}


class PlannerInterfaceTest(unittest.TestCase):

    def check_backend(self, launch, backend, robot_type):
        """Exactly one planner runs, and says which it is."""
        names = set(launch.nodes)
        self.assertEqual(names & set().union(*NODES.values()), NODES[backend])
        self.assertEqual(launch.params["/planner/backend"], backend)
        self.assertEqual(launch.params["/planner/robot_type"], robot_type)
        self.assertEqual(launch.params["/planner/command"], COMMAND[backend])

    def test_each_robot_type_gets_its_planner(self):
        for robot, robot_type in ROBOTS.items():
            planner = PLANNERS[robot_type]
            with self.subTest(robot=robot):
                self.check_backend(Launch(robot), planner, robot_type)
            if robot_type == "legged":  # asked for by name
                for planner in BY_NAME[robot_type]:
                    with self.subTest(robot=robot, planner=planner):
                        self.check_backend(Launch(robot, "planner:=" + planner), planner,
                                           robot_type)

    def test_a_planner_the_robot_cannot_use_is_refused(self):
        # The EGO planner plans a quadrotor's flight: not for the walking robots.
        for robot in ("lite3", "t1", "as2", "g1"):
            with self.assertRaisesRegex(Exception, "legged:ego"):
                Launch(robot, "planner:=ego")
        with self.assertRaisesRegex(Exception, "legged:rrt"):
            Launch("lite3", "planner:=rrt")
        # The cmu backend is the ground version of CMU's planner: not for
        # the quadrotor.
        with self.assertRaisesRegex(Exception, "aerial:cmu"):
            load(PLANNER_XML, PLANNER_ARGS + ["robot_type:=aerial", "planner:=cmu"])
        # The lite planner steers a robot on the floor.
        with self.assertRaisesRegex(Exception, "aerial:lite"):
            load(PLANNER_XML, PLANNER_ARGS + ["robot_type:=aerial", "planner:=lite"])
        with self.assertRaisesRegex(Exception, "wheeled:auto"):
            load(PLANNER_XML, PLANNER_ARGS + ["robot_type:=wheeled"])
        # The CMU planner's terrain analysis takes lidar scans, and so does
        # the lite planner's height map.
        with self.assertRaisesRegex(Exception, "cmu:depth"):
            load(PLANNER_XML, PLANNER_ARGS + ["robot_type:=legged", "sensor:=depth"])
        with self.assertRaisesRegex(Exception, "lite:depth"):
            load(PLANNER_XML, PLANNER_ARGS + ["robot_type:=legged", "planner:=lite",
                                              "sensor:=depth"])
        for planner in BY_NAME["legged"]:
            load(PLANNER_XML, PLANNER_ARGS + ["robot_type:=legged", "planner:=" + planner,
                                              "sensor:=lidar"])

    def test_planners_take_the_same_goal_and_odometry(self):
        odom = "/drone_0_visual_slam/odom"
        ego = Launch("mujoco", "sensor:=lidar")
        cmu = Launch("lite3")
        self.assertEqual(ego.remaps("drone_0_ego_planner_node")["~odom_world"], odom)
        self.assertEqual(cmu.remaps("localPlanner")["/state_estimation"], odom)
        self.assertEqual(cmu.remaps("cmu_waypoint_router")["goal"], "/move_base_simple/goal")
        for launch in (ego, cmu):
            self.assertEqual(launch.remaps("mujoco_bridge")["odom"], odom)
        # The lidar's scans, and the command to the simulator
        self.assertEqual(ego.remaps("drone_0_ego_planner_node")["~grid_map/cloud"],
                         ego.remaps("mujoco_bridge")["lidar_cloud"])
        self.assertEqual(ego.remaps("drone_0_traj_server")["/position_cmd"],
                         ego.remaps("mujoco_bridge")["pos_cmd"])
        self.assertEqual(cmu.remaps("localPlanner")["/registered_scan"],
                         cmu.remaps("mujoco_bridge")["lidar_cloud"])
        self.assertEqual(cmu.remaps("mujoco_bridge")["cmd_vel"], "/cmd_vel")
        # The path follower's command reaches the robot through the turn guard.
        planned = cmu.remaps("pathFollower")["/cmd_vel"]
        self.assertNotEqual(planned, "/cmd_vel")
        self.assertEqual(cmu.remaps("cmu_turn_guard")["cmd_planned"], planned)
        self.assertEqual(cmu.remaps("cmu_turn_guard")["cmd_vel"], "/cmd_vel")
        self.assertEqual(cmu.remaps("cmu_turn_guard")["odom"], odom)
        # The lite planner: one node, on the same topics
        lite = Launch("lite3", "planner:=lite")
        nav, bridge = lite.remaps("lite_nav"), lite.remaps("mujoco_bridge")
        self.assertEqual(nav["odom"], odom)
        self.assertEqual(bridge["odom"], odom)
        self.assertEqual(nav["cloud"], bridge["lidar_cloud"])
        self.assertEqual(nav["goal"], "/move_base_simple/goal")
        self.assertEqual(nav["cmd_vel"], bridge["cmd_vel"])
        # A person's command, as the cmu backend's turn guard takes it
        guard = cmu.remaps("cmu_turn_guard")
        self.assertEqual(nav["cmd_manual"], guard["cmd_manual"])
        self.assertEqual(nav["manual_blocked"], guard["manual_blocked"])
        # Its route where the viewer and the recorder take a route from
        self.assertEqual(nav["route"], bridge["route_path"])

    def test_a_planner_on_odometry_from_elsewhere(self):
        """navigation_ground.launch: the planner alone, on a SLAM's topics
        and frame."""
        odom, cloud = "/star_slam/local_odometry", "/star_slam/local_cloud"
        for planner in BY_NAME["legged"]:
            with self.subTest(planner=planner):
                launch = Launch("navigation_ground.launch", "planner:=" + planner,
                                "map_center_x:=5", "odom_timeout:=0.4")
                self.check_backend(launch, planner, "legged")
                self.assertEqual(set(launch.nodes), NODES[planner])
                node = {"cmu": "cmu_waypoint_router", "lite": "lite_nav"}[planner]
                self.assertEqual(launch.params["/%s/map_center_x" % node], 5)
                guard = {"cmu": "cmu_turn_guard", "lite": "lite_nav"}[planner]
                self.assertEqual(launch.params["/%s/odom_timeout" % guard], 0.4)
        cmu = Launch("navigation_ground.launch", "planner:=cmu")
        for node in ("terrainAnalysis", "localPlanner", "pathFollower"):
            self.assertEqual(cmu.remaps(node)["/state_estimation"], odom)
        for node in ("terrainAnalysis", "localPlanner"):
            self.assertEqual(cmu.remaps(node)["/registered_scan"], cloud)
        for node in ("cmu_turn_guard", "cmu_waypoint_router"):
            self.assertEqual(cmu.remaps(node)["odom"], odom)
        lite = Launch("navigation_ground.launch", "planner:=lite")
        self.assertEqual(lite.remaps("lite_nav")["odom"], odom)
        self.assertEqual(lite.remaps("lite_nav")["cloud"], cloud)
        self.assertEqual(lite.params["/lite_nav/frame"], "local")
        # Its robot is the Lite3 of exploration_lite3.launch, the map and the
        # frame aside
        for planner, nodes in (("cmu", NODES["cmu"]), ("lite", NODES["lite"])):
            here = Launch("navigation_ground.launch", "planner:=" + planner).params
            there = Launch("lite3", "planner:=" + planner).params
            for key, value in here.items():
                if key.split("/")[1] in nodes and key != "/lite_nav/frame":
                    self.assertEqual(value, there[key], key)

    def test_the_goal_ahead_is_asked_for(self):
        launch = Launch("navigation_ground.launch", "goal_ahead:=2.5")
        self.assertEqual(launch.params["/goal_ahead/distance"], 2.5)
        self.assertEqual(launch.remaps("goal_ahead")["odom"], "/star_slam/local_odometry")
        self.assertEqual(launch.remaps("goal_ahead")["goal"], "/move_base_simple/goal")
        for robot in ("lite3", "t1"):
            self.assertNotIn("goal_ahead", Launch(robot).nodes)

    def test_a_backend_is_one_launch_file(self):
        """Every backend of the table is launch/planners/<name>.xml, and
        nothing else is there."""
        backends = set().union(*BY_NAME.values())
        files = {f[:-len(".xml")] for f in os.listdir(os.path.join(LAUNCH, "planners"))}
        self.assertEqual(files, backends)
        self.assertEqual(set(COMMAND), backends)
        self.assertEqual(set(NODES), backends)
        for robot_type, planner in PLANNERS.items():
            self.assertIn(planner, BY_NAME[robot_type])

    def test_the_robot_description_is_loaded(self):
        """/robot is the robot's description file, and says the type the
        launch file chooses the planner by."""
        self.assertEqual({f[:-len(".yaml")] for f in os.listdir(ROBOTS_DIR)},
                         set(DESCRIPTIONS.values()))
        for robot, name in DESCRIPTIONS.items():
            with self.subTest(robot=robot):
                launch = Launch(robot)
                with open(os.path.join(ROBOTS_DIR, name + ".yaml")) as f:
                    self.assertEqual(launch.under("/robot/"), yaml.safe_load(f))
                self.assertEqual(launch.params["/robot/name"], name)
                self.assertEqual(launch.params["/robot/type"], ROBOTS[robot])
                self.assertEqual(launch.params["/robot/type"],
                                 launch.params["/planner/robot_type"])
        self.assertEqual(Launch("sim").under("/robot/"), {})

    def test_the_planner_is_given_the_robots_sizes(self):
        """What a launch file repeats from the description agrees with it,
        and the planner's own settings fit the robot."""
        for robot in ("lite3", "t1", "as2", "g1"):
            for args in ((), ("explore:=frontier",)):
                with self.subTest(robot=robot, args=args):
                    launch = Launch(robot, *args)
                    p, d = launch.params, launch.under("/robot/")
                    self.assertEqual(p["/localPlanner/vehicleLength"], d["length"])
                    self.assertEqual(p["/localPlanner/vehicleWidth"], d["width"])
                    # Goals at the height the body stands at
                    goals = ("/frontier_explorer/altitude" if args else
                             "/exploration_node/exploration/altitude")
                    self.assertEqual(p[goals], d["stand_height"])
                    self.assertAlmostEqual(p["/mujoco_bridge/draw_height"], 0.04 - d["stand_height"])
                    # The robot itself is not overhead
                    self.assertGreaterEqual(p["/terrainAnalysis/vehicleHeight"], d["height"])
                    # Not sent faster than it can be commanded
                    for node in ("localPlanner", "pathFollower"):
                        self.assertLessEqual(p["/%s/maxSpeed" % node], d["max_speed"])
                    self.assertLessEqual(math.radians(p["/pathFollower/maxYawRate"]),
                                         d["max_turn"])
                    # Its route keeps its sides clear
                    self.assertGreaterEqual(p["/cmu_waypoint_router/robot_radius"],
                                            d["width"] / 2)
                    # Room for a turn on the spot, where it is given: its
                    # corners go round inside it, and the turn waits below
                    # less room than that
                    room = p["/cmu_turn_guard/turn_room"]
                    self.assertEqual(room, {"lite3": 0.5, "t1": 0.0, "as2": 0.8,
                                            "g1": 0.6}[robot])
                    if room:
                        self.assertGreater(room, math.hypot(d["length"], d["width"]) / 2)
                        self.assertLess(p["/cmu_turn_guard/reach"], room)
                    # The obstacles it steps away from are the local planner's
                    self.assertEqual(p["/cmu_turn_guard/obstacle_height"],
                                     p["/localPlanner/obstacleHeightThre"])
        # The lite planner: the same robot, in its own settings
        for robot in ("lite3", "t1", "as2", "g1"):
            with self.subTest(robot=robot, planner="lite"):
                launch = Launch(robot, "planner:=lite")
                p, d = launch.under("/lite_nav/"), launch.under("/robot/")
                self.assertEqual(p["robot_length"], d["length"])
                self.assertEqual(p["robot_width"], d["width"])
                self.assertGreaterEqual(p["robot_height"], d["height"])
                self.assertLessEqual(p["max_vel"], d["max_speed"])
                self.assertLess(p["min_vel"], p["max_vel"])
                self.assertGreaterEqual(p["robot_radius"], d["width"] / 2)
                self.assertGreater(p["clearance"], p["robot_radius"])
                # The room for a turn and the highest step are the robot's,
                # whichever planner it walks with
                cmu = Launch(robot).params
                self.assertEqual(p["turn_room"], cmu["/cmu_turn_guard/turn_room"])
                frontier = Launch(robot, "planner:=lite", "explore:=frontier").params
                self.assertEqual(p["max_step"], frontier["/frontier_explorer/max_step"])
                # Every setting it is given is one it has (it refuses others)
                self.assertLessEqual(set(p), LITE_SETTINGS)
        # The Lite3's walking policy stands still on 0.2 m/s or less
        self.assertGreater(Launch("lite3", "planner:=lite").under("/lite_nav/")["min_vel"], 0.2)
        # The quadrotor's lidar, for the planner's map
        mujoco = Launch("mujoco", "sensor:=lidar").params
        self.assertEqual(mujoco["/drone_0_ego_planner_node/grid_map/lidar_offset"],
                         mujoco["/robot/lidar_mount"])

    def test_frontier_exploration_keeps_the_planner(self):
        for robot, robot_type in (("lite3", "legged"), ("mujoco", "aerial")):
            with self.subTest(robot=robot):
                launch = Launch(robot, "explore:=frontier")
                self.check_backend(launch, PLANNERS[robot_type], robot_type)
                self.assertIn("frontier_explorer", launch.nodes)
                self.assertNotIn("exploration_node", launch.nodes)
        launch = Launch("lite3", "explore:=frontier", "planner:=lite")
        self.check_backend(launch, "lite", "legged")
        self.assertIn("frontier_explorer", launch.nodes)

    def test_fetching_takes_the_place_of_the_waypoints(self):
        for args, planner in ((), CMU), (("planner:=lite",), LITE):
            launch = Launch("g1", "explore:=fetch", *args)
            self.assertLessEqual(planner, set(launch.nodes))
            self.assertIn("fetch_mission", launch.nodes)
            self.assertNotIn("exploration_node", launch.nodes)
            self.assertNotIn("frontier_explorer", launch.nodes)
        self.assertNotIn("fetch_mission", Launch("g1").nodes)

    def test_the_quadrotors_frontier_exploration_uses_the_lidar(self):
        # The frontier map is made from lidar scans, whatever ``sensor`` says
        launch = Launch("mujoco", "explore:=frontier")
        self.assertIn("--sensor lidar", launch.nodes["mujoco_sim"].args)
        self.assertTrue(launch.params["/drone_0_ego_planner_node/grid_map/enable_pointcloud_raycasting"])
        # Goals at the height the planner flies at
        self.assertEqual(launch.params["/frontier_explorer/altitude"], 1.0)
        self.assertIn("--start 0 0 1.0", launch.nodes["mujoco_sim"].args)


def packages_in(folder):
    """The names of the catkin packages in a folder."""
    names = set()
    for xml in glob.glob(os.path.join(folder, "**", "package.xml"), recursive=True):
        with open(xml) as f:
            names.add(re.search(r"<name>\s*([^<\s]+)\s*</name>", f.read()).group(1))
    return names


class WalkingRobotsTest(unittest.TestCase):
    """A walking robot runs without the quadrotor's lightweight simulator,
    its marker node and the RViz panel: nothing of utils/uav_simulator and
    utils/rviz_gcs_plugin."""

    PACKAGES = set().union(*(packages_in(folder) for folder in QUADROTOR_ONLY))
    # Where their files are. Under ROS 2 a launch file's $(find) gives the
    # installed folder (the RViz panel is not built there, and has none)
    FOLDERS = list(QUADROTOR_ONLY)
    if ROS2:
        for package in sorted(PACKAGES):
            try:
                FOLDERS.append(get_package_share_directory(package))
            except LookupError:
                pass

    # In an RViz config: a panel or display of those packages, and the topics
    # of the marker node. (Topic names like /map_generator/global_cloud are
    # also the MuJoCo bridge's, and say nothing of who publishes them.)
    RVIZ = re.compile(r"Class: (%s)/|_odom_visualization/" % "|".join(sorted(PACKAGES)))

    def uses(self, launch):
        """What a launch would take from those packages: nodes, files of
        theirs in arguments, and RViz configs that need them."""
        found = set()
        for node in launch.nodes.values():
            if node.package in self.PACKAGES:
                found.add("node %s of %s" % (node.name, node.package))
            for word in (node.args or "").split():
                path = os.path.realpath(word)
                found |= {"argument %s of %s" % (word, node.name)
                          for folder in self.FOLDERS
                          if path.startswith(os.path.realpath(folder) + os.sep)}
                if word.endswith(".rviz") and os.path.isfile(word):
                    with open(word) as f:
                        found |= {"%s in %s" % (m.group(0), os.path.basename(word))
                                  for m in self.RVIZ.finditer(f.read())}
        return found

    def test_the_folders_hold_what_they_should(self):
        self.assertEqual(self.PACKAGES, {"poscmd_2_odom", "local_sensing_node", "map_generator",
                                         "odom_visualization", "rviz_gcs_plugin"})

    def test_walking_robots_use_none_of_it(self):
        for robot in ("lite3", "t1", "as2", "g1"):
            for args in ((), ("use_rviz:=true",), ("explore:=frontier", "use_rviz:=true"),
                         ("world:=forest",), ("lidar:=mid360",)):
                with self.subTest(robot=robot, args=args):
                    self.assertEqual(self.uses(Launch(robot, *args)), set())

    def test_the_check_sees_the_quadrotors_use(self):
        # The quadrotor's launch files do use them: the check is not blind
        self.assertIn("node drone_0_odom_visualization of odom_visualization",
                      self.uses(Launch("mujoco")))
        sim = self.uses(Launch("sim", "use_rviz:=true"))
        self.assertIn("node random_forest of map_generator", sim)
        self.assertIn("Class: rviz_gcs_plugin/ in star_nav.rviz", sim)


if __name__ == "__main__":
    unittest.main()
