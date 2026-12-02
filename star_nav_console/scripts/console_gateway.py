#!/usr/bin/env python3
"""The operator's console: the navigation as a gRPC service and a web page.

  roslaunch star_nav_console console.launch      # next to a running navigation
  http://localhost:8090                            # the page

Start the mission, send waypoints, watch the robot's state, drive it by hand
(proto/console.proto has the calls; console_core.py what each one does). It
uses the planner's interface (docs/PLANNER_INTERFACE.md) and nothing of one
planner, so it serves every robot:

  odom (nav_msgs/Odometry), /exploration/state (std_msgs/String),
  /planner/*, /robot/* (parameters)
    ->  /move_base_simple/goal (geometry_msgs/PoseStamped),
        /exploration/trigger, /exploration/finish,
        cmd_manual (geometry_msgs/TwistStamped: a legged robot's velocity by hand)
  manual_blocked (std_msgs/Bool: an obstacle stopped that command)

The robot's camera, when it has one: image (sensor_msgs/Image; rgb8, bgr8,
rgba8, bgra8 or mono8), streamed as JPEG.

For the page's picture, when they are published: scan and world_cloud
(sensor_msgs/PointCloud2 in the world frame: the lidar's scans, the
simulator's world), contacts (std_msgs/UInt32), mission_waypoints
(visualization_msgs/MarkerArray).

gRPC on ~grpc_port (50051), the page and gRPC-Web on ~web_port (8090; 0: no
page), both on ~host (127.0.0.1: this computer only; there is no login).
"""

import math
import os
import sys
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Bool, Empty, String, UInt32
from visualization_msgs.msg import MarkerArray

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import console_rpc  # noqa: E402
import console_web  # noqa: E402
from console_camera import Camera  # noqa: E402
from console_core import Console  # noqa: E402
from console_map import Seen  # noqa: E402


def points_of(msg):
    """A cloud's points, N x 3."""
    off = {f.name: f.offset for f in msg.fields}
    dt = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                   "offsets": [off[k] for k in "xyz"], "itemsize": msg.point_step})
    a = np.frombuffer(msg.data, dt, count=msg.width * msg.height)
    return np.stack([a["x"], a["y"], a["z"]], 1)


class Gateway:

    def __init__(self):
        self.goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=5)
        self.trigger_pub = rospy.Publisher("/exploration/trigger", PoseStamped, queue_size=5)
        self.finish_pub = rospy.Publisher("/exploration/finish", Empty, queue_size=5)
        self.manual_pub = rospy.Publisher("cmd_manual", TwistStamped, queue_size=5,
                                          tcp_nodelay=True)
        self.console = Console(
            self, rospy.get_time, time.monotonic,
            waypoint_timeout=rospy.get_param("~waypoint_timeout", 120.0),
            lookahead=rospy.get_param("~lookahead", 1.5))
        self.info = {}
        self.info_wall = -1e9
        self.mission_waypoints = []
        self.seen = Seen(rospy.get_param("~map_min_z", 0.3), rospy.get_param("~map_max_z", 2.0),
                         rospy.get_param("~map_resolution", 0.1),
                         rospy.get_param("~map_reach", 60.0))
        self.world_size = None
        self.scan_wall = -1e9
        self.camera = Camera(time.monotonic, rospy.get_param("~jpeg_quality", 80))

        rospy.Subscriber("odom", Odometry, self.on_odom, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber("/exploration/state", String,
                         lambda m: self.console.on_mission_state(m.data), queue_size=10)
        rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.on_goal, queue_size=5)
        rospy.Subscriber("contacts", UInt32, lambda m: self.console.on_contacts(m.data),
                         queue_size=1)
        rospy.Subscriber("manual_blocked", Bool, lambda m: self.console.on_blocked(m.data),
                         queue_size=5)
        rospy.Subscriber("mission_waypoints", MarkerArray, self.on_waypoints, queue_size=1)
        rospy.Subscriber("world_cloud", PointCloud2, self.on_world, queue_size=1,
                         buff_size=2 ** 26)
        rospy.Subscriber("scan", PointCloud2, self.on_scan, queue_size=1, buff_size=2 ** 24)
        rospy.Subscriber("image", Image, self.on_image, queue_size=1, buff_size=2 ** 24)

    # -- what the console sends (console_core's ``out``) ---------------------

    def goal(self, x, y, z):
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "world"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)

    def trigger(self):
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "world"
        msg.pose.orientation.w = 1.0
        self.trigger_pub.publish(msg)

    def finish(self):
        self.finish_pub.publish(Empty())

    def manual(self, forward, sideways, turn):
        msg = TwistStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "vehicle"
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = forward, sideways, turn
        self.manual_pub.publish(msg)

    # -- what the robot reports ----------------------------------------------

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.console.on_odom(p.x, p.y, p.z, yaw, math.hypot(v.x, v.y), v.z, w.z)

    def on_goal(self, msg):
        p = msg.pose.position
        self.console.on_goal(p.x, p.y, p.z)

    def on_waypoints(self, msg):
        self.mission_waypoints = [(m.pose.position.x, m.pose.position.y, m.pose.position.z)
                                  for m in msg.markers]

    def on_world(self, msg):
        # The world does not change: the same cloud again is not read again
        size = (msg.width * msg.height, len(msg.data))
        if size != self.world_size:
            self.world_size = size
            self.seen.add(points_of(msg))

    def on_scan(self, msg):
        # Twice a second is enough for a picture
        wall = time.monotonic()
        if wall - self.scan_wall >= 0.5:
            self.scan_wall = wall
            self.seen.add(points_of(msg))

    def on_image(self, msg):
        self.camera.put(msg.header.stamp.to_sec(), msg.encoding, msg.width, msg.height,
                        msg.step, msg.data)
        if self.camera.problem:
            rospy.logwarn_throttle(10.0, "[console] camera: %s" % self.camera.problem)

    def read_info(self):
        """The robot's description from the parameters, which the navigation
        may set after this node starts."""
        robot = rospy.get_param("/robot", {})
        robot_type = rospy.get_param("/planner/robot_type", "")
        legged = robot_type == "legged"
        altitude = rospy.get_param("~altitude", 0.0)
        for name in ("/exploration_node/exploration/altitude", "/frontier_explorer/altitude"):
            altitude = altitude or rospy.get_param(name, 0.0)
        console = self.console
        with console.lock:
            console.robot_type = robot_type
            console.max_speed = rospy.get_param("~max_speed", 0.0) or \
                rospy.get_param("/planner/max_vel", 0.0) or robot.get("max_speed", 1.0)
            console.max_turn = rospy.get_param("~max_turn", 0.0) or robot.get("max_turn", 1.0)
            console.altitude = altitude or robot.get("stand_height", 1.0)
            console.arrive = rospy.get_param("~arrive", 0.0) or (0.3 if legged else 0.5)
            self.info = {
                "robot": robot.get("name", ""), "robot_type": robot_type,
                "planner": rospy.get_param("/planner/backend", ""),
                "max_speed": console.max_speed, "max_turn": console.max_turn,
                "altitude": console.altitude,
                "length": robot.get("length", 0.4), "width": robot.get("width", 0.4),
            }

    def get_info(self):
        return dict(self.info, mission_waypoints=self.mission_waypoints)

    def run(self):
        """The console's work, 20 times a second by this computer's clock:
        manual control must end when the operator's commands do, whatever
        the simulator's clock does."""
        while not rospy.is_shutdown():
            wall = time.monotonic()
            if wall - self.info_wall > 2.0:
                self.info_wall = wall
                try:
                    self.read_info()
                except Exception as e:  # the master is leaving
                    rospy.logwarn_throttle(10.0, "[console] parameters: %s" % e)
            try:
                self.console.tick()
            except rospy.ROSException:
                pass
            time.sleep(0.05)


def main():
    rospy.init_node("console_gateway")
    host = rospy.get_param("~host", "127.0.0.1")
    grpc_port = rospy.get_param("~grpc_port", 50051)
    web_port = rospy.get_param("~web_port", 8090)
    proto = rospy.get_param("~proto", os.path.join(HERE, "..", "proto", "console.proto"))
    web_root = rospy.get_param("~web_root", os.path.join(HERE, "..", "web"))

    pb = console_rpc.load_proto(proto)
    gateway = Gateway()
    service = console_rpc.Service(pb, gateway.console, gateway.get_info, gateway.seen.grid,
                                  gateway.camera)
    try:
        server, grpc_port = console_rpc.serve(pb, service, host, grpc_port)
        web = None
        if web_port:
            # The page's calls go to the gRPC server on this computer
            local = "127.0.0.1" if host in ("0.0.0.0", "") else host
            web = console_web.serve(web_root, console_rpc.schema(pb),
                                    "%s:%d" % (local, grpc_port), host, web_port)
    except (OSError, RuntimeError) as e:
        rospy.logfatal("[console] cannot listen on %s: %s" % (host, e))
        sys.exit(1)

    def close():
        service.closed.set()
        if web is not None:
            web.shutdown()
        server.stop(0.5)

    rospy.on_shutdown(close)
    shown = "localhost" if host in ("127.0.0.1", "0.0.0.0") else host
    rospy.loginfo("[console] gRPC on %s:%d" % (host, grpc_port))
    if web is not None:
        rospy.loginfo("[console] page: http://%s:%d" % (shown, web.server_port))
    if host not in ("127.0.0.1", "localhost"):
        rospy.logwarn("[console] open to the network without a login: whoever reaches "
                      "%s:%d or :%d can drive the robot" % (host, grpc_port, web_port))
    thread = threading.Thread(target=gateway.run, name="console_tick")
    thread.daemon = True
    thread.start()
    rospy.spin()


if __name__ == "__main__":
    main()
