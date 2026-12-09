#!/usr/bin/env python3
"""The operator's console: the navigation as a gRPC service and a web page.

  roslaunch star_nav_console console.launch      # next to a running navigation
  http://localhost:8090                            # the page

Start the mission, send waypoints, watch the robot's state, drive it by hand
(proto/console.proto has the calls; console_core.py what each one does). It
uses the planner's interface (docs/PLANNER_INTERFACE.md) and nothing of one
planner, so it serves every robot:

  odom (nav_msgs/Odometry), /exploration/state (std_msgs/String),
  /planner/*, /robot/* (parameters; under ROS 2 as the launch files send
  them, see the bus's global_param)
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

The same file under ROS 1 and ROS 2: it meets ROS through the bus
(star_nav_lite.rosio).
"""

import math
import os
import sys
import threading
import time

from star_nav_lite import rosio

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import console_rpc  # noqa: E402
import console_web  # noqa: E402
from console_camera import Camera  # noqa: E402
from console_core import Console  # noqa: E402
from console_map import Seen  # noqa: E402

UPRIGHT = (1.0, 0.0, 0.0, 0.0)


class Gateway:

    def __init__(self, bus):
        self.bus = bus
        self.send_goal = bus.advertise("pose", "/move_base_simple/goal")
        self.send_trigger = bus.advertise("pose", "/exploration/trigger")
        self.send_finish = bus.advertise("empty", "/exploration/finish")
        self.send_manual = bus.advertise("velocity", "cmd_manual")
        self.console = Console(
            self, bus.now, time.monotonic,
            waypoint_timeout=bus.param("waypoint_timeout", 120.0),
            lookahead=bus.param("lookahead", 1.5))
        self.info = {}
        self.info_wall = -1e9
        self.mission_waypoints = []
        self.seen = Seen(bus.param("map_min_z", 0.3), bus.param("map_max_z", 2.0),
                         bus.param("map_resolution", 0.1), bus.param("map_reach", 60.0))
        self.world_size = None
        self.scan_wall = -1e9
        self.camera = Camera(time.monotonic, bus.param("jpeg_quality", 80))
        self.warned_wall = {}
        # What a launch file may give and need not; read again in read_info()
        for name in ("altitude", "max_speed", "max_turn", "arrive"):
            bus.param(name, 0.0)

        bus.subscribe("odom", "odom", self.on_odom, sensor=True)
        bus.subscribe("string", "/exploration/state", self.console.on_mission_state)
        bus.subscribe("pose", "/move_base_simple/goal", self.on_goal)
        bus.subscribe("bool", "manual_blocked", self.console.on_blocked)
        # Latched, all three: the simulator's count and its world, the
        # mission's waypoints
        bus.subscribe("count", "contacts", self.console.on_contacts, latched=True)
        bus.subscribe("shapes", "mission_waypoints", self.on_waypoints, latched=True)
        bus.subscribe("cloud", "world_cloud", self.on_world, latched=True)
        bus.subscribe("cloud", "scan", self.on_scan, sensor=True)
        bus.subscribe("image", "image", self.on_image, sensor=True)

    def warn(self, what, text, every=10.0):
        """A warning that may come often, said at most every that many
        seconds."""
        wall = time.monotonic()
        if wall - self.warned_wall.get(what, -1e9) >= every:
            self.warned_wall[what] = wall
            self.bus.log("[console] %s: %s" % (what, text), "warn")

    # -- what the console sends (console_core's ``out``) ---------------------

    def goal(self, x, y, z):
        self.send_goal(rosio.Pose(self.bus.now(), "world", (x, y, z), UPRIGHT))

    def trigger(self):
        self.send_trigger(rosio.Pose(self.bus.now(), "world", (0.0, 0.0, 0.0), UPRIGHT))

    def finish(self):
        self.send_finish(None)

    def manual(self, forward, sideways, turn):
        self.send_manual(rosio.Velocity(self.bus.now(), forward, sideways, turn))

    # -- what the robot reports ----------------------------------------------

    def on_odom(self, odom):
        self.console.on_odom(odom.pos[0], odom.pos[1], odom.pos[2], rosio.yaw_of(odom.quat),
                             math.hypot(odom.vel[0], odom.vel[1]), odom.vel[2], odom.omega[2])

    def on_goal(self, pose):
        self.console.on_goal(*pose.pos)

    def on_waypoints(self, shapes):
        self.mission_waypoints = [tuple(shape.pos) for shape in shapes.shapes]

    def on_world(self, cloud):
        # The world does not change: the same cloud again is not read again
        size = len(cloud.points)
        if size != self.world_size:
            self.world_size = size
            self.seen.add(cloud.points)

    def on_scan(self, cloud):
        # Twice a second is enough for a picture
        wall = time.monotonic()
        if wall - self.scan_wall >= 0.5:
            self.scan_wall = wall
            self.seen.add(cloud.points)

    def on_image(self, image):
        self.camera.put(image.t, image.encoding, image.width, image.height, image.step,
                        image.data)
        if self.camera.problem:
            self.warn("camera", self.camera.problem)

    def read_info(self):
        """The robot's description from the parameters, which the navigation
        may set after this node starts."""
        param, own = self.bus.global_param, self.bus.param
        robot = param("/robot", {})
        robot_type = param("/planner/robot_type", "")
        legged = robot_type == "legged"
        altitude = own("altitude", 0.0)
        for name in ("/exploration_node/exploration/altitude", "/frontier_explorer/altitude"):
            altitude = altitude or param(name, 0.0)
        console = self.console
        with console.lock:
            console.robot_type = robot_type
            console.max_speed = own("max_speed", 0.0) or param("/planner/max_vel", 0.0) or \
                robot.get("max_speed", 1.0)
            console.max_turn = own("max_turn", 0.0) or robot.get("max_turn", 1.0)
            console.altitude = altitude or robot.get("stand_height", 1.0)
            console.arrive = own("arrive", 0.0) or (0.3 if legged else 0.5)
            self.info = {
                "robot": robot.get("name", ""), "robot_type": robot_type,
                "planner": param("/planner/backend", ""),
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
        while self.bus.ok():
            wall = time.monotonic()
            if wall - self.info_wall > 2.0:
                self.info_wall = wall
                try:
                    self.read_info()
                except Exception as e:  # ROS 1's master is leaving
                    self.warn("parameters", e)
            try:
                self.console.tick()
            except Exception:
                if self.bus.ok():  # not: ROS is shutting down under a send
                    raise
            time.sleep(0.05)


def main():
    bus = rosio.connect("console_gateway")
    host = bus.param("host", "127.0.0.1")
    grpc_port = bus.param("grpc_port", 50051)
    web_port = bus.param("web_port", 8090)
    proto = bus.param("proto", os.path.join(HERE, "..", "proto", "console.proto"))
    web_root = bus.param("web_root", os.path.join(HERE, "..", "web"))

    pb = console_rpc.load_proto(proto)
    gateway = Gateway(bus)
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
        bus.log("[console] cannot listen on %s: %s" % (host, e), "error")
        sys.exit(1)

    shown = "localhost" if host in ("127.0.0.1", "0.0.0.0") else host
    bus.log("[console] gRPC on %s:%d" % (host, grpc_port))
    if web is not None:
        bus.log("[console] page: http://%s:%d" % (shown, web.server_port))
    if host not in ("127.0.0.1", "localhost"):
        bus.log("[console] open to the network without a login: whoever reaches "
                "%s:%d or :%d can drive the robot" % (host, grpc_port, web_port), "warn")
    thread = threading.Thread(target=gateway.run, name="console_tick")
    thread.daemon = True
    thread.start()
    try:
        bus.spin()
    finally:
        service.closed.set()
        if web is not None:
            web.shutdown()
        server.stop(0.5)


if __name__ == "__main__":
    main()
