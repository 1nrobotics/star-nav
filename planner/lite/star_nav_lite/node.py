"""The lite planner as a node: the Navigator on a bus (rosio).

  in   odom            nav_msgs/Odometry           the robot in the map's frame
       cloud           sensor_msgs/PointCloud2     a lidar scan
       goal            geometry_msgs/PoseStamped   where to go
       cmd_manual      geometry_msgs/TwistStamped  a person's command
  out  cmd_vel         geometry_msgs/TwistStamped  (Twist with cmd_stamped
                                                   false), body frame
       manual_blocked  std_msgs/Bool               the person's command would
                                                   walk into an obstacle
       route           nav_msgs/Path
       ~state          std_msgs/String             idle, planning, moving, ...
       ~map            nav_msgs/OccupancyGrid

The same file runs under ROS 1 and ROS 2: it knows the bus, not ROS.
"""

import threading
import time

import numpy as np

from star_nav_lite import rosio
from star_nav_lite.navigator import DEFAULTS, Navigator

# The node's own settings, beside the Navigator's
NODE_DEFAULTS = {
    "frame": "world",        # the frame of odometry, goals, the route, the map
    "cloud_frame": "world",  # world: scans are in ``frame``; body: in the robot's
    "rate": 20.0,            # commands a second
    "plan_rate": 5.0,        # looks at the route a second
    "cmd_stamped": True,     # cmd_vel as TwistStamped; false: Twist
    "publish_map": True,
    "map_period": 1.0,       # seconds between two maps
}


def load_profile(path):
    """A robot's settings from a YAML file: {setting: value}."""
    import yaml
    with open(path) as f:
        profile = yaml.safe_load(f) or {}
    known = set(DEFAULTS) | set(NODE_DEFAULTS)
    unknown = sorted(set(profile) - known)
    if unknown:
        raise ValueError("%s: not a setting of the lite planner: %s" % (path, ", ".join(unknown)))
    return profile


def settings(bus):
    """Every setting: its default, replaced by the profile's value (the file
    the parameter ``profile`` names), replaced by the parameter's."""
    values = dict(DEFAULTS, **NODE_DEFAULTS)
    path = bus.param("profile", "")
    if path:
        values.update(load_profile(path))
    for name, default in list(values.items()):
        value = bus.param(name, default)
        if isinstance(default, bool):
            # A launch file may give it as a word
            value = value.lower() in ("true", "1") if isinstance(value, str) else bool(value)
        elif isinstance(default, float):
            value = float(value)
        values[name] = value
    return values


def _rotation(quat):
    w, x, y, z = quat
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


class LiteNav:

    def __init__(self, bus):
        self.bus = bus
        cfg = settings(bus)
        self.cfg = cfg
        if cfg["cloud_frame"] not in ("world", "body"):
            raise ValueError("cloud_frame is '%s': world or body" % cfg["cloud_frame"])
        self.nav = Navigator(**{k: cfg[k] for k in DEFAULTS})
        self.body = None  # position and rotation of the robot, for scans in its frame
        self.state = None
        self.map_at = None
        self.send_cmd = bus.advertise("velocity" if cfg["cmd_stamped"] else "twist", "cmd_vel")
        self.send_blocked = bus.advertise("bool", "manual_blocked")
        self.send_route = bus.advertise("path", "route", latched=True)
        self.send_state = bus.advertise("string", "~state", latched=True)
        self.send_map = bus.advertise("grid", "~map", latched=True) if cfg["publish_map"] else None
        bus.subscribe("odom", "odom", self.on_odom, sensor=True)
        bus.subscribe("cloud", "cloud", self.on_cloud, sensor=True)
        bus.subscribe("pose", "goal", self.on_goal)
        bus.subscribe("velocity", "cmd_manual", self.on_manual)
        bus.timer(1.0 / cfg["rate"], self.tick)
        if bus.threads:
            thread = threading.Thread(target=self.plan_loop, name="lite_nav_plan")
            thread.daemon = True
            thread.start()
        else:
            bus.timer(1.0 / cfg["plan_rate"], self.plan)
        bus.log("lite planner: robot %.2f x %.2f m, at most %.2f m/s, map %.0f x %.0f m" % (
            cfg["robot_length"], cfg["robot_width"], cfg["max_vel"], cfg["map_size_x"],
            cfg["map_size_y"]))

    def on_odom(self, odom):
        self.body = (np.array(odom.pos), _rotation(odom.quat))
        self.nav.on_odom(self.bus.now(), odom.pos[0], odom.pos[1], rosio.yaw_of(odom.quat),
                         odom.pos[2])

    def on_cloud(self, cloud):
        pts = cloud.points
        if self.cfg["cloud_frame"] == "body":
            if self.body is None:
                return
            pos, rot = self.body
            pts = pts @ rot.T + pos
        self.nav.on_scan(self.bus.now(), pts)

    def on_goal(self, pose):
        self.nav.on_goal(pose.pos[0], pose.pos[1])
        self.bus.log("goal %.2f, %.2f" % (pose.pos[0], pose.pos[1]))

    def on_manual(self, velocity):
        now = self.bus.now()
        cmd, blocked = self.nav.on_manual(now, velocity.forward, velocity.sideways, velocity.turn)
        self.send_cmd(rosio.Velocity(now, *cmd))
        self.send_blocked(blocked)

    def tick(self):
        now = self.bus.now()
        cmd, state = self.nav.command(now)
        if cmd is not None:
            self.send_cmd(rosio.Velocity(now, *cmd))
        if state != self.state:
            self.state = state
            self.send_state(state)
            if state in ("arrived", "unreachable", "no_odometry", "no_scan"):
                self.bus.log(state, "info" if state == "arrived" else "warn")

    def plan(self):
        now = self.bus.now()
        if self.nav.plan(now):
            self.send_route(rosio.Route(now, self.cfg["frame"], self.nav.route))
        if self.send_map and (self.map_at is None
                              or abs(now - self.map_at) >= self.cfg["map_period"]):
            self.map_at = now
            terrain = self.nav.map
            self.send_map(rosio.Map(now, self.cfg["frame"], tuple(terrain.origin), terrain.res,
                                    self.nav.grid()))

    def plan_loop(self):
        period = 1.0 / self.cfg["plan_rate"]
        while self.bus.ok():
            began = time.time()
            try:
                self.plan()
            except Exception as error:  # the thread goes on; the next round may do
                if self.bus.ok():  # not what a send says once ROS has shut down
                    self.bus.log("plan: %r" % (error,), "error")
            time.sleep(max(period - (time.time() - began), 0.01))


def main():
    bus = rosio.connect("lite_nav")
    LiteNav(bus)
    bus.spin()
