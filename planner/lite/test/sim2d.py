"""A flat world for the tests: boxes on a floor, a robot that does what the
velocity says, and a lidar that sees the boxes' walls and the floor."""

import math

import numpy as np

from star_nav_lite import rosio


class World:
    """boxes: (x0, y0, x1, y1, height)."""

    def __init__(self, boxes, pose=(0.0, 0.0, 0.0), rays=360, max_range=10.0, size=(0.6, 0.4),
                 slowest=0.0):
        self.boxes = [tuple(float(v) for v in b) for b in boxes]
        self.pose = np.array(pose, float)
        # Points on the outline of the robot's own box, in its frame
        a, b = size[0] / 2.0, size[1] / 2.0
        xs, ys = np.linspace(-a, a, 13), np.linspace(-b, b, 9)
        self.outline = np.concatenate([
            np.stack([xs, np.full(13, -b)], 1), np.stack([xs, np.full(13, b)], 1),
            np.stack([np.full(9, -a), ys], 1), np.stack([np.full(9, a), ys], 1)])
        self.angles = np.arange(rays) * 2.0 * math.pi / rays
        self.max_range = max_range
        # As a walking policy: it stands still on a velocity of this or less
        self.slowest = slowest
        self.touched = False

    def step(self, dt, forward, sideways, turn):
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        if math.hypot(forward, sideways) <= self.slowest:
            forward = sideways = 0.0
        self.pose = np.array([x + dt * (c * forward - s * sideways),
                              y + dt * (s * forward + c * sideways), yaw + dt * turn])
        self.touched = self.touched or self.touching()

    def touching(self):
        """Whether the robot's box is in one of the world's."""
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        px = x + c * self.outline[:, 0] - s * self.outline[:, 1]
        py = y + s * self.outline[:, 0] + c * self.outline[:, 1]
        return any(((b[0] < px) & (px < b[2]) & (b[1] < py) & (py < b[3])).any()
                   for b in self.boxes)

    def scan(self):
        """Returns in the world frame, (n, 3): where each ray meets a box,
        the box's wall from the floor up, and the floor on the way there."""
        origin = self.pose[:2]
        d = np.stack([np.cos(self.angles), np.sin(self.angles)], 1)
        boxes = np.array(self.boxes).reshape(-1, 5)
        # Each ray against each box, an axis at a time
        with np.errstate(divide="ignore", invalid="ignore"):
            a = (boxes[None, :, 0:2] - origin) / d[:, None, :]
            b = (boxes[None, :, 2:4] - origin) / d[:, None, :]
        near = np.nanmax(np.minimum(a, b), 2)
        far = np.nanmin(np.maximum(a, b), 2)
        t = np.where((near <= far) & (far > 0.0), np.maximum(near, 0.0), np.inf)
        if t.shape[1]:
            first = t.argmin(1)
            dist = np.minimum(t[np.arange(len(d)), first], self.max_range)
            height = boxes[first, 4]
        else:
            dist, height = np.full(len(d), self.max_range), np.zeros(len(d))
        hit = dist < self.max_range
        z = np.arange(0.0, boxes[:, 4].max() + 1e-6, 0.1) if len(boxes) else np.zeros(1)
        up = hit[:, None] & (z[None, :] <= height[:, None] + 1e-6)
        ends = origin + dist[:, None] * d
        walls = np.concatenate([np.repeat(ends, len(z), 0), np.tile(z, len(d))[:, None]], 1)
        r = np.arange(0.5, 6.0, 0.25)
        on = r[None, :] < dist[:, None]
        ground = origin + r[None, :, None] * d[:, None, :]
        ground = np.concatenate([ground.reshape(-1, 2), np.zeros((len(d) * len(r), 1))], 1)
        return np.concatenate([walls[up.ravel()], ground[on.ravel()]]).astype(np.float32)


class Robot:
    """The world on a bus: odometry and scans out, cmd_vel in."""

    def __init__(self, bus, world, odom_rate=50.0, scan_rate=10.0, cmd_timeout=0.5):
        self.bus, self.world = bus, world
        self.cmd, self.cmd_at = (0.0, 0.0, 0.0), -math.inf
        self.cmd_timeout = cmd_timeout
        self.dt = 1.0 / odom_rate
        self.send_odom = bus.advertise("odom", "odom")
        self.send_cloud = bus.advertise("cloud", "cloud")
        bus.subscribe("velocity", "cmd_vel", self.on_cmd)
        bus.timer(self.dt, self.move)
        bus.timer(1.0 / scan_rate, self.scan)
        self.sending = True  # False: the sensors are quiet
        self.path = []

    def on_cmd(self, v):
        self.cmd, self.cmd_at = (v.forward, v.sideways, v.turn), self.bus.now()

    def move(self):
        now = self.bus.now()
        cmd = self.cmd if now - self.cmd_at < self.cmd_timeout else (0.0, 0.0, 0.0)
        self.world.step(self.dt, *cmd)
        x, y, yaw = self.world.pose
        self.path.append((x, y))
        if self.sending:
            self.send_odom(rosio.Odom(now, "world", (x, y, 0.3), rosio.quat_of(yaw),
                                      (cmd[0], cmd[1], 0.0), (0.0, 0.0, cmd[2])))

    def scan(self):
        if self.sending:
            self.send_cloud(rosio.Cloud(self.bus.now(), "world", self.world.scan()))
