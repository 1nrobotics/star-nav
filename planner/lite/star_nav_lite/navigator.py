"""The lite planner: from a goal, odometry and lidar scans to a velocity.

  scans (world frame) -> TerrainMap -> obstacles
  obstacles, goal     -> route (A* on the grid, clear of obstacles by the
                         robot's radius, and by ``clearance`` where there is
                         room)
  route, pose         -> velocity: forward and turn rate towards a point
                         ``look_ahead`` along the route; a turn on the spot
                         where the route leaves in another direction

Before it sends a velocity it checks that the robot's box stays clear of the
obstacles around it; before a turn on the spot it steps to where the robot
has ``turn_room`` (as star_nav_bringup's turn guard does for the CMU
planner). A person's command takes the planner's place while it keeps
coming. Without fresh odometry or scans the robot is sent to a stop.

The calls may come from different threads: ``plan`` is the slow one (the
route search) and is meant for a thread of its own, so that ``command``
never waits for it.

No ROS in here; all times are seconds of one clock, given by the caller.
"""

import math
import threading

import numpy as np

from star_nav_lite.grid import dilate, find_route, line_free, wrap
from star_nav_lite.terrain import TerrainMap

# Every setting and its default. Lengths in m, speeds in m/s, turn rates in
# rad/s, times in s. config/example.yaml says what each one is.
DEFAULTS = {
    "robot_length": 0.6,
    "robot_width": 0.4,
    "robot_height": 0.55,
    "robot_radius": 0.25,
    "turn_room": 0.45,
    "max_step": 0.09,
    "max_vel": 0.5,
    "min_vel": 0.1,
    "max_turn": 0.7,
    "max_acc": 1.0,
    "map_size_x": 50.0,
    "map_size_y": 50.0,
    "map_center_x": 0.0,
    "map_center_y": 0.0,
    "resolution": 0.1,
    "max_range": 8.0,
    "max_above": 1.0,
    "forget": 0.0,
    "clearance": 0.5,
    "look_ahead": 1.0,
    "goal_tolerance": 0.2,
    "replan_period": 2.0,
    "odom_timeout": 0.5,
    "scan_timeout": 1.0,
    "manual_timeout": 0.5,
    "manual_clearance": 0.1,
}

STOP = (0.0, 0.0, 0.0)

# The route's direction is within WALK of the robot's: it walks. More than
# TURN off: it turns on the spot, until it is within WALK again (rad).
WALK, TURN = 0.2, 0.6
# Turn rate per rad off the route's direction (1/s)
TURN_GAIN = 2.0
# It slows down over this distance before the route's end (m)
SLOW_DOWN = 0.85
# Further than this from its route, it asks for a new one (m)
STRAYED = 0.5
# Obstacles nearer than this are checked before a velocity is sent (m)
NEAR = 1.5
# A step towards more room: at most this fast (m/s), this fast per m of room
# missing (1/s), found by looking this far round the robot (m); a turn waits
# for it this long at most (s)
STEP_SPEED, STEP_GAIN, STEP_PROBE, PATIENCE = 0.3, 3.0, 0.05, 3.0
# How far ahead the robot's box is checked: this long at the speed asked (s)
STOP_TIME = 0.5

_RING = np.stack([np.cos(np.arange(16) * math.pi / 8.0), np.sin(np.arange(16) * math.pi / 8.0)], 1)


def room(points, xy):
    """Distance from xy to the nearest of the points (m)."""
    return float(np.sqrt(((points - xy) ** 2).sum(1).min()))


def step_to_room(points, pos, yaw, wanted, slowest=0.1):
    """A step towards where the nearest obstacle is further away: its
    velocity in the body frame (forward, sideways), at ``slowest`` or more,
    or None where no direction gives more room than the robot has."""
    here = room(points, pos)
    around = [room(points, pos + STEP_PROBE * d) for d in _RING]
    best = int(np.argmax(around))
    if around[best] <= here + 1e-3:
        return None
    speed = max(slowest, min(STEP_SPEED, STEP_GAIN * (wanted - here)))
    wx, wy = speed * _RING[best]
    c, s = math.cos(yaw), math.sin(yaw)
    return c * wx + s * wy, -s * wx + c * wy


def way_free(forward, sideways, pos, yaw, points, half):
    """Whether the robot can walk that way: no obstacle comes into its box
    (``half``: half its length and width) on the next STOP_TIME seconds of
    the way. Only obstacles ahead on that way count, so it can always walk
    away from one. points: obstacles in the world frame, (n, 2)."""
    speed = math.hypot(forward, sideways)
    if speed < 1e-3 or points is None or not len(points):
        return True
    c, s = math.cos(yaw), math.sin(yaw)
    d = points - np.asarray(pos, float)
    body = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 1)
    way = np.array([forward, sideways]) / speed
    ahead = body[body @ way > 0.0]
    for along in np.arange(0.0, speed * STOP_TIME + 0.05, 0.05):
        if (np.abs(ahead - along * way) < half).all(1).any():
            return False
    return True


class Navigator:

    def __init__(self, **settings):
        unknown = sorted(set(settings) - set(DEFAULTS))
        if unknown:
            raise ValueError("not a setting of the lite planner: " + ", ".join(unknown))
        cfg = dict(DEFAULTS, **settings)
        self.cfg = cfg
        self.map = TerrainMap(
            size=(cfg["map_size_x"], cfg["map_size_y"]),
            centre=(cfg["map_center_x"], cfg["map_center_y"]),
            resolution=cfg["resolution"], robot_height=cfg["robot_height"],
            max_step=cfg["max_step"], max_range=cfg["max_range"], forget=cfg["forget"])
        self.half = np.array([cfg["robot_length"], cfg["robot_width"]]) / 2.0
        # An obstacle is known by its cell's centre: half a cell more
        self.box = self.half + cfg["resolution"] / 2.0
        self.lock = threading.RLock()
        # Where the robot's centre cannot be, and where a route costs more
        self.blocked = np.zeros(self.map.shape, bool)
        self.costly = np.zeros(self.map.shape, bool)
        self.pose = None        # x, y, yaw
        self.height = None      # the body's z, where the odometry's is known
        self.pose_at = None
        self.scan_at = None
        self.points = np.zeros((0, 2))  # obstacles within NEAR of the robot
        self.goal = None        # x, y
        self.route = None       # (n, 2), from the robot to where it can get
        self.reached = False    # whether the route ends at the goal
        self.progress = 0       # the route's point the robot is at
        self.plan_at = None
        self.speed = 0.0        # forward speed sent last
        self.tick_at = None
        self.turning = False
        self.short = False      # stopped short of this route's end, for good
        self.waiting_since = None  # when this turn began to wait for room
        self.manual_at = None
        self.state = "idle"

    # -- what comes in ---------------------------------------------------

    def on_odom(self, now, x, y, yaw, z=None):
        with self.lock:
            self.pose, self.pose_at, self.height = (x, y, yaw), now, z

    def on_scan(self, now, pts):
        """A scan's returns, (n, 3) in the world frame."""
        with self.lock:
            if self.pose is None:
                return
            x, y, yaw = self.pose
            pts = np.asarray(pts)
            # Not the robot's own body and legs
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = pts[:, 0] - x, pts[:, 1] - y
            own = ((np.abs(c * dx + s * dy) < self.half[0] + 0.1)
                   & (np.abs(-s * dx + c * dy) < self.half[1] + 0.1))
            keep = ~own
            if self.height is not None:
                # Nor the ceiling: where the floor under it was not seen, its
                # beams and lamps would be steps of a floor up there
                keep &= pts[:, 2] < self.height + self.cfg["max_above"]
            self.map.insert(now, (x, y), pts[keep])
            self.scan_at = now
            win = self.map.window((x, y), NEAR)
            cells = np.argwhere(self.map.obstacles(win)) + (win[0].start, win[1].start)
            self.points = self.map.point(cells).reshape(-1, 2)

    def on_goal(self, x, y):
        """Where to go; a new goal replaces the old one, and the goal the
        robot has again changes nothing. None: nowhere. The robot walks on
        along the route it has until the new goal's is there (``plan``, a
        fraction of a second), so it does not stop at every goal of a series
        that keeps moving."""
        with self.lock:
            goal = None if x is None else (float(x), float(y))
            if goal is not None and goal == self.goal:
                return
            self.goal = goal
            self.plan_at = None
            if goal is None or self.short:
                self.route, self.turning, self.short = None, False, False

    def on_manual(self, now, forward, sideways, turn):
        """A person's command: ((forward, sideways, turn) to send, whether an
        obstacle stopped it). It walks the robot no nearer than
        ``manual_clearance`` to an obstacle: where its way is not free the
        turn alone is sent. A turn is not checked, and nothing is without
        odometry."""
        with self.lock:
            self.manual_at = now
            clearance = self.cfg["manual_clearance"]
            free = (self.pose is None or clearance <= 0.0 or way_free(
                forward, sideways, self.pose[:2], self.pose[2], self.points,
                self.box + clearance))
            self.speed = 0.0
            return ((forward, sideways, turn) if free else (0.0, 0.0, turn)), not free

    # -- the route ---------------------------------------------------------

    def _refresh(self, xy):
        """Brings ``blocked`` and ``costly`` up to date where scans can have
        changed the map: within ``max_range`` of the robot."""
        res = self.map.res
        grow = max(self.cfg["robot_radius"], self.cfg["clearance"])
        pad = int(math.ceil(grow / res))
        outer = self.map.window(xy, self.map.max_range + 2.0 * grow + res)
        with self.lock:
            occ = self.map.obstacles(outer)
        blocked = dilate(occ, self.cfg["robot_radius"] / res)
        costly = dilate(occ, self.cfg["clearance"] / res)
        # Not the window's rim: obstacles outside it reach in there
        crop = tuple(slice(pad if s.start > 0 else 0, (s.stop - s.start) - (pad if s.stop < n else 0))
                     for s, n in zip(outer, self.map.shape))
        inner = tuple(slice(s.start + c.start, s.start + c.stop) for s, c in zip(outer, crop))
        self.blocked[inner] = blocked[crop]
        self.costly[inner] = costly[crop]

    def _free_cell(self, xy, radius=1.0, seen_from=False):
        """The cell that is not blocked nearest to a point, within ``radius``
        of it; the point's own cell where there is none. seen_from: only a
        cell with no obstacle between the point and it."""
        cell = self.map.cell(xy)
        if not self.blocked[cell]:
            return cell
        win = self.map.window(xy, radius)
        free = np.argwhere(~self.blocked[win]) + (win[0].start, win[1].start)
        free = free[np.argsort(((free - cell) ** 2).sum(1), kind="stable")]
        if not seen_from:
            free = free[:1]
        else:
            occ = np.zeros(self.map.shape, bool)
            occ[win] = self.map.obstacles(win)
        for other in free[:200]:
            other = (int(other[0]), int(other[1]))
            if not seen_from or line_free(occ, cell, other):
                return other
        return cell

    def _route_blocked(self, xy):
        """Whether an obstacle has come onto the route ahead of the robot."""
        ahead = self.route[self.progress:]
        ahead = ahead[np.hypot(*(ahead - xy).T) > self.cfg["robot_radius"] + 2 * self.map.res]
        if not len(ahead):
            return False
        ij, ok = self.map.cells(ahead)
        return bool(self.blocked[ij[ok, 0], ij[ok, 1]].any())

    def plan(self, now):
        """Looks at the map again and finds a route where one is needed: for
        a new goal, when an obstacle is on the route, when the robot strayed
        from it, and every ``replan_period``. Returns whether the route is a
        new one."""
        with self.lock:
            if self.pose is None:
                return False
            xy = np.array(self.pose[:2])
            goal = self.goal
        self._refresh(xy)
        with self.lock:
            if goal is None or goal is not self.goal:
                return False
            if (self.route is not None and self.plan_at is not None
                    and abs(now - self.plan_at) < self.cfg["replan_period"]):
                off = np.hypot(*(self.route - xy).T).min()
                if off < STRAYED and not self._route_blocked(xy):
                    return False
            # Nearer to an obstacle than a route may pass, the robot first
            # walks to the nearest cell where it may be
            start = self._free_cell(xy, seen_from=True)
            end = self._free_cell(goal)
            blocked = self.blocked.copy()
            old = self.route[-1] if (self.route is not None and self.plan_at is not None
                                     and not self.reached) else None
        cells, reached = find_route(blocked, self.costly, start, end)
        route = self.map.point(np.array(cells)).reshape(-1, 2)
        if start == self.map.cell(xy):
            route[0] = xy
        else:
            route = np.concatenate([[xy], route])
        reached = reached and float(np.hypot(*(route[-1] - goal))) < 2.0 * self.map.res
        if reached:
            route[-1] = goal
        elif old is not None and float(np.hypot(*(route[-1] - old))) < 2.5 * self.map.res:
            # As near to the goal as the last route came: its end again, not
            # the cell beside it, or the robot would never stand still
            route[-1] = old
        with self.lock:
            if goal is not self.goal:
                return False  # a new goal came meanwhile
            if self.route is None or float(np.hypot(*(route[-1] - self.route[-1]))) > 1e-6:
                self.short = False  # a route to another place: it walks again
            self.route, self.reached, self.progress, self.plan_at = route, reached, 0, now
        return True

    def _carrot(self, pos):
        """The point to walk at: the furthest of the route within
        ``look_ahead`` of where the robot is on it that it has a free line
        to."""
        route = self.route
        steps = np.hypot(*np.diff(route, axis=0).T) if len(route) > 1 else np.zeros(0)
        along = np.concatenate([[0.0], np.cumsum(steps)])
        # Where the robot is on the route: it does not jump far ahead
        last = int(np.searchsorted(along, along[self.progress] + 1.0, side="right"))
        near = route[self.progress:last]
        self.progress += int(np.argmin(np.hypot(*(near - pos).T)))
        i = self.progress
        far = int(np.searchsorted(along, along[i] + self.cfg["look_ahead"], side="right")) - 1
        here = self.map.cell(pos)
        for j in range(far, i + 1, -1):
            if line_free(self.blocked, here, self.map.cell(route[j])):
                return route[j]
        return route[min(i + 1, len(route) - 1)]

    # -- what goes out -------------------------------------------------------

    def command(self, now):
        """((forward, sideways, turn), state) to send now, or (None, "manual")
        while a person's commands keep coming."""
        with self.lock:
            cmd, self.state = self._command(now)
            self.speed = cmd[0] if cmd is not None and self.state == "moving" else 0.0
            self.tick_at = now
            return cmd, self.state

    def _command(self, now):
        cfg = self.cfg
        if self.manual_at is not None and abs(now - self.manual_at) < cfg["manual_timeout"]:
            return None, "manual"
        if self.pose is None or abs(now - self.pose_at) > cfg["odom_timeout"]:
            return STOP, "no_odometry"
        if self.goal is None:
            return STOP, "idle"
        if self.scan_at is None or abs(now - self.scan_at) > cfg["scan_timeout"]:
            return STOP, "no_scan"
        if self.route is None:
            return STOP, "planning"
        pos, yaw = np.array(self.pose[:2]), self.pose[2]
        left = float(np.hypot(*(self.route[-1] - pos)))
        if left < cfg["goal_tolerance"]:
            self.turning = False
            if self.plan_at is None:
                return STOP, "planning"  # the last goal's route is at its end
            return STOP, "arrived" if self.reached else "unreachable"
        if self.short:
            return STOP, "unreachable"
        carrot = self._carrot(pos)
        off = wrap(math.atan2(carrot[1] - pos[1], carrot[0] - pos[0]) - yaw)
        turn = min(max(TURN_GAIN * off, -cfg["max_turn"]), cfg["max_turn"])
        self.turning = abs(off) > (WALK if self.turning else TURN)
        points = self.points
        if self.turning:
            return self._turn(now, turn, pos, yaw, points), "turning"
        self.waiting_since = None
        speed = cfg["max_vel"] * min(1.0, left / SLOW_DOWN) * (1.0 - abs(off) / TURN)
        # No slower than the robot walks: a walking policy stands still on a
        # command below its slowest walk, short of the goal for good
        slowest = min(cfg["min_vel"], cfg["max_vel"])
        dt = min(max(now - self.tick_at, 0.0), 0.2) if self.tick_at is not None else 0.0
        speed = max(min(speed, self.speed + cfg["max_acc"] * dt), slowest)
        if way_free(speed, 0.0, pos, yaw, points, self.box):
            return (speed, 0.0, turn), "moving"
        if left < self.box[0] + cfg["goal_tolerance"] and self.plan_at is not None:
            # At the route's end, with what the goal is next to ahead of the
            # robot: this is as near as it gets. It stays here until a route
            # ends elsewhere; a slower start would only creep nearer
            self.short = True
            return STOP, "unreachable"
        # Something is in the way: off it, and the route is looked at again
        step = step_to_room(points, pos, yaw, cfg["robot_radius"] + 0.2, cfg["min_vel"])
        self.plan_at = -math.inf if self.plan_at is not None else None
        return ((step[0], step[1], turn) if step else (0.0, 0.0, turn)), "blocked"

    def _turn(self, now, turn, pos, yaw, points):
        """A turn on the spot, after a step to where the robot has the room
        for it: no turn rate at 0.1 m less than ``turn_room`` or less, all of
        it at ``turn_room``. The turn as it is where no step gives more room,
        or after PATIENCE."""
        wanted = self.cfg["turn_room"]
        if wanted <= 0.0 or not len(points) or abs(turn) <= 0.2:
            return (0.0, 0.0, turn)
        here = room(points, pos)
        if here >= wanted:
            return (0.0, 0.0, turn)
        if self.waiting_since is None:
            self.waiting_since = now
        step = step_to_room(points, pos, yaw, wanted, self.cfg["min_vel"])
        if step is None or abs(now - self.waiting_since) > PATIENCE:
            return (0.0, 0.0, turn)
        reach = max(wanted - 0.1, 0.0)
        share = (here - reach) / max(wanted - reach, 1e-6)
        return (step[0], step[1], turn * min(max(share, 0.0), 1.0))

    def grid(self):
        """The map as nav_msgs/OccupancyGrid has it: -1 not seen, 0 free,
        100 obstacle. (cells along x, cells along y), int8."""
        with self.lock:
            out = np.full(self.map.shape, -1, np.int8)
            out[self.map.observed()] = 0
            out[self.map.obstacles()] = 100
            return out
