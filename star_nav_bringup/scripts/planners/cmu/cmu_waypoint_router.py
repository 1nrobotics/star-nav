#!/usr/bin/env python3
"""Connects the exploration manager to the CMU local planner.

The CMU local planner looks about 3 m ahead and heads straight for its
waypoint, so a goal behind a wall leaves it facing the wall. In CMU's stack a
global planner (FAR planner, TARE) feeds it waypoints it can reach; here this
node does, for the exploration manager's goals:

* It keeps a 2D grid of the obstacles in CMU's terrain map (points higher
  than ``obstacle_height`` above the ground), which covers only the robot's
  surroundings. Each terrain map counts for or against the cells it has
  points in; a cell the map does not cover now (it is behind a wall, or
  farther away) is remembered (static worlds only).
* It searches the grid (A*) for a route from the robot to the goal, keeping
  ``robot_radius`` clear of obstacles and preferring ``clearance``. Cells
  never seen are free.
* It sends the local planner the farthest point of the route, up to
  ``look_ahead`` along it, that is in a straight free line from the robot.
  Without a route (the goal is inside an obstacle) it sends the goal itself.

The local planner's paths are in the "vehicle" frame, the robot's position
and heading without roll and pitch, which this node also broadcasts so that
RViz can show them.

  goal (geometry_msgs/PoseStamped), odom (nav_msgs/Odometry),
  terrain_map (sensor_msgs/PointCloud2, intensity = height above the ground)
    ->  way_point (geometry_msgs/PointStamped), route (nav_msgs/Path),
        tf: odometry frame -> vehicle

The same file is the node under ROS 1 and ROS 2: it meets ROS through the
bus of star_nav_lite.rosio.
"""

import heapq
import math
import os
import sys

import numpy as np

# nav_utils.py: two folders up in the source tree, next to this file once
# installed.
here = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.join(here, "..", ".."))
from nav_utils import Grid, dilate  # noqa: E402

try:
    from star_nav_lite import rosio
except ImportError:  # from the source tree, without a built workspace
    sys.path.append(os.path.join(here, "..", "..", "..", "..", "planner", "lite"))
    from star_nav_lite import rosio


def find_route(blocked, cost, start, goal, max_nodes=200000):
    """Cheapest 8-connected route from ``start`` to ``goal`` (cells), or None.

    ``blocked`` cells cannot be entered; entering a cell costs its distance
    plus ``cost`` of the cell.
    """
    n, m = blocked.shape
    if blocked[goal]:
        return None
    diag = math.sqrt(2.0)
    moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, diag), (1, -1, diag), (-1, 1, diag), (-1, -1, diag)]

    def h(c):
        dx, dy = abs(c[0] - goal[0]), abs(c[1] - goal[1])
        return max(dx, dy) + (diag - 1.0) * min(dx, dy)

    best = {start: 0.0}
    parent = {}
    heap = [(h(start), 0.0, start)]
    done = set()
    while heap and len(done) < max_nodes:
        _, g, c = heapq.heappop(heap)
        if c in done:
            continue
        if c == goal:
            route = [c]
            while c in parent:
                c = parent[c]
                route.append(c)
            return route[::-1]
        done.add(c)
        for dx, dy, d in moves:
            q = (c[0] + dx, c[1] + dy)
            if not (0 <= q[0] < n and 0 <= q[1] < m) or blocked[q] or q in done:
                continue
            gq = g + d + cost[q]
            if gq < best.get(q, np.inf):
                best[q] = gq
                parent[q] = c
                heapq.heappush(heap, (gq + h(q), gq, q))
    return None


def line_free(blocked, a, b):
    """Whether the straight line between cells ``a`` and ``b`` is free."""
    steps = int(2 * max(abs(b[0] - a[0]), abs(b[1] - a[1]))) + 1
    for t in np.linspace(0.0, 1.0, steps + 1):
        c = (int(round(a[0] + t * (b[0] - a[0]))), int(round(a[1] + t * (b[1] - a[1]))))
        if blocked[c]:
            return False
    return True


class Router(Grid):
    """The obstacle grid and the search on it (no ROS)."""

    def __init__(self, size_x=50.0, size_y=50.0, resolution=0.1, robot_radius=0.25,
                 clearance=0.5, look_ahead=3.0, refresh_radius=3.5, floor_maps=40,
                 obstacle_maps=40, center_x=0.0, center_y=0.0):
        self.res = resolution
        self.origin = np.array([center_x - size_x / 2.0, center_y - size_y / 2.0])
        self.shape = (int(math.ceil(size_x / resolution)), int(math.ceil(size_y / resolution)))
        self.occ = np.zeros(self.shape, bool)
        # Terrain maps that had the cell as an obstacle less those that had
        # it as floor, between -floor_maps and obstacle_maps
        self.count = np.zeros(self.shape, np.int16)
        self.floor_maps = floor_maps
        self.obstacle_maps = obstacle_maps
        self.robot_radius = robot_radius
        self.clearance = clearance
        self.look_ahead = look_ahead
        self.refresh_radius = refresh_radius

    def cells(self, points_xy):
        """The cells of the points that lie in the grid, as an index."""
        ij = np.floor((np.asarray(points_xy, float).reshape(-1, 2) - self.origin) / self.res).astype(int)
        ok = (ij[:, 0] >= 0) & (ij[:, 0] < self.shape[0]) & (ij[:, 1] >= 0) & (ij[:, 1] < self.shape[1])
        return ij[ok, 0], ij[ok, 1]

    def update(self, obstacles_xy, robot_xy, seen_xy=None):
        """A terrain map around ``robot_xy``: its obstacle points and, in
        ``seen_xy``, all its points.

        A map with an obstacle point in a cell adds 1 to the cell's count, a
        map with floor points only takes 1 off, at any distance. The cell is
        an obstacle while the count is above 0. A cell the map does not
        cover keeps its count, so a wall that another wall hides stays; and
        one map does not decide a cell, because the terrain map has points
        that are an obstacle from one place and floor from the next (the
        platform beside a wall, seen from 4 m away).

        Without ``seen_xy`` (the rule before): every cell nearer than
        ``refresh_radius`` without an obstacle point is cleared, also where
        the map has no point.
        """
        obstacle = np.zeros(self.shape, bool)
        obstacle[self.cells(obstacles_xy)] = True
        if seen_xy is None:
            centres = self.origin + (np.indices(self.shape).transpose(1, 2, 0) + 0.5) * self.res
            near = np.hypot(centres[..., 0] - robot_xy[0], centres[..., 1] - robot_xy[1]) < self.refresh_radius
            self.count[near] = 0
            self.count[obstacle] = 1
        else:
            floor = np.zeros(self.shape, bool)
            floor[self.cells(seen_xy)] = True
            self.count[obstacle] += 1
            self.count[floor & ~obstacle] -= 1
            np.clip(self.count, -self.floor_maps, self.obstacle_maps, out=self.count)
        self.occ = self.count > 0

    def plan(self, robot_xy, goal_xy):
        """(waypoint, route): xy arrays; the goal and None without a route."""
        goal_xy = np.asarray(goal_xy, float)
        start, goal = self.cell(robot_xy), self.cell(goal_xy)
        blocked = dilate(self.occ, self.robot_radius / self.res)
        # The robot is where it is: let it leave a cell that counts as blocked.
        r = int(math.ceil(self.robot_radius / self.res)) + 1
        blocked[max(start[0] - r, 0):start[0] + r + 1, max(start[1] - r, 0):start[1] + r + 1] &= \
            self.occ[max(start[0] - r, 0):start[0] + r + 1, max(start[1] - r, 0):start[1] + r + 1]
        blocked[start] = False
        cost = 4.0 * dilate(self.occ, self.clearance / self.res)
        cells = find_route(blocked, cost, start, goal)
        if cells is None:
            return goal_xy, None
        route = np.array([self.point(c) for c in cells])
        route[0], route[-1] = robot_xy, goal_xy
        along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(route, axis=0).T))])
        last = int(np.searchsorted(along, self.look_ahead, side="right")) - 1
        pick = min(1, len(cells) - 1)
        for i in range(last, pick, -1):
            if line_free(blocked, start, cells[i]):
                pick = i
                break
        return route[pick], route


class RouterNode:

    def __init__(self, bus):
        self.bus = bus
        param = bus.param
        self.router = Router(
            size_x=param("map_size_x", 50.0), size_y=param("map_size_y", 50.0),
            resolution=param("resolution", 0.1), robot_radius=param("robot_radius", 0.25),
            clearance=param("clearance", 0.5), look_ahead=param("look_ahead", 3.0),
            refresh_radius=param("refresh_radius", 3.5),
            floor_maps=param("floor_maps", 40), obstacle_maps=param("obstacle_maps", 40),
            center_x=param("map_center_x", 0.0), center_y=param("map_center_y", 0.0))
        self.obstacle_height = param("obstacle_height", 0.15)
        # False: every cell near the robot follows the newest terrain map,
        # also where the map has no point (the rule before; it forgets walls)
        self.keep_unseen = param("keep_unseen", True)
        self.vehicle_frame = param("vehicle_frame", "vehicle")
        self.pos = None
        self.goal = None
        self.frame = "world"

        self.send_way_point = bus.advertise("point", "way_point")
        self.send_route = bus.advertise("path", "route")
        self.send_frame = bus.advertise("tf", "/tf")
        bus.subscribe("pose", "goal", self.on_goal)
        bus.subscribe("odom", "odom", self.on_odom, sensor=True)
        bus.subscribe("terrain", "terrain_map", self.on_terrain, newest=True)
        bus.timer(1.0 / param("rate", 4.0), self.replan)

    def on_goal(self, goal):
        self.goal = goal.pos
        self.replan()

    def on_odom(self, odom):
        self.pos = np.array(odom.pos[:2])
        self.frame = odom.frame
        self.send_frame(rosio.Frame(odom.t, odom.frame, self.vehicle_frame, odom.pos,
                                    rosio.quat_of(rosio.yaw_of(odom.quat))))

    def on_terrain(self, cloud):
        if self.pos is None:
            return
        pts = cloud.points
        self.router.update(pts[pts[:, 3] > self.obstacle_height, :2], self.pos,
                           pts[:, :2] if self.keep_unseen else None)

    def replan(self):
        if self.pos is None or self.goal is None:
            return
        goal = self.goal
        way_point, route = self.router.plan(self.pos, goal[:2])
        now = self.bus.now()
        self.send_way_point(rosio.Point(now, self.frame, (way_point[0], way_point[1], goal[2])))
        points = np.zeros((0, 3)) if route is None else np.column_stack(
            [np.asarray(route, float).reshape(-1, 2), np.full(len(route), goal[2])])
        self.send_route(rosio.Route(now, self.frame, points))


if __name__ == "__main__":
    bus = rosio.connect("cmu_waypoint_router")
    RouterNode(bus)
    bus.spin()
