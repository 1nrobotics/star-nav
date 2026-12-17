#!/usr/bin/env python3
"""Frontier exploration: map a place nobody described.

Takes the place of exploration_node and its preset waypoints
(``explore:=frontier`` of exploration_ground.launch for the walking robots,
of exploration_mujoco.launch for the quadrotor). From the lidar scans it
keeps a 2D map of the floor (frontier_map.py: free, obstacle or unknown) and
sends the planner to the nearest *frontier*, a place the robot can get to
that borders on floor it has not seen. It looks again whenever that frontier
has been seen, and is done when none is left; then it goes back to where it
started.

The goal it publishes is the frontier itself, at ``altitude``: the planner
has to find the way to it. The CMU planner's waypoint router finds one round
the walls; EGO-Planner flies at the goal through its own map and has no
route round a wall.
A frontier the robot does not get to in ``goal_timeout`` seconds, or stands
still on the way to for ``stall_time`` seconds, is given up. A robot that
turns on the spot does not stand still.

Subscribes ``cloud`` (lidar, world frame), ``lidar_pose``, ``odom`` and
/exploration/trigger. Publishes /move_base_simple/goal and
/exploration/state like exploration_node (WAIT_TRIGGER, PLAN_TO_FRONTIER,
EXEC_FRONTIER, RETURN_HOME, FINISH), and for RViz ``~map``
(nav_msgs/OccupancyGrid), ``~frontiers`` and ``~path``.

One file for ROS 1 and ROS 2: it meets ROS through the bus of
star_nav_lite.rosio.
"""

import os
import sys
import threading

import numpy as np

# Next to this file (catkin's wrapper in devel/ does not add its directory).
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frontier_map  # noqa: E402

try:
    from star_nav_lite import rosio
except ImportError:  # from the source tree, without a built workspace
    sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                 "..", "..", "planner", "lite"))
    from star_nav_lite import rosio


class FrontierExplorer:

    def __init__(self, bus):
        self.bus = bus
        param = bus.param
        self.frame = param("frame_id", "world")
        self.altitude = param("altitude", 0.34)
        self.tolerance = param("goal_tolerance", 0.3)
        self.goal_timeout = param("goal_timeout", 60.0)
        self.stall_time = param("stall_time", 6.0)
        self.max_time = param("max_exploration_time", 900.0)
        self.return_home = param("return_home", True)
        self.give_up_radius = param("give_up_radius", 0.5)
        clearance = param("clearance", 0.4)
        # The area to map; without a width, all of the map
        bounds = None
        w, h = param("area_width", 0.0), param("area_height", 0.0)
        if w > 0.0:
            cx, cy = param("area_center_x", 0.0), param("area_center_y", 0.0)
            bounds = (cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0)
        self.bounds = bounds
        self.map = frontier_map.FrontierMap(
            size=(param("map_size_x", 30.0), param("map_size_y", 30.0)),
            resolution=param("resolution", 0.1),
            robot_height=param("robot_height", 0.55),
            max_step=param("max_step", 0.09),
            clearance=clearance,
            max_range=param("max_range", 8.0),
            min_cluster=param("min_frontier_cells", 5),
            bounds=bounds)

        self.lock = threading.Lock()
        self.pos = None
        self.speed = 0.0        # m/s, along the ground
        self.turn = 0.0         # rad/s, yaw rate
        self.sensor = None
        self.state = "WAIT_TRIGGER"
        self.triggered = False
        self.home = None
        self.target = None      # the frontier (or home) being walked to
        self.sent = None        # the goal last published
        self.sent_at = None
        self.target_since = None
        self.stopped_since = None
        self.start_time = None
        self.empty = 0
        self.finish_ticks = 0
        self.visited = 0

        self.send_goal = bus.advertise("pose", "/move_base_simple/goal")
        self.send_state = bus.advertise("string", "/exploration/state")
        self.send_map = bus.advertise("grid", "~map", latched=True)
        self.send_frontiers = bus.advertise("shapes", "~frontiers", latched=True)
        self.send_path = bus.advertise("path", "~path", latched=True)
        bus.subscribe("odom", "odom", self.on_odom, sensor=True)
        bus.subscribe("pose", "lidar_pose", self.on_lidar_pose, sensor=True)
        bus.subscribe("cloud", "cloud", self.on_cloud, sensor=True)
        bus.subscribe("pose", "/exploration/trigger", self.on_trigger)
        bus.timer(param("period", 0.5), self.tick)

    # -- input -----------------------------------------------------------

    def on_odom(self, odom):
        self.pos = np.array(odom.pos)
        self.speed = float(np.hypot(odom.vel[0], odom.vel[1]))
        self.turn = abs(float(odom.omega[2]))

    def on_lidar_pose(self, pose):
        self.sensor = np.array(pose.pos)

    def on_cloud(self, cloud):
        if self.sensor is None or self.pos is None:
            return
        with self.lock:
            self.map.insert(self.sensor, cloud.points)
            self.map.mark_seen(self.pos[:2], 0.5)

    def on_trigger(self, _pose):
        self.triggered = True

    # -- state machine ---------------------------------------------------

    def tick(self):
        if self.pos is None:
            return
        now = self.bus.now()
        if self.state == "WAIT_TRIGGER":
            if self.triggered and self.sensor is not None:
                self.triggered = False
                self.home = self.pos[:2].copy()
                self.start_time = now
                self.empty = 0
                self.visited = 0
                self.bus.log("[frontier] exploration triggered at (%.2f, %.2f)" % tuple(self.home))
                self.state = "PLAN_TO_FRONTIER"
        elif self.state == "FINISH":
            self.finish_ticks += 1
            if self.finish_ticks > 2:
                self.triggered = False
                self.state = "WAIT_TRIGGER"
        else:
            self.explore(now)
        self.send_state(self.state)

    def explore(self, now):
        with self.lock:
            grid = self.map.grid()
            clusters, dist = self.map.plan(self.pos[:2], grid)
        self.publish_map(grid, now)
        self.publish_frontiers(clusters, now)

        if now - self.start_time > self.max_time:
            self.bus.log("[frontier] Max exploration time reached", "warn")
            self.finish(grid)
            return

        if self.state == "RETURN_HOME":
            if self.arrived(self.home):
                self.finish(grid)
            elif self.stuck(now):
                self.bus.log("[frontier] TIMEOUT: did not get home, %.2f m away at (%.2f, %.2f)"
                             % (np.hypot(*(self.pos[:2] - self.home)), self.pos[0], self.pos[1]),
                             "warn")
                self.finish(grid)
            else:
                self.steer(self.home, dist, now)
            return

        if self.state == "EXEC_FRONTIER":
            if not self.still_frontier(clusters):
                self.bus.log("[frontier] frontier (%.2f, %.2f) has been seen" % tuple(self.target))
                self.visited += 1
                self.state = "PLAN_TO_FRONTIER"
            elif self.arrived(self.target):
                # Standing on it and it is still there: nothing more to see
                # from here.
                self.bus.log("[frontier] reached frontier (%.2f, %.2f)" % tuple(self.target))
                self.drop(self.target)
                self.visited += 1
                self.state = "PLAN_TO_FRONTIER"
            elif self.stuck(now):
                self.bus.log("[frontier] TIMEOUT: gave up frontier (%.2f, %.2f), %.2f m away at "
                             "(%.2f, %.2f)"
                             % (self.target[0], self.target[1],
                                np.hypot(*(self.pos[:2] - self.target)), self.pos[0], self.pos[1]),
                             "warn")
                self.drop(self.target)
                self.state = "PLAN_TO_FRONTIER"
            else:
                self.steer(self.target, dist, now)
                return
            with self.lock:
                clusters, dist = self.map.plan(self.pos[:2], grid)

        # PLAN_TO_FRONTIER
        if not clusters:
            # A scan or two may still be on its way.
            self.empty += 1
            if self.empty < 4:
                return
            self.bus.log("[frontier] no frontier left after %d, %.0f s"
                         % (self.visited, now - self.start_time))
            if self.return_home and not self.arrived(self.home):
                self.begin(self.home, now)
                self.state = "RETURN_HOME"
                self.steer(self.home, dist, now)
            else:
                self.finish(grid)
            return
        self.empty = 0
        best = clusters[0]
        self.begin(self.map.point(best.goal), now)
        self.bus.log("[frontier] frontier %d: (%.2f, %.2f), %.1f m away, %d cells, %d frontiers left"
                     % (self.visited, self.target[0], self.target[1], best.cost, len(best),
                        len(clusters)))
        self.state = "EXEC_FRONTIER"
        self.steer(self.target, dist, now)

    def begin(self, target, now):
        self.target = np.array(target, float)
        self.target_since = now
        self.stopped_since = None
        self.sent = None
        self.sent_at = None

    def drop(self, target):
        with self.lock:
            self.map.give_up(target, self.give_up_radius)

    def finish(self, grid):
        known = float((grid != frontier_map.UNKNOWN).sum()) * self.map.res ** 2
        self.bus.log("[frontier] exploration finished: %d frontiers, %.1f m2 mapped"
                     % (self.visited, known))
        self.finish_ticks = 0
        self.state = "FINISH"

    def arrived(self, target):
        return np.hypot(*(self.pos[:2] - target)) < self.tolerance

    def still(self):
        """Neither under way nor turning on the spot. A walking robot turns
        on the spot before it walks to a goal at its side or behind it (5 s
        for half a turn), and its speed is then near zero."""
        return self.speed <= 0.05 and self.turn <= 0.1

    def stuck(self, now):
        if now - self.target_since > self.goal_timeout:
            return True
        if not self.still():
            self.stopped_since = None
        elif self.stopped_since is None:
            self.stopped_since = now
        elif now - self.stopped_since > self.stall_time:
            return True
        return False

    def still_frontier(self, clusters):
        """Is a frontier left within give_up_radius of the target?"""
        cell = np.array(self.map.cell(self.target))
        r2 = (self.give_up_radius / self.map.res) ** 2
        return any((((np.array(c.cells) - cell) ** 2).sum(1) <= r2).any() for c in clusters)

    # -- goals -----------------------------------------------------------

    def steer(self, target, dist, now):
        """Publish ``target`` (the walkable cell nearest to it) as the goal."""
        with self.lock:
            cell = self.map._nearest(np.isfinite(dist), self.map.cell(target), 1.0)
            cells = self.map.path(dist, cell) if cell is not None else []
        goal = np.array(self.map.point(cells[-1]) if cells else target, float)
        self.publish_path(cells, now)
        # Again only if it moved, or if the robot stands still with the old one.
        waiting = self.sent_at is not None and self.still() and now - self.sent_at > 3.0
        if self.sent is not None and np.hypot(*(goal - self.sent)) < 0.5 and not waiting:
            return
        self.sent = goal
        self.sent_at = now
        self.send_goal(rosio.Pose(now, self.frame, (goal[0], goal[1], self.altitude),
                                  (1.0, 0.0, 0.0, 0.0)))

    # -- RViz ------------------------------------------------------------

    def publish_map(self, grid, now):
        # grid is indexed [x, y], as the bus's map is
        self.send_map(rosio.Map(now, self.frame, tuple(self.map.origin), self.map.res, grid))

    def publish_frontiers(self, clusters, now):
        shapes, cells = [], []
        for c in clusters:
            cells += [tuple(self.map.point(cell)) + (0.02,) for cell in c.cells]
            shapes.append(rosio.Shape("sphere", "frontiers",
                                      tuple(self.map.point(c.goal)) + (self.altitude,),
                                      (0.2, 0.2, 0.2), (1.0, 0.25, 0.85, 0.7), []))
        if cells:
            shapes.append(rosio.Shape("boxes", "frontier_cells", (0.0, 0.0, 0.0),
                                      (self.map.res, self.map.res, 0.02), (1.0, 0.6, 0.0, 0.9),
                                      cells))
        self.send_frontiers(rosio.Shapes(now, self.frame, shapes))

    def publish_path(self, cells, now):
        points = [tuple(self.map.point(cell)) + (0.05,) for cell in cells]
        self.send_path(rosio.Route(now, self.frame, np.array(points).reshape(-1, 3)))


if __name__ == "__main__":
    bus = rosio.connect("frontier_explorer")
    FrontierExplorer(bus)
    bus.spin()
