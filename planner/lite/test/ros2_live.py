#!/usr/bin/env python3
"""Checks the lite planner as another ROS 2 node sees it, with the Lite3 in
the house (ros2_mission.sh starts the simulator's bridge and the planner, and
then this). Written with rclpy alone, not with the package's bus: what a
node, RViz or a driver of somebody else's gets from the planner's topics.

    ros2_live.py start                    at the robot's start, before the mission
    ros2_live.py end --bridge-pid PID     after it, the house seen

start   the topics' quality of service and the parameters; the command's
        rate and time; a person's command (followed, then refused at a wall);
        a goal as RViz sends it, with the route and the map; a goal that
        takes another one's place
end     a goal outside the house (unreachable); then the bridge is stopped
        and this node gives the clock: the planner stops the robot
        (no_odometry), and takes odometry and scans from best-effort
        publishers (no_scan, then on)

Every time is the simulator's (/clock). Ends with 0 when every check passed.
"""

import argparse
import math
import os
import signal
import struct
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String

# The Lite3's settings as ros2_mission.sh gives them (a profile), and two
# that keep their defaults
EXPECTED = {"robot_length": 0.61, "robot_width": 0.39, "max_vel": 0.6, "turn_room": 0.5,
            "max_turn": 0.7, "odom_timeout": 0.5, "frame": "world", "use_sim_time": True,
            "cmd_stamped": True}
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Failed(Exception):
    pass


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def cloud_of(points, stamp, frame):
    msg = PointCloud2()
    msg.header.stamp, msg.header.frame_id = stamp, frame
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate("xyz")]
    msg.point_step, msg.row_step, msg.is_dense = 12, 12 * len(points), True
    msg.data = b"".join(struct.pack("<3f", *p) for p in points)
    return msg


class Live(Node):

    def __init__(self):
        super().__init__("lite_live")
        self.clock = None   # the simulator's time
        self.own_clock = None  # this node gives /clock (the bridge is stopped)
        self.odom = None
        self.states = []    # (time, state)
        self.cmds = []      # (time, stamp, forward, sideways, turn)
        self.blocked = []   # (time, bool)
        self.routes = []
        self.map = None
        self.passed = 0
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        # Reliable, as a node that asks for nothing subscribes
        self.odom_sub = self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(TwistStamped, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(Bool, "/cmd_vel_manual/blocked",
                                 lambda m: self.blocked.append((self.clock, m.data)), 10)
        self.create_subscription(Path, "/lite_nav/route", self.routes.append, 10)
        # Latched topics: the last message, sent before this node was there
        self.create_subscription(String, "/lite_nav/state",
                                 lambda m: self.states.append((self.clock, m.data)), LATCHED)
        self.create_subscription(OccupancyGrid, "/lite_nav/map", self.on_map, LATCHED)
        self.send_goal = self.create_publisher(PoseStamped, "/move_base_simple/goal", 10)
        self.send_manual = self.create_publisher(TwistStamped, "/cmd_vel_manual", 10)
        self.get_parameters = self.create_client(GetParameters, "/lite_nav/get_parameters")

    # -- what arrives --------------------------------------------------------

    def on_clock(self, msg):
        if self.own_clock is None:
            self.clock = seconds(msg.clock)

    def on_odom(self, msg):
        self.odom = msg

    def on_cmd(self, msg):
        t = msg.twist
        self.cmds.append((self.clock, seconds(msg.header.stamp), t.linear.x, t.linear.y,
                          t.angular.z))

    def on_map(self, msg):
        self.map = msg

    @property
    def xy(self):
        p = self.odom.pose.pose.position
        return p.x, p.y

    @property
    def yaw(self):
        q = self.odom.pose.pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    @property
    def state(self):
        return self.states[-1][1] if self.states else None

    def left(self, x, y):
        return math.hypot(x - self.xy[0], y - self.xy[1])

    # -- waiting, in the simulator's time ------------------------------------

    def spin(self):
        rclpy.spin_once(self, timeout_sec=0.01)
        if self.own_clock is not None:
            self.own_clock()

    def wait(self, seconds_, until=None, each=None, period=0.1):
        """Spins for ``seconds_`` of the simulator's time, or until until()
        is true (and says whether it was). each() is called every
        ``period`` of them."""
        wall = time.monotonic()
        while self.clock is None:
            self.spin()
            if time.monotonic() - wall > 20.0:
                raise Failed("no /clock: is the bridge there, and the simulator?")
        end, due, wall = self.clock + seconds_, self.clock, time.monotonic()
        while self.clock < end:
            if until is not None and until():
                return True
            if each is not None and self.clock >= due:
                due += period
                each()
            self.spin()
            if time.monotonic() - wall > 20.0 * seconds_ + 20.0:
                raise Failed("the clock stands still at %.2f s" % self.clock)
        return bool(until is not None and until())

    def check(self, what, ok, detail=""):
        if not ok:
            raise Failed("%s%s" % (what, ": " + detail if detail else ""))
        self.passed += 1
        print("  ok   %s%s" % (what, " (" + detail + ")" if detail else ""), flush=True)

    def stamp(self):
        sec = int(self.clock)
        msg = Clock()
        msg.clock.sec, msg.clock.nanosec = sec, int((self.clock - sec) * 1e9)
        return msg.clock

    def goal(self, x, y):
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = self.stamp(), "world"
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.w = 1.0
        self.send_goal.publish(msg)

    def manual(self, forward, sideways, turn):
        msg = TwistStamped()
        msg.header.stamp = self.stamp()
        msg.twist.linear.x, msg.twist.linear.y = float(forward), float(sideways)
        msg.twist.angular.z = float(turn)
        self.send_manual.publish(msg)

    # -- the checks ----------------------------------------------------------

    def heard(self):
        """What this node sends before the planner has found it is lost: a
        goal is sent once, and its topic is not latched."""
        found = self.wait(10.0, lambda: self.odom is not None and self.state and min(
            p.get_subscription_count() for p in (self.send_goal, self.send_manual)) > 0)
        self.check("the planner is there and has found this node", found, "%s" % self.state)
        self.wait(0.5)

    def topics(self):
        """Who is there, and what each topic asks or offers."""
        self.check("the simulator's odometry arrives, for a reliable subscriber",
                   self.wait(10.0, lambda: self.odom is not None))
        # The checks count on where the house's walls are from the start
        self.check("the robot is at its start (a simulator started for this run)",
                   self.left(0.0, 0.0) < 0.15 and abs(self.yaw) < 0.15,
                   "%.2f, %.2f, heading %.2f rad" % (self.xy[0], self.xy[1], self.yaw))
        self.check("the planner's state is latched", self.wait(5.0, lambda: self.state),
                   "%s" % self.state)
        self.check("the planner is idle without a goal", self.state == "idle", self.state)

        def qos(topic, node, publisher):
            infos = (self.get_publishers_info_by_topic(topic) if publisher
                     else self.get_subscriptions_info_by_topic(topic))
            found = [i.qos_profile for i in infos if i.node_name == node]
            if not found:
                raise Failed("%s: %s is not there" % (topic, node))
            return found[0]
        for topic in ("/lite_nav/state", "/lite_nav/map", "/lite_nav/route"):
            q = qos(topic, "lite_nav", True)
            self.check("%s is offered latched and reliable" % topic,
                       q.durability == DurabilityPolicy.TRANSIENT_LOCAL
                       and q.reliability == ReliabilityPolicy.RELIABLE)
        q = qos("/cmd_vel", "lite_nav", True)
        self.check("/cmd_vel is offered reliable", q.reliability == ReliabilityPolicy.RELIABLE)
        for topic in ("/odom", "/cloud"):
            q = qos(topic, "lite_nav", False)
            self.check("%s is asked for best effort (any publisher will do)" % topic,
                       q.reliability == ReliabilityPolicy.BEST_EFFORT)

    def parameters(self):
        if not self.get_parameters.wait_for_service(timeout_sec=10.0):
            raise Failed("no /lite_nav/get_parameters")
        names = sorted(EXPECTED)
        future = self.get_parameters.call_async(GetParameters.Request(names=names))
        wall = time.monotonic()
        while not future.done() and time.monotonic() - wall < 10.0:
            self.spin()
        if not future.done():
            raise Failed("/lite_nav/get_parameters does not answer")
        for name, value in zip(names, future.result().values):
            got = {1: value.bool_value, 2: value.integer_value, 3: value.double_value,
                   4: value.string_value}.get(value.type)
            self.check("parameter %s" % name, got == EXPECTED[name] and type(got) is type(
                EXPECTED[name]), "%r" % (got,))

    def idle_commands(self):
        self.wait(0.5)
        del self.cmds[:]
        self.wait(3.0)
        n = len(self.cmds)
        self.check("commands at 20 Hz of the simulator's time while idle", 54 <= n <= 66,
                   "%d in 3 s" % n)
        self.check("they are a stop", all(c[2:] == (0.0, 0.0, 0.0) for c in self.cmds))
        late = max(abs(c[0] - c[1]) for c in self.cmds)
        self.check("they are stamped with the simulator's time", late < 0.1,
                   "at most %.3f s off /clock" % late)

    def a_persons_command(self):
        # The robot stands between two walls, 0.55 m ahead of it and behind
        # it; the way along them (to its left) is free. The Lite3's policy
        # does not walk sideways, so it is turned first
        del self.cmds[:], self.blocked[:]
        sent = [0]

        def turn_left():
            sent[0] += 1
            self.manual(0.0, 0.0, 0.6)
        turned = self.wait(8.0, lambda: self.yaw > 1.45, each=turn_left)
        self.check("a person's command: the state is manual", self.state == "manual", self.state)
        self.check("it goes out as it came in",
                   all(c[2:] == (0.0, 0.0, 0.6) for c in self.cmds[1:]) and len(self.cmds) > 10,
                   "%d of %d sent" % (len(self.cmds), sent[0]))
        self.check("only it goes out: the planner sends nothing meanwhile",
                   len(self.cmds) <= sent[0] + 1)
        self.check("the robot turned to its left", turned, "heading %.2f rad" % self.yaw)
        y0 = self.xy[1]
        self.wait(3.0, each=lambda: self.manual(0.3, 0.0, 0.0))
        self.check("it is not refused where the way is free",
                   self.blocked and not any(b for _, b in self.blocked))
        self.wait(1.0)
        self.check("the robot walked forward", self.xy[1] - y0 > 0.5,
                   "%.2f m" % (self.xy[1] - y0))
        self.check("the planner is back after the last one", self.state == "idle", self.state)
        # Back towards the wall, and into it
        turned = self.wait(8.0, lambda: self.yaw < 0.1, each=lambda: self.manual(0.0, 0.0, -0.6))
        self.check("the robot turned back", turned, "heading %.2f rad" % self.yaw)
        del self.cmds[:], self.blocked[:]
        x0 = self.xy[0]
        refused = self.wait(10.0, lambda: len(self.blocked) >= 10 and all(
            b for _, b in self.blocked[-10:]), each=lambda: self.manual(0.3, 0.0, 0.0))
        self.check("towards a wall it is refused (manual_blocked)", refused,
                   "after %.2f m" % (self.xy[0] - x0))
        self.check("and what goes out is a stop", self.cmds[-1][2:] == (0.0, 0.0, 0.0),
                   "%r" % (self.cmds[-1][2:],))
        self.check("the wall is still ahead", self.xy[0] < 0.55 - 0.305, "x %.2f" % self.xy[0])
        self.wait(1.0)

    def arrives(self, x, y, limit, what):
        began = self.clock
        ok = self.wait(limit, lambda: self.state == "arrived" and self.states[-1][0] > began)
        self.check(what, ok, "%s after %.1f s, %.2f m left" % (
            self.state, self.clock - began, self.left(x, y)))
        self.check("it stands within 0.3 m of the goal", self.left(x, y) < 0.3)

    def a_goal(self):
        del self.routes[:], self.cmds[:]
        first = len(self.states)
        self.goal(0.0, 2.5)
        self.arrives(0.0, 2.5, 60.0, "a goal as RViz sends it: arrived")
        seen = [s for _, s in self.states[first:]]
        self.check("on the way it was moving", "moving" in seen, " ".join(seen))
        self.check("a route came", len(self.routes) > 0, "%d" % len(self.routes))
        route = self.routes[-1]
        end = route.poses[-1].pose.position
        self.check("the route is in the map's frame and ends at the goal",
                   route.header.frame_id == "world" and math.hypot(end.x, end.y - 2.5) < 0.15,
                   "%d points to %.2f, %.2f" % (len(route.poses), end.x, end.y))
        fastest = max(c[2] for c in self.cmds)
        self.check("it walked no faster than max_vel", 0.3 < fastest <= 0.6 + 1e-6,
                   "%.2f m/s" % fastest)
        self.check("the map is latched", self.wait(3.0, lambda: self.map is not None))
        info = self.map.info
        walls = sum(1 for c in self.map.data if c == 100)
        self.check("the map: 50 x 50 m in 0.1 m cells, in the map's frame, with walls in it",
                   (info.width, info.height) == (500, 500) and abs(info.resolution - 0.1) < 1e-6
                   and self.map.header.frame_id == "world" and walls > 100,
                   "%d cells are obstacles" % walls)

    def a_near_goal(self):
        """From standing, a goal so near that the speed towards it is the
        planner's slowest: a walking policy does not follow a command below
        its own slowest walk (the Lite3's: 0.2 m/s or less)."""
        self.wait(2.0)
        x, y = self.xy
        gx, gy = x + 0.3 * math.cos(self.yaw), y + 0.3 * math.sin(self.yaw)
        del self.cmds[:]
        self.goal(gx, gy)
        self.arrives(gx, gy, 15.0, "a goal 0.3 m ahead of where it stands: arrived")
        # The planner stops it 0.2 m from the goal (goal_tolerance)
        self.check("it walked there", self.left(x, y) > 0.05 and self.left(gx, gy) < 0.25,
                   "%.2f m, %.2f m left" % (self.left(x, y), self.left(gx, gy)))
        walks = [math.hypot(c[2], c[3]) for c in self.cmds if c[2] or c[3]]
        self.check("no command to walk was below min_vel", walks and min(walks) >= 0.25 - 1e-6,
                   "%.2f m/s" % (min(walks) if walks else 0.0))

    def another_goal(self):
        self.goal(0.0, 4.6)
        on_its_way = self.wait(30.0, lambda: self.state == "moving" and self.xy[1] > 3.2)
        self.check("on its way to a goal", on_its_way, "y %.2f" % self.xy[1])
        self.goal(0.0, 2.2)
        nearest = [self.left(0.0, 4.6)]
        began = self.clock

        def there():
            nearest[0] = min(nearest[0], self.left(0.0, 4.6))
            return self.state == "arrived" and self.states[-1][0] > began
        ok = self.wait(60.0, there)
        self.check("a new goal takes the old one's place: arrived", ok and self.left(
            0.0, 2.2) < 0.3, "%s, %.2f m left" % (self.state, self.left(0.0, 2.2)))
        self.check("it did not go on to the old one", nearest[0] > 0.6,
                   "no nearer than %.2f m" % nearest[0])

    def a_goal_outside(self):
        # North of the house's wall (y = 5.5): after the mission the planner
        # has seen every wall, and there is no way out
        began = self.clock
        self.goal(0.0, 7.5)
        ok = self.wait(90.0, lambda: self.state == "unreachable" and self.states[-1][0] > began)
        self.check("a goal outside the house: unreachable", ok, "%s after %.1f s at %.2f, %.2f" % (
            self.state, self.clock - began, self.xy[0], self.xy[1]))
        self.check("it went as near as it gets and stayed inside", 4.0 < self.xy[1] < 5.3,
                   "y %.2f" % self.xy[1])
        del self.cmds[:]
        self.wait(2.0)
        self.check("it stands still there", len(self.cmds) > 30 and all(
            c[2:] == (0.0, 0.0, 0.0) for c in self.cmds))

    def watchdogs(self, bridge_pid):
        last = self.odom
        os.kill(bridge_pid, signal.SIGTERM)
        # The clock is this node's from here on: 10 ms a step
        clock = self.create_publisher(Clock, "/clock", 10)
        wall = [time.monotonic()]

        def own_clock():
            if time.monotonic() - wall[0] >= 0.01:
                wall[0] += 0.01
                self.clock += 0.01
                msg = Clock()
                msg.clock = self.stamp()
                clock.publish(msg)
        self.own_clock = own_clock
        del self.cmds[:]
        stopped = self.clock
        ok = self.wait(2.0, lambda: self.state == "no_odometry")
        self.check("the bridge is stopped: no_odometry", ok, "%s after %.2f s" % (
            self.state, self.clock - stopped))
        del self.cmds[:]
        self.wait(2.0)
        self.check("the command is a stop, and still sent at 20 Hz",
                   34 <= len(self.cmds) <= 46 and all(c[2:] == (0.0, 0.0, 0.0) for c in self.cmds),
                   "%d in 2 s" % len(self.cmds))
        # Odometry again, from a best-effort publisher (a driver's sensor
        # data); the goal is still there, so the scans are missed next
        self.destroy_subscription(self.odom_sub)  # reliable: not for that publisher
        odom = self.create_publisher(Odometry, "odom", qos_profile_sensor_data)

        def send_odom():
            last.header.stamp = self.stamp()
            odom.publish(last)
        ok = self.wait(4.0, lambda: self.state == "no_scan", each=send_odom, period=0.05)
        self.check("odometry from a best-effort publisher is taken: no_scan now", ok, self.state)
        # Scans again: the floor round the robot
        cloud = self.create_publisher(PointCloud2, "cloud", qos_profile_sensor_data)
        x, y = self.xy
        floor = [(x + 0.1 * i, y + 0.1 * j, 0.0) for i in range(-10, 11) for j in range(-10, 11)]
        ticks = [0]

        def send_both():
            send_odom()
            ticks[0] += 1
            if ticks[0] % 2 == 0:
                cloud.publish(cloud_of(floor, self.stamp(), "world"))
        ok = self.wait(4.0, lambda: self.state not in ("no_scan", "no_odometry"), each=send_both,
                       period=0.05)
        self.check("scans from a best-effort publisher are taken: the planner goes on", ok,
                   self.state)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("phase", choices=("start", "end"))
    parser.add_argument("--bridge-pid", type=int, help="lite_sim_bridge.py, for end to stop")
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if args.phase == "end" and args.bridge_pid is None:
        parser.error("end needs --bridge-pid")
    rclpy.init(args=sys.argv)
    live = Live()
    try:
        if args.phase == "start":
            live.heard()
            live.topics()
            live.parameters()
            live.idle_commands()
            live.a_persons_command()
            live.a_goal()
            live.a_near_goal()
            live.another_goal()
        else:
            live.heard()
            live.a_goal_outside()
            live.watchdogs(args.bridge_pid)
    except Failed as failed:
        print("  FAILED  %s" % failed, flush=True)
        print("  the planner's states: %s" % " ".join(s for _, s in live.states[-12:]))
        sys.exit(1)
    finally:
        rclpy.try_shutdown()
    print("LIVE CHECKS PASSED: %s, %d checks" % (args.phase, live.passed))


if __name__ == "__main__":
    main()
