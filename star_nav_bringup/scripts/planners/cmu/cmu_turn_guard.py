#!/usr/bin/env python3
"""Gives a legged robot room before it turns on the spot (CMU backend).

CMU's path follower turns the robot on the spot wherever it stands when the
path leaves in another direction, and the local planner checks the path, not
the turn. A turn sweeps the robot's corners and legs round its centre: the
Lite3 reaches 0.40 m. Measured over 403 turns (skills/planner-lab, round 3):
a turn that began with 0.50 m between the robot's centre and the nearest
obstacle never came within 0.10 m of one; of those that began with less, a
third did, and all of them had the room a step of 0.18 m or less away.

This node stands between the path follower and the robot. While the planner
asks for a turn on the spot and an obstacle is nearer than ``turn_room`` to
the robot's centre, the command it sends has a velocity towards where the
room is larger, and the turn waits: no turn rate at ``reach`` or less of
room, all of it at ``turn_room``. Everything else passes unchanged, and so
does the turn when no step gives more room or after ``patience`` seconds.
With ``turn_room`` 0 every command passes unchanged.

Obstacles are the points of CMU's terrain map higher than
``obstacle_height`` above the ground.

  cmd_planned (geometry_msgs/TwistStamped, body frame), odom (nav_msgs/Odometry),
  terrain_map (sensor_msgs/PointCloud2, intensity = height above the ground)
    ->  cmd_vel (geometry_msgs/TwistStamped: forward, sideways, turn rate)
"""

import math

import numpy as np
import rospy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

# A turn on the spot, as the path follower commands it: no speed forward
# (m/s) and a turn rate (rad/s).
SLOW, TURNING = 0.05, 0.2


def cloud_xyi(msg):
    """x, y, intensity of a PointCloud2 with float32 fields, (n, 3)."""
    off = {f.name: f.offset for f in msg.fields}
    names = ["x", "y", "intensity"]
    dt = np.dtype({"names": names, "formats": ["<f4"] * 3,
                   "offsets": [off[k] for k in names], "itemsize": msg.point_step})
    a = np.frombuffer(msg.data, dt, count=msg.width * msg.height)
    pts = np.stack([a[k] for k in names], 1)
    return pts[np.isfinite(pts).all(1)]


class Guard:
    """What to send for what the planner asked (no ROS)."""

    def __init__(self, turn_room=0.0, reach=0.40, step_speed=0.3, gain=3.0, patience=3.0,
                 probe=0.05):
        self.turn_room = turn_room
        self.reach = reach
        self.step_speed = step_speed
        self.gain = gain  # 1/s: room missing -> speed of the step
        self.patience = patience
        self.probe = probe  # m: how far it looks for more room
        self.since = None  # when this turn's waiting began
        angles = np.arange(16) * (math.pi / 8.0)
        self.ring = np.stack([np.cos(angles), np.sin(angles)], 1)

    def room(self, points, xy):
        """Distance from xy to the nearest of the points (m)."""
        return float(np.sqrt(((points - xy) ** 2).sum(1).min()))

    def command(self, now, forward, turn, pos, yaw, points):
        """(forward, sideways, turn) to send, and the room when it stepped (else None)."""
        asked = (forward, 0.0, turn)
        if self.turn_room <= 0.0 or abs(forward) >= SLOW or abs(turn) <= TURNING:
            self.since = None
            return asked, None
        if points is None or not len(points):
            return asked, None
        pos = np.asarray(pos, float)
        room = self.room(points, pos)
        if room >= self.turn_room:
            return asked, None
        if self.since is None:
            self.since = now
        if now - self.since > self.patience:
            return asked, None
        around = [self.room(points, pos + self.probe * d) for d in self.ring]
        best = int(np.argmax(around))
        if around[best] <= room + 1e-3:
            return asked, None  # no step gives more room: as the planner asked
        speed = min(self.step_speed, max(0.1, self.gain * (self.turn_room - room)))
        wx, wy = speed * self.ring[best]
        c, s = math.cos(yaw), math.sin(yaw)
        share = (room - self.reach) / max(self.turn_room - self.reach, 1e-6)
        return (c * wx + s * wy, -s * wx + c * wy, turn * min(max(share, 0.0), 1.0)), room


class GuardNode:

    def __init__(self):
        self.guard = Guard(
            turn_room=rospy.get_param("~turn_room", 0.0),
            reach=rospy.get_param("~reach", 0.40),
            step_speed=rospy.get_param("~step_speed", 0.3),
            patience=rospy.get_param("~patience", 3.0))
        self.obstacle_height = rospy.get_param("~obstacle_height", 0.15)
        self.pose = None  # x, y, yaw
        self.points = None  # obstacles round the robot, (n, 2)

        self.pub = rospy.Publisher("cmd_vel", TwistStamped, queue_size=5, tcp_nodelay=True)
        rospy.Subscriber("cmd_planned", TwistStamped, self.on_command, queue_size=5,
                         tcp_nodelay=True)
        if self.guard.turn_room > 0.0:
            rospy.Subscriber("odom", Odometry, self.on_odom, queue_size=1)
            rospy.Subscriber("terrain_map", PointCloud2, self.on_terrain, queue_size=1,
                             buff_size=2 ** 24)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                          1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def on_terrain(self, msg):
        if self.pose is None:
            return
        pts = cloud_xyi(msg)
        pts = pts[pts[:, 2] > self.obstacle_height, :2]
        # A step is a few cm: what is within reach of it and no more.
        near = ((pts - np.array(self.pose[:2])) ** 2).sum(1) < 1.5 ** 2
        self.points = pts[near].astype(float)

    def on_command(self, msg):
        pose = self.pose
        if pose is None:
            self.pub.publish(msg)
            return
        (forward, sideways, turn), room = self.guard.command(
            rospy.get_time(), msg.twist.linear.x, msg.twist.angular.z, pose[:2], pose[2],
            self.points)
        if room is not None:
            rospy.loginfo_throttle(2.0, "[turn_guard] %.2f m of room at (%.2f, %.2f): stepping "
                                   "away before the turn" % (room, pose[0], pose[1]))
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = forward, sideways, turn
        self.pub.publish(msg)


if __name__ == "__main__":
    rospy.init_node("cmu_turn_guard")
    GuardNode()
    rospy.spin()
