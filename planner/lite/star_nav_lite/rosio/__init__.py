"""The only part of this package that touches ROS.

A node written against a *bus* runs under ROS 1 (rospy), under ROS 2 (rclpy)
and in a test without either (local.Hub). The bus gives it what a node needs
and nothing more:

  bus.param(name, default)                 a private parameter
  bus.global_param(name, default)          a parameter that is not the
                                           node's, by its full name
                                           (/planner/backend; /robot: the
                                           ones below it, as a dictionary).
                                           ROS 1: the parameter server.
                                           ROS 2 has none: what the launch
                                           files set (star_nav_ros.roslaunch
                                           sends it on PARAMS_TOPIC), which
                                           comes after the node started
  bus.now()                                seconds, ROS time
  bus.subscribe(kind, topic, callback)     callback(value)
                                           sensor=True: only the newest
                                           message counts, from a sensor's
                                           driver or the simulator (odometry,
                                           scans). newest=True: the same of
                                           a topic a node of ours sends, when
                                           its messages are large (a terrain
                                           map); ros2.py has why they differ
  bus.advertise(kind, topic) -> send       send(value)
                                           latched=True, on both sides: who
                                           subscribes later gets the last one
  bus.timer(period, callback)
  bus.log(text, level)                     info, warn or error
  bus.argv()                               the command line without ROS's part
  bus.ok(), bus.spin(until=None)
  bus.wait(seconds)                        lets this long pass (this
                                           computer's clock) with the node at
                                           work: for a test, which goes on
                                           afterwards
  bus.threads                              whether the node may start threads
                                           of its own (not in a test)

A topic is named as in rospy: relative ("odom"), absolute ("/cmd_vel") or
private ("~state"). Messages do not reach the node: each *kind* of topic has
a plain value, the same under both ROS versions.

  kind       message                       value
  odom       nav_msgs/Odometry             Odom
  pose       geometry_msgs/PoseStamped     Pose
  cloud      sensor_msgs/PointCloud2       Cloud
  velocity   geometry_msgs/TwistStamped    Velocity
  twist      geometry_msgs/Twist           Velocity (its time is not sent)
  path       nav_msgs/Path                 Route
  grid       nav_msgs/OccupancyGrid        Map
  bool       std_msgs/Bool                 bool
  string     std_msgs/String               str
  clock      rosgraph_msgs/Clock           seconds
  point      geometry_msgs/PointStamped    Point
  terrain    sensor_msgs/PointCloud2       Cloud with points (n, 4): x, y, z
                                           and intensity
  count      std_msgs/UInt32               int
  tf         tf2_msgs/TFMessage            Frame (one transform; send it on
                                           /tf)
  log        rosgraph_msgs/Log (ROS 1),    Line (subscribe to /rosout; not
             rcl_interfaces/Log (ROS 2)    sent)
  shapes     visualization_msgs/           Shapes: what RViz is to draw, in
             MarkerArray                   place of what the topic showed
                                           before
  empty      std_msgs/Empty                None
  image      sensor_msgs/Image             Image
  hands      sensor_msgs/                  Hands: where a robot's hands are
             MultiDOFJointState
  reach      trajectory_msgs/              Reach: where they are to be, and in
             MultiDOFJointTrajectory       how many seconds
  joints     sensor_msgs/JointState        Joints: how far each hand is open

convert.py turns one into the other for both ROS versions (the message
packages have the same names and fields in both; the time stamp's two fields
do not). ros1.py and ros2.py are the two buses.
"""

import collections
import math
import os

# t: seconds; frame: the header's frame_id; quat: w, x, y, z
Odom = collections.namedtuple("Odom", "t frame pos quat vel omega")
Pose = collections.namedtuple("Pose", "t frame pos quat")
# points: (n, 3) float32
Cloud = collections.namedtuple("Cloud", "t frame points")
# Body frame: m/s forward and sideways (to the left), rad/s
Velocity = collections.namedtuple("Velocity", "t forward sideways turn")
# points: (n, 2) or (n, 3)
Route = collections.namedtuple("Route", "t frame points")
# origin: x, y of the corner; cells: (cells along x, cells along y) int8
Map = collections.namedtuple("Map", "t frame origin res cells")
Point = collections.namedtuple("Point", "t frame pos")
# Where the frame "child" is in "frame"
Frame = collections.namedtuple("Frame", "t frame child pos quat")
# What a node logged. name: the node's, as ROS 1 writes it (/lite_nav);
# level: debug, info, warn, error or fatal
Line = collections.namedtuple("Line", "t name level text")
# Shapes to draw. kind: sphere, cylinder or box at pos, of size (x, y, z);
# boxes: one box of that size at each of points; line: through points,
# size[0] wide. name: the group it is shown in; color: r, g, b, a (0 to 1)
Shape = collections.namedtuple("Shape", "kind name pos size color points")
Shapes = collections.namedtuple("Shapes", "t frame shapes")
# A camera's picture as sensor_msgs/Image has it. step: bytes in a row;
# data: bytes, height * step of them
Image = collections.namedtuple("Image", "t frame encoding width height step data")
# poses: name -> (pos, quat)
Hands = collections.namedtuple("Hands", "t frame poses")
# No poses: a goal without a point
Reach = collections.namedtuple("Reach", "t frame poses seconds")
# positions: name -> value
Joints = collections.namedtuple("Joints", "t positions")

# Where star_nav_ros.roslaunch sends the parameters of a launch file under
# ROS 2 (its PARAMS_TOPIC): std_msgs/String, latched, a JSON dictionary of
# every parameter by its full name
PARAMS_TOPIC = "/star_nav/launch_params"


def param_of(params, name, default):
    """``name`` among parameters held by their full names: its value or,
    for a group, a dictionary of the ones below it (as rospy.get_param
    gives one)."""
    if name in params:
        return params[name]
    prefix = name.rstrip("/") + "/"
    found = {}
    for key, value in params.items():
        if key.startswith(prefix):
            at = found
            parts = key[len(prefix):].split("/")
            for part in parts[:-1]:
                at = at.setdefault(part, {})
            at[parts[-1]] = value
    return found or default


def yaw_of(quat):
    """Heading (rad) of a quaternion w, x, y, z."""
    w, x, y, z = quat
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_of(yaw):
    """The quaternion (w, x, y, z) of a heading."""
    return (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))


def connect(name):
    """The bus of the ROS version whose environment is sourced
    (ROS_VERSION), as a node called ``name``."""
    version = os.environ.get("ROS_VERSION", "")
    if version == "1":
        from star_nav_lite.rosio.ros1 import Ros1Bus
        return Ros1Bus(name)
    if version == "2":
        from star_nav_lite.rosio.ros2 import Ros2Bus
        return Ros2Bus(name)
    raise RuntimeError("ROS_VERSION is '%s': source the setup file of ROS 1 or ROS 2 first"
                       % version)
