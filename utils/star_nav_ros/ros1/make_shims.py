#!/usr/bin/env python3
"""Writes the headers that give ROS 1's messages their ROS 2 names.

    python3 utils/star_nav_ros/ros1/make_shims.py

A node of this repository names a message as ROS 2 does:
    #include <nav_msgs/msg/odometry.hpp>      nav_msgs::msg::Odometry
Under ROS 1 that header is one of this directory's (include/), which says
that the name is ROS 1's nav_msgs::Odometry. A message that a node comes to
use is added to MESSAGES below, and this script is run again, on a computer
with ROS 1: it reads the messages' definitions, so that a message's header
brings the headers of the messages inside it, as ROS 2's does.
"""

import os
import re

MESSAGES = """
geometry_msgs/Point geometry_msgs/PointStamped geometry_msgs/PolygonStamped
geometry_msgs/Pose geometry_msgs/PoseStamped geometry_msgs/PoseWithCovarianceStamped
geometry_msgs/Quaternion geometry_msgs/TransformStamped geometry_msgs/Twist geometry_msgs/TwistStamped
geometry_msgs/Vector3
nav_msgs/OccupancyGrid nav_msgs/Odometry nav_msgs/Path
quadrotor_msgs/PositionCommand
rosgraph_msgs/Clock
sensor_msgs/Image sensor_msgs/Imu sensor_msgs/JointState sensor_msgs/Joy sensor_msgs/MultiDOFJointState
sensor_msgs/PointCloud2 sensor_msgs/PointField sensor_msgs/Range
std_msgs/Bool std_msgs/ColorRGBA std_msgs/Empty std_msgs/Float32 std_msgs/Float64 std_msgs/Header
std_msgs/Int8 std_msgs/Int32 std_msgs/String std_msgs/UInt32
trajectory_msgs/MultiDOFJointTrajectory
traj_utils/Bspline traj_utils/DataDisp traj_utils/MultiBsplines
visualization_msgs/Marker visualization_msgs/MarkerArray
""".split()

# Headers that are not a message's, and what they are under ROS 1
OTHERS = {
    "sensor_msgs/image_encodings.hpp": ["sensor_msgs/image_encodings.h"],
    "sensor_msgs/point_cloud2_iterator.hpp": ["sensor_msgs/point_cloud2_iterator.h",
                                              "sensor_msgs/msg/point_cloud2.hpp"],
}

NOTE = "// Written by star_nav_ros/ros1/make_shims.py: ROS 2's name of this header, under ROS 1\n"


def snake(name):
    """rosidl's file name of a message: PointCloud2 -> point_cloud2."""
    name = re.sub(r"(.)([A-Z][a-z]+)", r"\1_\2", name)
    name = re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", name)
    return name.lower()


BUILTIN = set("bool byte char int8 uint8 int16 uint16 int32 uint32 int64 uint64 float32 float64 "
              "string time duration".split())


def definition(here, package, name):
    """The .msg file: one of this repository's, or ROS 1's."""
    repo = os.path.join(here, "..", "..", "..")
    places = [os.path.join(repo, "utils", package, "msg"), os.path.join(repo, "planner", "ego", package, "msg")]
    places += [os.path.join(prefix, "share", package, "msg")
               for prefix in os.environ.get("CMAKE_PREFIX_PATH", "/opt/ros/noetic").split(":")]
    places.append(os.path.join("/opt/ros/noetic/share", package, "msg"))
    for place in places:
        path = os.path.join(place, name + ".msg")
        if os.path.isfile(path):
            return path
    raise SystemExit("no definition of %s/%s (is ROS 1 set up?)" % (package, name))


def inside(here, package, name):
    """The messages a message has as fields."""
    found = []
    with open(definition(here, package, name)) as source:
        for line in source:
            line = line.split("#")[0].strip()
            if not line or "=" in line:
                continue
            kind = line.split()[0].split("[")[0]
            if kind in BUILTIN:
                continue
            if kind == "Header":
                kind = "std_msgs/Header"
            if "/" not in kind:
                kind = package + "/" + kind
            if kind not in found:
                found.append(kind)
    return found


def write(root, path, body):
    full = os.path.join(root, path)
    os.makedirs(os.path.dirname(full), exist_ok=True)
    guard = "STAR_NAV_ROS_" + re.sub(r"\W", "_", path).upper()
    with open(full, "w") as out:
        out.write("%s#ifndef %s\n#define %s\n\n%s\n#endif\n" % (NOTE, guard, guard, body))


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.join(here, "include")
    todo, done = list(MESSAGES), []
    while todo:
        message = todo.pop(0)
        if message in done:
            continue
        done.append(message)
        package, name = message.split("/")
        fields = inside(here, package, name)
        todo += fields
        includes = "".join("#include <%s/msg/%s.hpp>\n" % (f.split("/")[0], snake(f.split("/")[1])) for f in fields)
        body = "#include <%s/%s.h>\n%s\nnamespace %s\n{\nnamespace msg\n{\nusing %s = ::%s::%s;\n}\n}  // namespace %s\n" % (
            package, name, includes, package, name, package, name, package)
        write(root, "%s/msg/%s.hpp" % (package, snake(name)), body)
    for path, includes in OTHERS.items():
        write(root, path, "".join("#include <%s>\n" % include for include in includes))
    print("%d headers in %s" % (len(done) + len(OTHERS), root))


if __name__ == "__main__":
    main()
