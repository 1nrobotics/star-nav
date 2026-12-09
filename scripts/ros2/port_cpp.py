#!/usr/bin/env python3
"""The mechanical part of moving a C++ file from roscpp to star_nav_ros.

    scripts/ros2/port_cpp.py file.cpp [file.h ...]      rewrites the files

It renames what has one answer: message headers and types to their ROS 2
names, ROS_INFO to SNR_INFO, ros::Time to snr::Time. What needs a person is
left, and listed at the end with its line: publishers (their message type),
message pointers, node handles, parameters with a default.
"""

import re
import sys

MESSAGES = ("std_msgs", "geometry_msgs", "nav_msgs", "sensor_msgs", "visualization_msgs",
            "rosgraph_msgs", "quadrotor_msgs", "traj_utils", "trajectory_msgs")


def snake(name):
    """rosidl's file name of a message: PointCloud2 -> point_cloud2."""
    name = re.sub(r"(.)([A-Z][a-z]+)", r"\1_\2", name)
    name = re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", name)
    return name.lower()


RENAMES = [
    (r"#include\s*[<\"]ros/ros\.h[>\"]", "#include <star_nav_ros/ros.h>"),
    (r"#include\s*[<\"]ros/console\.h[>\"]", "#include <star_nav_ros/ros.h>"),
    (r"#include\s*[<\"]sensor_msgs/(image_encodings|point_cloud2_iterator|point_cloud_conversion)\.h[>\"]",
     r"#include <sensor_msgs/\1.hpp>"),
    (r"#include\s*[<\"]pcl_conversions/pcl_conversions\.h[>\"]", "#include <pcl_conversions/pcl_conversions.h>"),
    (r"#include\s*[<\"]cv_bridge/cv_bridge\.h[>\"]", "#include <cv_bridge/cv_bridge.h>"),
    (r"\bROS_(DEBUG|INFO|WARN|ERROR|FATAL)(_STREAM|_ONCE|_THROTTLE|_STREAM_THROTTLE|_STREAM_ONCE)?\b", r"SNR_\1\2"),
    (r"\bros::Time::now\(\)", "snr::now()"),
    (r"\bros::Time\(\)\.fromSec\(", "snr::Time("),
    (r"\bros::Publisher\s+(\w+)\s*=", r"auto \1 ="),
    (r"\bros::Subscriber\s+(\w+)\s*=", r"auto \1 ="),
    (r"\bros::NodeHandle\s+(\w+)\s*=\s*ros::NodeHandle\(\"~\"\);", r'snr::Node \1("~");'),
    (r"\bros::NodeHandle\s+(\w+)\(\"~\"\);", r'snr::Node \1("~");'),
    (r"\bros::NodeHandle\s+(\w+);", r"snr::Node \1;"),
    (r"\bros::init\(", "snr::init("),
    (r"\b\w+\.getParam\(", "snr::get_param("),
    (r"#include\s*[<\"]tf/transform_datatypes\.h[>\"]",
     "#include <tf2/LinearMath/Matrix3x3.h>\n#include <tf2/LinearMath/Quaternion.h>"),
    (r"\btf::(Matrix3x3|Quaternion|Vector3)\b", r"tf2::\1"),
    (r"\bros::WallTime::now\(\)\.toSec\(\)", "snr::wall_seconds()"),
    (r"\bros::Duration\(([^()]+)\)\.sleep\(\)", r"snr::sleep_clock(\1)"),
    (r"\.getNumSubscribers\(\)", ".subscribers()"),
    (r"\bros::Time\b", "snr::Time"),
    (r"\bros::Duration\b", "snr::Duration"),
    (r"\bros::Subscriber\b", "snr::Subscriber"),
    (r"\bros::Timer\b", "snr::Timer"),
    (r"\bros::Rate\b", "snr::Rate"),
    (r"\bros::ok\(\)", "snr::ok()"),
    (r"\bros::spin\(\)", "snr::spin()"),
    (r"\bros::spinOnce\(\)", "snr::spin_some()"),
    (r"\bros::shutdown\(\)", "snr::shutdown()"),
    (r"\.toSec\(\)", ".seconds()"),
    (r"([\w.\[\]]|->)+(\.|->)stamp\.seconds\(\)", lambda m: "snr::seconds(%s)" % m.group(0)[:-len(".seconds()")]),
]

# What is left for a person, and why
LEFT = [
    (r"\bros::Publisher\b", "snr::Publisher<M>: name the message type"),
    (r"\bros::NodeHandle\b", "snr::Node; parameters are snr::param(name, fallback)"),
    (r"(_msgs|traj_utils)::[\w:]*Ptr\b", "a callback takes const M&; a message is made by value"),
    (r"\bros::", "roscpp"),
    (r"\btf::", "tf: tf2's types, or Eigen"),
    (r"\.stamp\.seconds\(\)", "snr::seconds(header.stamp)"),
    (r"\.(getParam|param)\s*[<(]", "snr::param / snr::get_param"),
    (r"boost::bind|_1\b", "a lambda"),
    (r"\.(getNumSubscribers|getTopic)\(", "Publisher::subscribers()"),
]


def by_reference(text):
    """A function that takes `const M::ConstPtr& x` takes `const M& x`, and
    its body says x.field for x->field and x for *x. The same for the other
    ways a message's pointer is taken: `const M::Ptr& x`, and by value."""
    packages = "|".join(MESSAGES)
    # Any type's ConstPtr by reference; a message's pointer in any form
    # (GridMap::Ptr is a class's own pointer, and stays)
    pattern = re.compile(
        r"([(,]\s*)(?:const\s+([\w:]+?)(?:::ConstPtr|ConstPtr)\s*&"
        r"|(?:const\s+)?((?:%s)::[\w:]+?)(?:::ConstPtr|ConstPtr|::Ptr|Ptr)\s*&?)\s*(\w+)(?=\s*[,)])" % packages)
    at = 0
    while True:
        match = pattern.search(text, at)
        if not match:
            return text
        kind, name = match.group(2) or match.group(3), match.group(4)
        head = "%sconst %s& %s" % (match.group(1), kind, name)
        text = text[:match.start()] + head + text[match.end():]
        at = match.start() + len(head)
        open_at = text.find("{", at)
        semicolon = text.find(";", at)
        if open_at < 0 or (0 <= semicolon < open_at):
            continue  # a declaration
        depth, end = 0, open_at
        while end < len(text):
            depth += {"{": 1, "}": -1}.get(text[end], 0)
            if depth == 0:
                break
            end += 1
        body = text[open_at:end]
        body = re.sub(r"\b%s->" % name, name + ".", body)
        body = re.sub(r"\*%s\b" % name, name, body)
        text = text[:open_at] + body + text[end:]


def port(text):
    def include(match):
        package, name = match.group(1), match.group(2)
        return "#include <%s/msg/%s.hpp>" % (package, snake(name))

    packages = "|".join(MESSAGES)
    text = re.sub(r"#include\s*[<\"](%s)/([A-Z]\w*)\.h[>\"]" % packages, include, text)
    text = re.sub(r"\b(%s)::(?!msg::)(?!PointCloud2(?:Iterator|ConstIterator|Modifier))([A-Z]\w*)" % packages, r"\1::msg::\2", text)
    for pattern, to in RENAMES:
        text = re.sub(pattern, to, text)
    return by_reference(text)


def main(paths):
    for path in paths:
        with open(path) as source:
            text = port(source.read())
        with open(path, "w") as out:
            out.write(text)
        for number, line in enumerate(text.splitlines(), 1):
            for pattern, why in LEFT:
                if re.search(pattern, line):
                    print("%s:%d: %s\n    %s" % (path, number, why, line.strip()[:110]))
                    break


if __name__ == "__main__":
    main(sys.argv[1:])
