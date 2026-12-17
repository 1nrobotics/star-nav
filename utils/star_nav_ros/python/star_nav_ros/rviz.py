"""RViz under ROS 2 with a configuration written for ROS 1.

    python3 -m star_nav_ros.rviz -d star_nav_bringup/config/star_nav_legged.rviz

The configurations (.rviz) are written once, with RViz under ROS 1. This
module rewrites one for rviz2 and starts rviz2 with it; a launch file's
<node pkg="rviz" type="rviz" args="-d ..."> is started this way under
ROS 2 (star_nav_ros.roslaunch), and so is RViz in its own terminal next to
a navigation that runs already. What follows ``--`` goes to rviz2.

convert() is the rewriting and uses no ROS: a configuration's text in, the
text for rviz2 out.

What ROS 2 changes:

* A plugin's class has another package: rviz/PointCloud2 is
  rviz_default_plugins/PointCloud2, a panel and a group of displays are
  rviz_common's (rviz/Displays is rviz_common/Displays). A class of
  another package (a panel of our own) stays when that package is built
  for ROS 2 and is left out when it is not.
* A display's topic is "Topic" in every display (a marker's was "Marker
  Topic", an image's "Image Topic") and carries how it is taken: how many
  messages are kept (it was "Queue Size"), reliably or best effort (it was
  "Unreliable"), and whether the last message sent before is asked for (a
  latched topic). rviz2 gets nothing from a latched topic it takes the
  common way when the message was sent before it started, and nothing from
  a topic that is not latched when it asks for the last message. So main()
  looks at who publishes each topic and takes it as it is sent; it waits
  for the publishers of the displays that are on (``--wait`` seconds at
  most, 5 by default).
"""

import argparse
import os
import sys
import tempfile
import time

import yaml

# rviz's own classes that rviz_common has under ROS 2; every other one of
# rviz's is in rviz_default_plugins
COMMON = ("Displays", "Group", "Selection", "Time", "Tool Properties", "Views")
# What a display called its topic under ROS 1
TOPIC_KEYS = ("Topic", "Marker Topic", "Image Topic")
# Of a display's topic under ROS 1, with no meaning in rviz2
GONE = ("Queue Size", "Unreliable", "Transport Hint")

VOLATILE, LATCHED = "Volatile", "Transient Local"
RELIABLE, BEST_EFFORT = "Reliable", "Best Effort"


def ros2_class(name, have=None):
    """A plugin's class under ROS 2; None: its package is not there."""
    package, _, kind = name.partition("/")
    if package == "rviz" and kind:
        return ("rviz_common/" if kind in COMMON else "rviz_default_plugins/") + kind
    if not kind or have is None or have(package):
        return name
    return None


def _walk(item, have, how, topics, left_out, on=True):
    """Rewrites a part of a configuration in place. ``topics``: the topics
    of the displays that are on are added to it."""
    if isinstance(item, list):
        kept = []
        for part in item:
            name = part.get("Class") if isinstance(part, dict) else None
            if name and ros2_class(name, have) is None:
                left_out.append(name)
                continue
            _walk(part, have, how, topics, left_out, on)
            kept.append(part)
        item[:] = kept
    elif isinstance(item, dict):
        if item.get("Class"):
            item["Class"] = ros2_class(item["Class"], have)
        on = on and item.get("Enabled", True) is not False
        for key in TOPIC_KEYS:
            if isinstance(item.get(key), str):
                topic = item.pop(key)
                durability, reliability = how(topic) if how else (VOLATILE, RELIABLE)
                if item.get("Unreliable") is True:
                    reliability = BEST_EFFORT
                item["Topic"] = {"Depth": int(item.get("Queue Size", 5)),
                                 "Durability Policy": durability,
                                 "History Policy": "Keep Last",
                                 "Reliability Policy": reliability,
                                 "Value": topic}
                if on and topic:
                    topics.append(topic)
                break
        if "Topic" in item:
            for key in GONE:
                item.pop(key, None)
        for value in item.values():
            _walk(value, have, how, topics, left_out, on)


def read(text):
    config = yaml.safe_load(text)
    if not isinstance(config, dict) or "Visualization Manager" not in config:
        raise ValueError("not an RViz configuration")
    return config


def topics_of(text):
    """The topics of the displays that are on, in a ROS 1 configuration."""
    topics = []
    _walk(read(text).get("Visualization Manager", {}).get("Displays", []), None, None,
          topics, [])
    return sorted(set(topics))


def convert(text, have=None, how=None):
    """A ROS 1 configuration's text for rviz2: (text, the classes left out).

    have(package): whether a package that is not rviz's is there under
    ROS 2 (None: every one is). how(topic): (durability, reliability) for a
    topic, of VOLATILE or LATCHED and RELIABLE or BEST_EFFORT (None: the
    common way for every one)."""
    config = read(text)
    left_out = []
    _walk(config, have, how, [], left_out)
    return yaml.safe_dump(config, default_flow_style=False, sort_keys=False), left_out


# -- ROS 2 -------------------------------------------------------------------

def _publishers(topics, wait):
    """How each topic is sent, from the publishers there are: {topic:
    (durability, reliability)}. Waits for those of ``topics``, ``wait``
    seconds at most; a topic nobody publishes is not in the result."""
    import rclpy
    from rclpy.qos import DurabilityPolicy, ReliabilityPolicy

    rclpy.init()
    node = rclpy.create_node("rviz_configuration")
    found = {}
    try:
        end = time.monotonic() + wait
        while True:
            for topic in topics:
                infos = node.get_publishers_info_by_topic(topic)
                if not infos:
                    continue
                # The last message is asked for only where every publisher
                # keeps it, and reliably only where every one sends so
                latched = all(i.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL
                              for i in infos)
                reliable = all(i.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                               for i in infos)
                found[topic] = (LATCHED if latched else VOLATILE,
                                RELIABLE if reliable else BEST_EFFORT)
            if len(found) == len(topics) or time.monotonic() >= end:
                return found
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _have(package):
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    try:
        get_package_prefix(package)
    except PackageNotFoundError:
        return False
    return True


def main(argv):
    ap = argparse.ArgumentParser(
        prog="python3 -m star_nav_ros.rviz", description=__doc__.split("\n\n")[0],
        epilog="Arguments after -- are rviz2's.")
    ap.add_argument("-d", "--display-config", required=True, metavar="FILE",
                    help="a configuration written with RViz under ROS 1")
    ap.add_argument("--wait", type=float, default=5.0, metavar="S",
                    help="how long to wait for the displays' publishers (default: 5)")
    ap.add_argument("--write", metavar="FILE",
                    help="write rviz2's configuration there and start nothing")
    rest = []
    if "--" in argv:
        rest = argv[argv.index("--") + 1:]
        argv = argv[:argv.index("--")]
    args = ap.parse_args(argv)
    with open(args.display_config) as f:
        text = f.read()
    topics = topics_of(text)
    found = _publishers(topics, args.wait)
    for topic in topics:
        print("[rviz] %s: %s" % (topic, ", ".join(found[topic]).lower() if topic in found
                                 else "nobody publishes it yet"), flush=True)
    converted, left_out = convert(text, _have, lambda topic: found.get(topic, (VOLATILE, RELIABLE)))
    for name in left_out:
        print("[rviz] left out, not built for ROS 2: %s" % name, flush=True)
    if args.write:
        with open(args.write, "w") as f:
            f.write(converted)
        return 0
    folder = tempfile.mkdtemp(prefix="star_nav_rviz_")
    out = os.path.join(folder, os.path.basename(args.display_config))
    with open(out, "w") as f:
        f.write(converted)
    os.execvp("rviz2", ["rviz2", "-d", out] + rest)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
