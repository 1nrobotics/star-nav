"""Messages to plain values and back, for ROS 1 and ROS 2 alike.

The message packages (geometry_msgs, nav_msgs, rosgraph_msgs, sensor_msgs,
std_msgs, tf2_msgs, trajectory_msgs, visualization_msgs) have the same names and fields under
both, so one piece of code builds and reads them. Three things differ and
are dealt with here: the names of the time stamp's fields, what a byte array
is given as, and that ROS 2 takes only Python's own int and float in a
field.
"""

import array
import math

import numpy as np

from star_nav_lite.rosio import (Cloud, Frame, Hands, Image, Joints, Line, Map, Odom, Point,
                                 Pose, Reach, Route, Shape, Shapes, Velocity)

# visualization_msgs/Marker's type of each kind of Shape
_MARKER = {"box": 1, "sphere": 2, "cylinder": 3, "line": 4, "boxes": 6}


def msg_class(kind):
    import geometry_msgs.msg as geometry
    import nav_msgs.msg as nav
    import rosgraph_msgs.msg as rosgraph
    import sensor_msgs.msg as sensor
    import std_msgs.msg as std
    if kind == "tf":
        from tf2_msgs.msg import TFMessage
        return TFMessage
    if kind == "log":
        try:
            from rcl_interfaces.msg import Log  # ROS 2
        except ImportError:
            from rosgraph_msgs.msg import Log
        return Log
    if kind == "shapes":
        from visualization_msgs.msg import MarkerArray
        return MarkerArray
    if kind == "reach":
        from trajectory_msgs.msg import MultiDOFJointTrajectory
        return MultiDOFJointTrajectory
    return {"odom": nav.Odometry, "pose": geometry.PoseStamped, "cloud": sensor.PointCloud2,
            "velocity": geometry.TwistStamped, "twist": geometry.Twist, "path": nav.Path,
            "grid": nav.OccupancyGrid, "bool": std.Bool, "string": std.String,
            "clock": rosgraph.Clock, "point": geometry.PointStamped,
            "terrain": sensor.PointCloud2, "count": std.UInt32, "empty": std.Empty,
            "image": sensor.Image, "hands": sensor.MultiDOFJointState,
            "joints": sensor.JointState}[kind]


# -- time stamps: secs and nsecs (ROS 1), sec and nanosec (ROS 2) ----------

def _ros1(stamp):
    return hasattr(stamp, "secs")


def _seconds(stamp):
    return (stamp.secs + stamp.nsecs * 1e-9 if _ros1(stamp)
            else stamp.sec + stamp.nanosec * 1e-9)


def _time(header):
    return _seconds(header.stamp)


def _set_stamp(stamp, t):
    # To the nearest nanosecond, so that a stamp read from one message and
    # written to another is the same stamp: cut off, 12.34 s would be
    # 12.339999999
    sec = int(math.floor(t))
    nsec = int(round((t - sec) * 1e9))
    if nsec >= 1000000000:
        sec, nsec = sec + 1, nsec - 1000000000
    if _ros1(stamp):
        stamp.secs, stamp.nsecs = sec, nsec
    else:
        stamp.sec, stamp.nanosec = sec, nsec


def _header(header, t, frame):
    _set_stamp(header.stamp, t)
    header.frame_id = frame


def _xyz(v):
    return (v.x, v.y, v.z)


def _set_xyz(v, values):
    v.x, v.y, v.z = (float(a) for a in values)


def _set_pose(pose, pos, quat):
    _set_xyz(pose.position, pos)
    o = pose.orientation
    o.w, o.x, o.y, o.z = (float(a) for a in quat)


def _quat(o):
    return (o.w, o.x, o.y, o.z)


def _named_poses(names, transforms):
    return {name: (_xyz(t.translation), _quat(t.rotation))
            for name, t in zip(names, transforms)}


def _transforms(poses):
    from geometry_msgs.msg import Transform
    out = []
    for pos, quat in poses.values():
        t = Transform()
        _set_xyz(t.translation, pos)
        t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z = (float(a) for a in quat)
        out.append(t)
    return out


# -- message -> value --------------------------------------------------------

def _cloud_points(msg, names=("x", "y", "z")):
    """The float32 fields ``names`` of a PointCloud2 as (n, len(names))
    float32, without the points where one of them is not finite."""
    off = {f.name: f.offset for f in msg.fields}
    dt = np.dtype({"names": list(names),
                   "formats": [">f4" if msg.is_bigendian else "<f4"] * len(names),
                   "offsets": [off[n] for n in names], "itemsize": msg.point_step})
    a = np.frombuffer(msg.data, dt, count=msg.width * msg.height)
    pts = np.stack([a[n] for n in names], 1).astype(np.float32)
    return pts[np.isfinite(pts).all(1)]


def from_msg(kind, msg):
    if kind == "odom":
        p, t = msg.pose.pose, msg.twist.twist
        return Odom(_time(msg.header), msg.header.frame_id, _xyz(p.position),
                    _quat(p.orientation), _xyz(t.linear), _xyz(t.angular))
    if kind == "pose":
        return Pose(_time(msg.header), msg.header.frame_id, _xyz(msg.pose.position),
                    _quat(msg.pose.orientation))
    if kind == "cloud":
        return Cloud(_time(msg.header), msg.header.frame_id, _cloud_points(msg))
    if kind == "velocity":
        return Velocity(_time(msg.header), msg.twist.linear.x, msg.twist.linear.y,
                        msg.twist.angular.z)
    if kind == "twist":
        return Velocity(0.0, msg.linear.x, msg.linear.y, msg.angular.z)
    if kind == "path":
        return Route(_time(msg.header), msg.header.frame_id,
                     np.array([_xyz(p.pose.position) for p in msg.poses]).reshape(-1, 3))
    if kind == "grid":
        cells = np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width).T
        o = msg.info.origin.position
        return Map(_time(msg.header), msg.header.frame_id, (o.x, o.y), msg.info.resolution, cells)
    if kind in ("bool", "string", "count"):
        return msg.data
    if kind == "clock":
        return _seconds(msg.clock)
    if kind == "point":
        return Point(_time(msg.header), msg.header.frame_id, _xyz(msg.point))
    if kind == "terrain":
        return Cloud(_time(msg.header), msg.header.frame_id,
                     _cloud_points(msg, ("x", "y", "z", "intensity")))
    if kind == "log":
        # Levels 1, 2, 4, 8, 16 (ROS 1) and 10 to 50 (ROS 2); a node's name
        # is "/ns/name" (ROS 1) and "ns.name" (ROS 2)
        level = {1: "debug", 2: "info", 4: "warn", 8: "error", 16: "fatal", 10: "debug",
                 20: "info", 30: "warn", 40: "error", 50: "fatal"}.get(msg.level, "info")
        name = msg.name if msg.name.startswith("/") else "/" + msg.name.replace(".", "/")
        stamp = msg.header.stamp if hasattr(msg, "header") else msg.stamp
        return Line(_seconds(stamp), name, level, msg.msg)
    if kind == "shapes":
        kinds = {number: name for name, number in _MARKER.items()}
        shapes, t, frame = [], 0.0, ""
        for m in msg.markers:
            if m.action != 0 or m.type not in kinds:  # 0: ADD
                continue
            if not shapes:
                t, frame = _time(m.header), m.header.frame_id
            shapes.append(Shape(kinds[m.type], m.ns, _xyz(m.pose.position), _xyz(m.scale),
                                (m.color.r, m.color.g, m.color.b, m.color.a),
                                np.array([_xyz(p) for p in m.points]).reshape(-1, 3)))
        return Shapes(t, frame, shapes)
    if kind == "empty":
        return None
    if kind == "image":
        # bytes under ROS 1, an array under ROS 2
        return Image(_time(msg.header), msg.header.frame_id, msg.encoding, msg.width,
                     msg.height, msg.step, bytes(msg.data))
    if kind == "hands":
        return Hands(_time(msg.header), msg.header.frame_id,
                     _named_poses(msg.joint_names, msg.transforms))
    if kind == "reach":
        point = msg.points[0] if msg.points else None
        return Reach(_time(msg.header), msg.header.frame_id,
                     _named_poses(msg.joint_names, point.transforms) if point else {},
                     _seconds(point.time_from_start) if point else 0.0)
    if kind == "joints":
        return Joints(_time(msg.header), dict(zip(msg.name, msg.position)))
    if kind == "tf":
        t = msg.transforms[0]
        return Frame(_time(t.header), t.header.frame_id, t.child_frame_id,
                     _xyz(t.transform.translation), _quat(t.transform.rotation))
    raise KeyError(kind)


# -- value -> message --------------------------------------------------------

def to_msg(kind, value):
    msg = msg_class(kind)()
    if kind == "odom":
        _header(msg.header, value.t, value.frame)
        _set_pose(msg.pose.pose, value.pos, value.quat)
        _set_xyz(msg.twist.twist.linear, value.vel)
        _set_xyz(msg.twist.twist.angular, value.omega)
    elif kind == "pose":
        _header(msg.header, value.t, value.frame)
        _set_pose(msg.pose, value.pos, value.quat)
    elif kind in ("cloud", "terrain"):
        from sensor_msgs.msg import PointField
        names = ("x", "y", "z") if kind == "cloud" else ("x", "y", "z", "intensity")
        step = 4 * len(names)
        pts = np.ascontiguousarray(value.points, "<f4").reshape(-1, len(names))
        _header(msg.header, value.t, value.frame)
        msg.height, msg.width = 1, len(pts)
        msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, n in enumerate(names)]
        msg.is_bigendian, msg.is_dense = False, True
        msg.point_step, msg.row_step = step, step * len(pts)
        # ROS 1 writes a byte array from bytes; ROS 2 checks bytes one by one
        # and takes an array as it is
        msg.data = pts.tobytes() if _ros1(msg.header.stamp) else array.array("B", pts.tobytes())
    elif kind == "velocity":
        _header(msg.header, value.t, "")
        _set_xyz(msg.twist.linear, (value.forward, value.sideways, 0.0))
        msg.twist.angular.z = float(value.turn)
    elif kind == "twist":
        _set_xyz(msg.linear, (value.forward, value.sideways, 0.0))
        msg.angular.z = float(value.turn)
    elif kind == "path":
        from geometry_msgs.msg import PoseStamped
        _header(msg.header, value.t, value.frame)
        for p in np.asarray(value.points, float):
            pose = PoseStamped()
            _header(pose.header, value.t, value.frame)
            _set_pose(pose.pose, (p[0], p[1], p[2] if len(p) > 2 else 0.0), (1.0, 0.0, 0.0, 0.0))
            msg.poses.append(pose)
    elif kind == "grid":
        cells = np.asarray(value.cells, np.int8)
        _header(msg.header, value.t, value.frame)
        msg.info.resolution = float(value.res)
        msg.info.width, msg.info.height = int(cells.shape[0]), int(cells.shape[1])
        _set_pose(msg.info.origin, (value.origin[0], value.origin[1], 0.0), (1.0, 0.0, 0.0, 0.0))
        # Row-major, a row along x
        msg.data = array.array("b", cells.T.tobytes())
    elif kind == "bool":
        msg.data = bool(value)
    elif kind == "string":
        msg.data = str(value)
    elif kind == "clock":
        _set_stamp(msg.clock, value)
    elif kind == "count":
        msg.data = int(value)
    elif kind == "point":
        _header(msg.header, value.t, value.frame)
        _set_xyz(msg.point, value.pos)
    elif kind == "shapes":
        from geometry_msgs.msg import Point as PointMsg
        from visualization_msgs.msg import Marker
        msg.markers.append(Marker(action=Marker.DELETEALL))
        count = {}
        for shape in value.shapes:
            m = Marker(type=_MARKER[shape.kind], ns=shape.name, id=count.get(shape.name, 0))
            count[shape.name] = m.id + 1
            _header(m.header, value.t, value.frame)
            _set_pose(m.pose, shape.pos, (1.0, 0.0, 0.0, 0.0))
            _set_xyz(m.scale, shape.size)
            m.color.r, m.color.g, m.color.b, m.color.a = (float(c) for c in shape.color)
            for p in np.asarray(shape.points, float).reshape(-1, 3):
                m.points.append(PointMsg(x=float(p[0]), y=float(p[1]), z=float(p[2])))
            msg.markers.append(m)
    elif kind == "empty":
        pass
    elif kind == "image":
        _header(msg.header, value.t, value.frame)
        msg.encoding = value.encoding
        msg.width, msg.height, msg.step = int(value.width), int(value.height), int(value.step)
        msg.data = (bytes(value.data) if _ros1(msg.header.stamp)
                    else array.array("B", bytes(value.data)))
    elif kind == "hands":
        _header(msg.header, value.t, value.frame)
        msg.joint_names = list(value.poses)
        msg.transforms = _transforms(value.poses)
    elif kind == "reach":
        _header(msg.header, value.t, value.frame)
        if value.poses:
            from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint
            point = MultiDOFJointTrajectoryPoint()
            msg.joint_names = list(value.poses)
            point.transforms = _transforms(value.poses)
            _set_stamp(point.time_from_start, value.seconds)
            msg.points = [point]
    elif kind == "joints":
        _header(msg.header, value.t, "")
        msg.name = list(value.positions)
        msg.position = [float(v) for v in value.positions.values()]
    elif kind == "tf":
        from geometry_msgs.msg import TransformStamped
        t = TransformStamped()
        _header(t.header, value.t, value.frame)
        t.child_frame_id = value.child
        _set_xyz(t.transform.translation, value.pos)
        o = t.transform.rotation
        o.w, o.x, o.y, o.z = (float(a) for a in value.quat)
        msg.transforms = [t]
    else:
        raise KeyError(kind)
    return msg
