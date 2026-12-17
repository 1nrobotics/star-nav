"""Star Nav's launch files under ROS 2.

The launch files are written once, for roslaunch (ROS 1). This module reads
them as roslaunch does and starts what they describe with ROS 2's launch, so
a robot's launch file under ROS 2 is three lines:

    from star_nav_ros.roslaunch import description

    def generate_launch_description():
        return description("star_nav_bringup", "launch/exploration_lite3.launch")

    ros2 launch star_nav_bringup exploration_lite3.launch.py planner:=lite

read() is the reader and uses no ROS: a file and its arguments in, the nodes
with their parameters and remappings out (test/test_roslaunch.py holds it to
roslaunch's own result under ROS 1). description() gives them to ROS 2.

What it reads: launch, arg, include, group, node, param, remap, rosparam,
env and test (kept apart, not started), with if and unless, and the
substitutions arg, find, env, optenv, anon, dirname and eval. Anything else
stops it with an error that names the file.

What ROS 2 changes:

* A parameter belongs to a node. A node gets its own (private) parameters;
  a group in a name is written with a dot ("fsm/replan_time" is
  "fsm.replan_time", as star_nav_ros/ros.h reads it). A parameter set
  outside a node under the node's name (/node/name, the way
  STAR_NAV_PARAMS sets them) is the node's too.
* /use_sim_time is given to every node as use_sim_time. The other
  parameters outside a node (/planner/backend, /robot/...) have no node to
  live in, and a node does not read another's. For the node that reads
  either (the console), the launch sends every parameter by its full name
  on PARAMS_TOPIC, latched: the bus's global_param() finds it there
  (star_nav_lite.rosio).
* $(find package) is the package's share directory: its launch and config
  folders are installed there.
* A program that is not a ROS node (a type ending in .sh) is started as it
  is, without ROS 2's arguments.
* RViz (a node of the package rviz and the type rviz) is rviz2, started
  by star_nav_ros.rviz, which rewrites the node's ROS 1 configuration for
  it.
* <test> is rostest's and is not started; star_nav_ros.rostest starts it.
"""

import collections
import json
import os
import re
import shlex
import sys
import xml.etree.ElementTree as ElementTree

import yaml

# ns: the namespace it runs in; params: its private parameters by their
# names below the node (nested for a group); remaps: (from, to) in the order
# given; env: name -> value
Node = collections.namedtuple(
    "Node", "package type name ns args params remaps env required output prefix")


# Where a launch sends its parameters under ROS 2: std_msgs/String, latched,
# a JSON dictionary of every parameter by its full name (the bus reads it:
# star_nav_lite.rosio's PARAMS_TOPIC)
PARAMS_TOPIC = "/star_nav/launch_params"


class LaunchError(Exception):
    pass


class Launch:
    """What a launch file starts. params: every parameter by its full name
    (/node/group/name), as on ROS 1's parameter server."""

    def __init__(self):
        self.nodes = []
        self.tests = []
        self.limits = {}  # a test's name: the seconds it may take
        self.params = {}

    def private(self, node):
        """The node's own parameters, by their names below it."""
        prefix = join(node.ns, node.name) + "/"
        return {k[len(prefix):]: v for k, v in self.params.items() if k.startswith(prefix)}


def join(ns, name):
    """A name in a namespace, as a full name."""
    if name.startswith("/"):
        return name
    return ("/" + ns.strip("/") + "/" + name).replace("//", "/")


def convert(value, kind="auto"):
    """A parameter's text as the value roslaunch makes of it."""
    kind = kind.lower()
    if kind == "auto":
        try:
            return float(value) if "." in value else int(value)
        except ValueError:
            pass
        if value.lower() in ("true", "false"):
            return value.lower() == "true"
        return value
    if kind in ("str", "string"):
        return value
    if kind == "int":
        return int(value)
    if kind == "double":
        return float(value)
    if kind in ("bool", "boolean"):
        text = value.lower().strip()
        if text in ("true", "1"):
            return True
        if text in ("false", "0"):
            return False
        raise ValueError("'%s' is not a boolean" % value)
    if kind == "yaml":
        return yaml.safe_load(value)
    raise ValueError("unknown parameter type '%s'" % kind)


class _Scope:
    """Where a tag is read: the file, the arguments, the namespace, and the
    remappings and environment given so far."""

    def __init__(self, reader, filename, args, ns="/", remaps=(), env=None, all_args=False):
        self.reader = reader
        self.filename = filename
        self.args = args
        self.ns = ns
        self.remaps = list(remaps)
        self.env = dict(env or {})
        self.all_args = all_args
        # the arguments this file has declared so far
        self.own = set()

    def child(self, ns=None):
        """A group or a node: the same arguments, its own remappings."""
        scope = _Scope(self.reader, self.filename, self.args,
                       join(self.ns, ns) if ns else self.ns, self.remaps, self.env, self.all_args)
        scope.own = self.own
        return scope

    # -- substitutions -----------------------------------------------------

    def _arg(self, name):
        if name not in self.args:
            raise LaunchError("%s: the argument '%s' has no value" % (self.filename, name))
        return self.args[name]

    def _function(self, text):
        words = text.split()
        if not words:
            raise LaunchError("%s: empty substitution" % self.filename)
        name, rest = words[0], words[1:]
        if name == "arg" and len(rest) == 1:
            return self._arg(rest[0])
        if name == "find" and len(rest) == 1:
            return self.reader.find(rest[0])
        if name == "env" and len(rest) == 1:
            if rest[0] not in self.reader.environ:
                raise LaunchError("%s: the environment has no %s" % (self.filename, rest[0]))
            return self.reader.environ[rest[0]]
        if name == "optenv" and rest:
            return self.reader.environ.get(rest[0], " ".join(rest[1:]))
        if name == "anon" and len(rest) == 1:
            return self.reader.anon(rest[0])
        if name == "dirname" and not rest:
            return os.path.dirname(os.path.abspath(self.filename))
        raise LaunchError("%s: cannot read the substitution $(%s)" % (self.filename, text))

    def _eval(self, expression):
        if "__" in expression:
            raise LaunchError("%s: $(eval) with a double underscore" % self.filename)
        environ = self.reader.environ
        scope = self

        class Names(dict):
            def __missing__(self, key):
                # KeyError for what is no argument: Python then looks among
                # its own names (max, int)
                return convert(scope.args[key])

        names = Names({
            "arg": lambda name: convert(self._arg(name)),
            "find": self.reader.find,
            "env": lambda name: environ[name],
            "optenv": lambda name, default="": environ.get(name, default),
            "anon": self.reader.anon,
            "dirname": lambda: os.path.dirname(os.path.abspath(self.filename)),
            "true": True, "false": False})
        try:
            return str(eval(expression, {}, names))  # noqa: S307, as roslaunch does
        except LaunchError:
            raise
        except Exception as error:
            raise LaunchError("%s: $(eval %s): %s: %s"
                              % (self.filename, expression, type(error).__name__, error))

    def resolve(self, text):
        if text is None:
            return None
        if text.startswith("$(eval ") and text.endswith(")"):
            return self._eval(text[7:-1])
        return re.sub(r"\$\(([^()]*)\)", lambda m: self._function(m.group(1)), text)

    def attr(self, tag, name, default=None):
        return self.resolve(tag.get(name, default))

    def wanted(self, tag):
        """What if and unless say."""
        for name, wanted in (("if", True), ("unless", False)):
            if name in tag.attrib:
                text = self.attr(tag, name).lower()
                if text not in ("true", "1", "false", "0"):
                    raise LaunchError("%s: %s=\"%s\" is not true or false"
                                      % (self.filename, name, tag.get(name)))
                if (text in ("true", "1")) != wanted:
                    return False
        return True


class _Reader:

    def __init__(self, find, environ):
        self.find = find
        self.environ = environ
        self.launch = Launch()
        self._anon = {}

    def anon(self, name):
        if name not in self._anon:
            self._anon[name] = "%s_%d_%d" % (name, os.getpid(), len(self._anon))
        return self._anon[name]

    def file(self, filename, given, all_args=False, ns="/", remaps=(), env=None):
        try:
            root = ElementTree.parse(filename).getroot()
        except (OSError, ElementTree.ParseError) as error:
            raise LaunchError("%s: %s" % (filename, error))
        if root.tag != "launch":
            raise LaunchError("%s: not a launch file" % filename)
        scope = _Scope(self, filename, dict(given), ns, remaps, env, all_args)
        self.tags(root, scope, set())
        return scope

    def tags(self, parent, scope, declared):
        for tag in parent:
            if not scope.wanted(tag):
                continue
            if tag.tag == "arg":
                self.arg(tag, scope, declared)
            elif tag.tag == "include":
                self.include(tag, scope)
            elif tag.tag == "group":
                self.tags(tag, scope.child(scope.attr(tag, "ns")), declared)
            elif tag.tag in ("node", "test"):
                self.node(tag, scope)
            elif tag.tag == "param":
                self.param(tag, scope, scope.ns)
            elif tag.tag == "rosparam":
                self.rosparam(tag, scope, scope.ns)
            elif tag.tag == "remap":
                scope.remaps.append((scope.attr(tag, "from"), scope.attr(tag, "to")))
            elif tag.tag == "env":
                scope.env[scope.attr(tag, "name")] = scope.attr(tag, "value")
            else:
                raise LaunchError("%s: cannot read <%s>" % (scope.filename, tag.tag))

    def arg(self, tag, scope, declared):
        name = scope.attr(tag, "name")
        if name in declared and not scope.all_args:
            raise LaunchError("%s: the argument '%s' is declared twice" % (scope.filename, name))
        declared.add(name)
        if "value" in tag.attrib:
            if name in scope.args and name not in scope.own and not scope.all_args:
                raise LaunchError("%s: the argument '%s' has a fixed value and cannot be given"
                                  % (scope.filename, name))
            scope.args[name] = scope.attr(tag, "value")
        elif "default" in tag.attrib and name not in scope.args:
            scope.args[name] = scope.attr(tag, "default")
        scope.own.add(name)

    def include(self, tag, scope):
        filename = scope.attr(tag, "file")
        all_args = scope.attr(tag, "pass_all_args", "false").lower() in ("true", "1")
        given = dict(scope.args) if all_args else {}
        for child in tag:
            if child.tag == "arg":
                if scope.wanted(child):
                    given[scope.attr(child, "name")] = scope.attr(child, "value")
            elif child.tag == "env":
                pass
            else:
                raise LaunchError("%s: <%s> in an <include>" % (scope.filename, child.tag))
        env = dict(scope.env)
        for child in tag:
            if child.tag == "env" and scope.wanted(child):
                env[scope.attr(child, "name")] = scope.attr(child, "value")
        ns = scope.attr(tag, "ns")
        self.file(filename, given, all_args, join(scope.ns, ns) if ns else scope.ns,
                  scope.remaps, env)

    def node(self, tag, scope):
        if tag.tag == "test":
            name = scope.attr(tag, "name") or scope.attr(tag, "test-name")
        else:
            name = scope.attr(tag, "name")
        if not name:
            raise LaunchError("%s: a <%s> without a name" % (scope.filename, tag.tag))
        inner = scope.child(scope.attr(tag, "ns"))
        private = join(inner.ns, name)
        for child in tag:
            if not inner.wanted(child):
                continue
            if child.tag == "remap":
                inner.remaps.append((inner.attr(child, "from"), inner.attr(child, "to")))
            elif child.tag == "param":
                self.param(child, inner, private)
            elif child.tag == "rosparam":
                self.rosparam(child, inner, private)
            elif child.tag == "env":
                inner.env[inner.attr(child, "name")] = inner.attr(child, "value")
            else:
                raise LaunchError("%s: <%s> in a <%s>" % (scope.filename, child.tag, tag.tag))
        node = Node(package=scope.attr(tag, "pkg"), type=scope.attr(tag, "type"), name=name,
                    ns=inner.ns, args=scope.attr(tag, "args", ""), params=None,
                    remaps=list(inner.remaps), env=dict(inner.env),
                    required=scope.attr(tag, "required", "false").lower() in ("true", "1"),
                    output=scope.attr(tag, "output", "log"),
                    prefix=scope.attr(tag, "launch-prefix", ""))
        if tag.tag == "test":
            self.launch.tests.append(node)
            self.launch.limits[name] = float(scope.attr(tag, "time-limit", "60"))
        else:
            self.launch.nodes.append(node)

    def set(self, name, value):
        """A parameter and, for a dictionary, the ones below it."""
        if isinstance(value, dict):
            for key, below in value.items():
                self.set(name.rstrip("/") + "/" + str(key), below)
        else:
            self.launch.params[name] = value

    def param(self, tag, scope, ns):
        name = scope.attr(tag, "name")
        if "value" not in tag.attrib:
            raise LaunchError("%s: the parameter '%s' has no value (textfile, binfile and "
                              "command are not read)" % (scope.filename, name))
        try:
            value = convert(scope.attr(tag, "value"), scope.attr(tag, "type", "auto"))
        except ValueError as error:
            raise LaunchError("%s: the parameter '%s': %s" % (scope.filename, name, error))
        self.set(join(ns, name[1:].lstrip("/") if name.startswith("~") else name), value)

    def rosparam(self, tag, scope, ns):
        command = scope.attr(tag, "command", "load")
        if command != "load":
            raise LaunchError("%s: <rosparam command=\"%s\">" % (scope.filename, command))
        if "ns" in tag.attrib:
            ns = join(ns, scope.attr(tag, "ns"))
        if "file" in tag.attrib:
            with open(scope.attr(tag, "file")) as f:
                text = f.read()
        else:
            text = tag.text or ""
            if scope.attr(tag, "subst_value", "false").lower() in ("true", "1"):
                text = scope.resolve(text)
        value = yaml.safe_load(text)
        if "param" in tag.attrib:
            self.set(join(ns, scope.attr(tag, "param")), value)
        elif isinstance(value, dict):
            self.set(ns, value)
        elif value is not None:
            raise LaunchError("%s: a <rosparam> without a name whose value is no dictionary"
                              % scope.filename)


def read(filename, args=None, find=None, environ=None):
    """What ``roslaunch filename name:=value ...`` would start: a Launch.

    args: name -> text. find: package -> its folder, for $(find); by default
    ROS 2's share directory. environ: for $(env) and $(optenv)."""
    if find is None:
        from ament_index_python.packages import get_package_share_directory as find
    reader = _Reader(find, os.environ if environ is None else environ)
    reader.file(filename, args or {})
    launch = reader.launch
    launch.nodes = [n._replace(params=_nested(launch.private(n))) for n in launch.nodes]
    launch.tests = [n._replace(params=_nested(launch.private(n))) for n in launch.tests]
    names = [join(n.ns, n.name) for n in launch.nodes]
    for name in names:
        if names.count(name) > 1:
            raise LaunchError("%s: two nodes called %s" % (filename, name))
    return launch


def _nested(params):
    """a/b: 1 as {a: {b: 1}}."""
    out = {}
    for name, value in params.items():
        at = out
        parts = name.split("/")
        for part in parts[:-1]:
            at = at.setdefault(part, {})
        at[parts[-1]] = value
    return out


def arguments(filename):
    """The arguments a launch file takes: (name, default or None, its
    comment), in the file's order. A default is the file's text: it may
    refer to other arguments."""
    out = []
    for tag in ElementTree.parse(filename).getroot():
        if tag.tag == "arg" and "value" not in tag.attrib and "if" not in tag.attrib \
                and "unless" not in tag.attrib:
            out.append((tag.get("name"), tag.get("default"), tag.get("doc", "")))
    return out


def given_arguments(declared, configurations):
    """The arguments to read a launch file with, of what ROS 2's launch was
    given (name -> text). ``declared``: the file's own (``arguments``).

    An argument left at the file's default is not given: the file works its
    default out itself (it may refer to other arguments). One the file does
    not declare is given: a file it includes with ``pass_all_args`` may
    take it, as under roslaunch."""
    defaults = {name: default for name, default, _ in declared}
    return {name: value for name, value in configurations.items()
            if name not in defaults or value != defaults[name]}


# -- ROS 2 -------------------------------------------------------------------

def _ros2_name(name):
    """rospy's private name (~state) as ROS 2 writes it (~/state)."""
    return "~/" + name[1:] if name.startswith("~") and not name.startswith("~/") else name


def _ros2_value(name, value):
    """A parameter's value as ROS 2 takes it: the numbers of a list are all
    of one type there."""
    if isinstance(value, dict):
        # An empty list has no type there: the parameter is not given, and
        # the node's own default (an empty list) holds
        return {k: _ros2_value(name + "." + str(k), v) for k, v in value.items()
                if not (isinstance(v, (list, tuple)) and len(v) == 0)}
    if isinstance(value, (list, tuple)):
        kinds = {type(v) for v in value}
        if kinds == {int, float}:
            return [float(v) for v in value]
        if len(kinds) > 1 or kinds & {list, tuple, dict}:
            raise LaunchError("the parameter '%s' is a list ROS 2 has no type for: %r"
                              % (name, value))
        return list(value)
    return value


_sent = []  # the publishers of PARAMS_TOPIC: one for each launch file, kept


def _send_params(params):
    """The action that sends a launch's parameters on PARAMS_TOPIC, from the
    launch's own node: they stay there for as long as the launch runs."""
    from launch.actions import OpaqueFunction

    def send(context):
        from launch_ros.ros_adapters import get_ros_node
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import String

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        publisher = get_ros_node(context).create_publisher(String, PARAMS_TOPIC, qos)
        publisher.publish(String(data=json.dumps(params)))
        _sent.append(publisher)

    return OpaqueFunction(function=send)


def actions(launch, folder, tests=False):
    """ROS 2 launch actions for what read() found: its nodes (and its
    parameters sent on PARAMS_TOPIC) or, with ``tests``, its tests. folder:
    where the nodes' parameter files are written."""
    from ament_index_python.packages import get_package_prefix
    from launch.actions import ExecuteProcess, Shutdown
    from launch_ros.actions import Node as Ros2Node

    sim_time = launch.params.get("/use_sim_time")
    out = [] if tests else [_send_params(launch.params)]
    for node in (launch.tests if tests else launch.nodes):
        env = dict(node.env)
        on_exit = Shutdown(reason="%s ended" % node.name) if node.required else None
        output = "screen" if node.output == "screen" or tests else "log"
        if node.type.endswith(".sh"):
            program = os.path.join(get_package_prefix(node.package), "lib", node.package,
                                   node.type)
            out.append(ExecuteProcess(cmd=[program] + shlex.split(node.args), name=node.name,
                                      output=output, additional_env=env, on_exit=on_exit))
            continue
        if (node.package, node.type) == ("rviz", "rviz"):
            # rviz2, with the node's ROS 1 configuration (-d) rewritten for
            # it; after "--", what is rviz2's own
            cmd = [sys.executable, "-m", "star_nav_ros.rviz"] + shlex.split(node.args)
            cmd += ["--", "--ros-args", "-r", "__node:=" + node.name]
            for a, b in node.remaps:
                cmd += ["-r", "%s:=%s" % (_ros2_name(a), _ros2_name(b))]
            if sim_time is not None:
                cmd += ["-p", "use_sim_time:=%s" % str(bool(sim_time)).lower()]
            out.append(ExecuteProcess(cmd=cmd, name=node.name, output="screen",
                                      additional_env=env, on_exit=on_exit))
            continue
        params = _ros2_value(node.name, dict(node.params))
        if sim_time is not None:
            params["use_sim_time"] = bool(sim_time)
        # In a file: there a value keeps its type (launch_ros reads a text
        # given directly as YAML again, and "1" is no text any more)
        params_file = os.path.join(folder, "%s.yaml" % join(node.ns, node.name).strip("/")
                                   .replace("/", "__"))
        with open(params_file, "w") as f:
            yaml.safe_dump({"/**": {"ros__parameters": params}}, f)
        out.append(Ros2Node(
            package=node.package, executable=node.type, name=node.name,
            namespace=node.ns.strip("/") or None, output=output,
            arguments=shlex.split(node.args), parameters=[params_file],
            remappings=[(_ros2_name(a), _ros2_name(b)) for a, b in node.remaps],
            additional_env=env, prefix=node.prefix or None, on_exit=on_exit))
    return out


def description(package, launch_file):
    """The LaunchDescription of a package's ROS 1 launch file, for a
    .launch.py: its arguments are the file's."""
    import tempfile

    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    filename = os.path.join(get_package_share_directory(package), launch_file)
    declared = arguments(filename)

    def start(context):
        given = given_arguments(declared, context.launch_configurations)
        folder = tempfile.mkdtemp(prefix="star_nav_launch_")
        return actions(read(filename, given), folder)

    return LaunchDescription(
        [DeclareLaunchArgument(name, description=doc,
                               **({} if default is None else {"default_value": default}))
         for name, default, doc in declared] + [OpaqueFunction(function=start)])
