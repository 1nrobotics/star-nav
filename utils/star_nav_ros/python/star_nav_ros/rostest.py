"""rostest under ROS 2: a ROS 1 .test file, its nodes started and its tests
run.

    python3 -m star_nav_ros.rostest star_nav_bringup lite3_smoke.test planner:=lite

The file is the one rostest reads under ROS 1 (<package>/test/<file>), with
the same arguments. A <test> is a program that ends with 0 when it passed;
it gets its parameters as a node does. When every test has ended, or one has
taken longer than its time-limit, the nodes are stopped. Ends with 0 when
every test passed.

    python3 -m star_nav_ros.rostest --args-of mujoco_sim.sh star_nav_bringup lite3_smoke.test

prints the arguments the file gives the node of that type and starts
nothing: for who starts the simulator elsewhere (start_sim:=false) and wants
the one the test would have started.
"""

import os
import sys
import tempfile

from star_nav_ros import roslaunch


def test_file(package, name):
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory(package), "test", name)


def args_of(node_type, filename, args):
    found = [n.args for n in roslaunch.read(filename, args).nodes if n.type == node_type]
    if len(found) != 1:
        raise roslaunch.LaunchError("%s starts %d nodes of type %s"
                                    % (filename, len(found), node_type))
    return found[0]


def run(filename, args):
    from launch import LaunchDescription, LaunchService
    from launch.actions import EmitEvent, OpaqueFunction, RegisterEventHandler, TimerAction
    from launch.event_handlers import OnProcessExit
    from launch.events import Shutdown

    found = roslaunch.read(filename, args)
    if not found.tests:
        raise roslaunch.LaunchError("%s: no <test> in it" % filename)
    folder = tempfile.mkdtemp(prefix="star_nav_test_")
    tests = roslaunch.actions(found, folder, tests=True)
    results = {}  # a test's name: its exit status, or "took too long"

    def stop(reason):
        return [EmitEvent(event=Shutdown(reason=reason))]

    def ended(name):
        def on_exit(event, _context):
            results.setdefault(name, event.returncode)
            if len(results) == len(tests):
                return stop("the tests have ended")
        return on_exit

    def late(name, limit):
        def on_time(_context):
            if name not in results:
                results[name] = "took longer than %.0f s" % limit
                return stop("%s %s" % (name, results[name]))
        return on_time

    watch = []
    for node, action in zip(found.tests, tests):
        watch.append(RegisterEventHandler(OnProcessExit(target_action=action,
                                                        on_exit=ended(node.name))))
        limit = found.limits[node.name]
        watch.append(TimerAction(period=limit,
                                 actions=[OpaqueFunction(function=late(node.name, limit))]))

    service = LaunchService(argv=[])
    service.include_launch_description(
        LaunchDescription(roslaunch.actions(found, folder) + watch + tests))
    service.run()

    passed = True
    for node in found.tests:
        result = results.get(node.name, "did not end (a node it needs ended first)")
        passed = passed and result == 0
        print("[rostest] %s: %s" % (node.name, "passed" if result == 0 else
                                    "FAILED (%s)" % (result if isinstance(result, str)
                                                     else "exit status %s" % result)))
    print("[rostest] RESULT: %s" % ("SUCCESS" if passed else "FAIL"))
    return 0 if passed else 1


def main(argv):
    node_type = None
    if len(argv) > 1 and argv[0] == "--args-of":
        node_type, argv = argv[1], argv[2:]
    if len(argv) < 2 or any(":=" not in a for a in argv[2:]):
        print(__doc__, file=sys.stderr)
        return 2
    args = dict(a.split(":=", 1) for a in argv[2:])
    try:
        filename = test_file(argv[0], argv[1])
        if node_type:
            print(args_of(node_type, filename, args))
            return 0
        return run(filename, args)
    except roslaunch.LaunchError as error:
        print("[rostest] %s" % error, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
