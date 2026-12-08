#!/usr/bin/env python3
"""Measures what the driver needs to know of Zhishen's dog: the speed a full
stick gives. THE ROBOT WALKS: about a metre forward and back, to each side
and back, and it turns left and right, each several times.

    zsibot_calibrate.py                      # asks before it moves the robot
    zsibot_calibrate.py --stand              # and stands the robot up first
    zsibot_calibrate.py --axes forward       # one of forward, sideways, turn

Stand the robot on level floor with two metres free around it, keep its
remote in your hand, and stop the driver (one program has the SDK's port).
No ROS is needed.

For each stick value it pushes the stick one way, then the other, and reads
the robot's own velocity (the SDK's GetBodyVelocity and GetBodyGyro) over
the second half of each push. It prints the lines for the driver's profile
(config/zsibot.yaml), and the distance the robot's odometry says it walked:
compare that with the floor, since the result is only as good as the
robot's own velocity.

Ctrl-C stops the robot and gives the control back to the remote.
"""

import argparse
import math
import os
import sys
import time

_SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if os.path.isfile(os.path.join(_SRC, "star_nav_zsibot", "__init__.py")):
    sys.path.insert(0, _SRC)

from star_nav_zsibot.link import CONTROL, FUNCTION, LEVEL, MODEL, SDK, Link, find_program  # noqa: E402

AXES = {  # name: (index of the stick, what it is measured by, unit)
    "forward": (0, lambda s: s.v_body[0], "m/s"),
    "turn": (1, lambda s: s.gyro[2], "rad/s"),
    "sideways": (2, lambda s: s.v_body[1], "m/s"),
}
STANDING = ("stand_up", "move", "balance_stand")


class Stopped(Exception):
    pass


def wait(link, seconds, condition, what):
    """Until the robot's state meets the condition; says what it waits for."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        state = link.state()
        if state is not None and condition(state):
            return state
        if not link.alive():
            raise Stopped("zsibot_link ended: %s" % (link.error or "see above"))
        time.sleep(0.05)
    raise Stopped("waited %.0f s for %s" % (seconds, what))


def ask(link, command, seconds, condition, what, period=1.0):
    """A command, again every period until the robot's state shows it."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        link.command(command)
        try:
            return wait(link, min(period, max(0.05, end - time.monotonic())), condition, what)
        except Stopped:
            if not link.alive():
                raise
    raise Stopped("asked %.0f s for %s" % (seconds, what))


def push(link, index, stick, seconds, measure):
    """The stick held for this long. Returns the mean of what is measured
    over the second half, and how far the robot's odometry moved."""
    sticks = [0.0, 0.0, 0.0]
    sticks[index] = stick
    values = []
    start = None
    began = time.monotonic()
    while time.monotonic() - began < seconds:
        state = link.state()
        if state is None or not state.connected:
            raise Stopped("the robot is not heard any more")
        if state.function != SDK:
            raise Stopped("the robot gave the control to '%s'" % FUNCTION.get(state.function))
        if CONTROL.get(state.control) not in STANDING:
            raise Stopped("the robot is in the mode '%s'" % CONTROL.get(state.control))
        if start is None:
            start = state.position
        if time.monotonic() - began >= seconds / 2.0:
            values.append(measure(state))
        link.sticks(*sticks)
        time.sleep(0.05)
    for _ in range(20):  # a second to come to rest
        link.sticks(0.0, 0.0, 0.0)
        time.sleep(0.05)
    end = link.state().position if link.state() else start
    return sum(values) / len(values), math.hypot(end[0] - start[0], end[1] - start[1])


def main():
    parser = argparse.ArgumentParser(description="The speed of Zhishen's dog at a full stick. "
                                                 "THE ROBOT WALKS.")
    parser.add_argument("--ip", default="192.168.234.1", help="the robot's address")
    parser.add_argument("--send-port", type=int, default=8081)
    parser.add_argument("--recv-port", type=int, default=8080)
    parser.add_argument("--link", default="", help="zsibot_link; default: the built one")
    parser.add_argument("--level", default="slow", choices=["slow", "normal", "fast"],
                        help="the robot's speed level to measure at")
    parser.add_argument("--sticks", type=float, nargs="+", default=[0.15, 0.3],
                        help="the stick values to push (0 to 1)")
    parser.add_argument("--seconds", type=float, default=2.5, help="how long each push lasts")
    parser.add_argument("--axes", nargs="+", default=["forward", "sideways", "turn"],
                        choices=sorted(AXES))
    parser.add_argument("--stand", action="store_true", help="stand the robot up first")
    parser.add_argument("--move-mode", action="store_true",
                        help="ask for the robot's move mode once it stands")
    parser.add_argument("--yes", action="store_true", help="do not ask before moving the robot")
    args = parser.parse_args()
    if not all(0.0 < s <= 1.0 for s in args.sticks):
        parser.error("--sticks: more than 0, at most 1")

    link = Link(find_program(args.link), args.ip, args.send_port, args.recv_port,
                limit=max(args.sticks))
    has_control = False
    try:
        state = wait(link, 15.0, lambda s: s.connected, "the robot at %s" % args.ip)
        time.sleep(1.0)  # its name and versions come in other messages
        print("robot: %s, %s" % (MODEL.get(state.model, state.model), link.about))
        print("control: %s, mode: %s, speed level: %s, battery %d%%" % (
            FUNCTION.get(state.function), CONTROL.get(state.control), LEVEL.get(state.level),
            state.power))
        if link.faults:
            print("faults: " + link.faults)
        if not args.yes:
            print("\nThe robot will walk and turn by itself, %d pushes of %.1f s with the sticks "
                  "at up to %.2f.\nTwo metres free around it? The remote in your hand?"
                  % (2 * len(args.sticks) * len(args.axes), args.seconds, max(args.sticks)))
            if input("Type yes to go on: ").strip().lower() != "yes":
                print("Nothing done.")
                return 0
        ask(link, "sdk_control", 10.0, lambda s: s.function == SDK, "the control")
        has_control = True
        level = {"slow": 1, "normal": 2, "fast": 3}[args.level]
        if link.state().level != level:
            ask(link, args.level, 10.0, lambda s: s.level == level, "the speed level " + args.level)
        if args.stand and CONTROL.get(link.state().control) not in STANDING:
            ask(link, "stand", 20.0, lambda s: CONTROL.get(s.control) in STANDING,
                "the robot to stand", period=5.0)
            time.sleep(2.0)
        if args.move_mode:
            ask(link, "move_mode", 10.0, lambda s: CONTROL.get(s.control) == "move",
                "the move mode", period=5.0)
        mode = CONTROL.get(link.state().control)
        if mode not in STANDING:
            raise Stopped("the robot is in the mode '%s', not standing: stand it up with the "
                          "remote, or give --stand" % mode)

        results = {}
        for axis in args.axes:
            index, measure, unit = AXES[axis]
            ratios = []
            for stick in args.sticks:
                there, walked = push(link, index, stick, args.seconds, measure)
                back, _ = push(link, index, -stick, args.seconds, measure)
                ratio = (abs(there) + abs(back)) / (2.0 * stick)
                print("%-8s stick %+.2f: %+.3f %s, stick %+.2f: %+.3f %s; a full stick: %.3f%s"
                      % (axis, stick, there, unit, -stick, back, unit, ratio,
                         "" if axis == "turn" else "; odometry moved %.2f m" % walked))
                if there <= 0.0 or back >= 0.0:
                    raise Stopped("%s: the robot did not move the way the stick was pushed "
                                  "(%+.3f and %+.3f %s)" % (axis, there, back, unit))
                ratios.append(ratio)
            results[axis] = ratios

        print("\n# For the driver's profile (config/zsibot.yaml), mode '%s':" % mode)
        print("speed_level: %s" % args.level)
        for axis in args.axes:
            ratios = results[axis]
            note = ", ".join("%.3f at %.2f" % (r, s) for r, s in zip(ratios, args.sticks))
            print("full_%s: %.3f   # %s" % (axis, sum(ratios) / len(ratios), note))
            if max(ratios) > 1.15 * min(ratios):
                print("#   not in proportion to the stick: the driver's speed is right only "
                      "near these sticks")
        return 0
    except Stopped as stopped:
        print("STOPPED: %s" % stopped, file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("STOPPED by Ctrl-C", file=sys.stderr)
        return 1
    finally:
        for _ in range(5):
            link.sticks(0.0, 0.0, 0.0)
            time.sleep(0.02)
        if has_control:
            link.command("remote_control")
            time.sleep(0.2)
        link.close()


if __name__ == "__main__":
    sys.exit(main())
