#!/usr/bin/env python3
"""Checks the driver as another ROS 2 node sees it, with the fake dog in the
robot's place (ros2_zsibot.sh starts both, and then this). Written with
rclpy alone, not with the package's bus: what a planner or a person's tool
gets from the driver's topics, and what the driver does with theirs.

It takes the driver from its start to walking, through a stop of the
commands, an order it does not know and an emergency stop. Ends with 0 when
every check passed.
"""

import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class Failed(Exception):
    pass


class Live(Node):

    def __init__(self):
        super().__init__("zsibot_live")
        self.states = []
        self.status = ""
        self.passed = 0
        # Latched: the last state, sent before this node was there
        self.create_subscription(String, "/zsibot_driver/state",
                                 lambda m: self.states.append(m.data), LATCHED)
        self.create_subscription(String, "/zsibot_driver/status",
                                 lambda m: setattr(self, "status", m.data), 10)
        self.send_command = self.create_publisher(String, "/zsibot_driver/command", 10)
        self.send_cmd = self.create_publisher(TwistStamped, "/cmd_vel", 10)

    def state(self):
        return self.states[-1] if self.states else None

    def wait(self, seconds, condition=None, forward=None):
        """Spins for this long, or until the condition; with ``forward``, a
        velocity command goes out 20 times a second."""
        end = time.monotonic() + seconds
        sent = 0.0
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if forward is not None and time.monotonic() - sent >= 0.05:
                sent = time.monotonic()
                msg = TwistStamped()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.twist.linear.x = forward
                self.send_cmd.publish(msg)
            if condition and condition():
                return True
        return bool(condition and condition())

    def command(self, word):
        self.send_command.publish(String(data=word))

    def check(self, what, ok, detail=""):
        if not ok:
            raise Failed("%s%s (states: %s; status: %s)" % (what, ": " + detail if detail else "",
                                                           " ".join(self.states[-8:]), self.status))
        self.passed += 1
        print("ok   %s" % what, flush=True)

    def run(self):
        self.check("the driver takes its orders and commands",
                   self.wait(20.0, lambda: self.send_command.get_subscription_count() > 0
                             and self.send_cmd.get_subscription_count() > 0))
        self.check("its state reaches a node that subscribes late (latched)",
                   self.wait(5.0, lambda: self.state() is not None))
        self.check("it takes the control and sets the speed level, and waits for the robot "
                   "to stand", self.wait(15.0, lambda: self.state() == "not_standing"))
        self.wait(1.5, forward=0.2)
        self.check("a velocity does not move a robot that sits", self.state() == "not_standing")
        self.command("back_flip")
        self.wait(1.0)
        self.check("an order it does not know changes nothing", self.state() == "not_standing")
        self.command("stand")
        self.check("'stand' stands the robot up", self.wait(10.0, lambda: self.state() == "ready"))
        self.check("a velocity command moves it",
                   self.wait(5.0, lambda: self.state() == "moving", forward=0.2))
        self.wait(1.5, forward=0.2)
        self.check("the status line says who has the control, the mode and the sticks",
                   all(part in self.status for part in
                       ("moving | control: sdk | mode: stand_up | speed: slow", "sticks 0.25")),
                   self.status)
        began = time.monotonic()
        self.check("commands that stop coming are a stop",
                   self.wait(2.0, lambda: self.state() == "ready"))
        self.check("within half a second", time.monotonic() - began < 0.5,
                   "%.2f s" % (time.monotonic() - began))
        self.wait(1.0, lambda: self.state() == "moving", forward=0.2)
        self.command("estop")
        self.check("'estop' stops it", self.wait(2.0, lambda: self.state() == "estop", forward=0.2))
        self.wait(1.5, forward=0.2)
        self.check("and holds against a velocity command", self.state() == "estop")
        self.command("stand")
        self.wait(1.0)
        self.check("and against 'stand'", self.state() == "estop")
        self.command("go")
        self.check("'go' ends the stop: the robot is not standing after it",
                   self.wait(3.0, lambda: self.state() == "not_standing"))
        self.command("stand")
        self.check("and it walks again", self.wait(10.0, lambda: self.state() == "moving",
                                                   forward=0.2))


def main():
    rclpy.init()
    live = Live()
    try:
        live.run()
    except Failed as failed:
        print("FAILED after %d checks: %s" % (live.passed, failed), flush=True)
        return 1
    print("%d checks passed" % live.passed, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
