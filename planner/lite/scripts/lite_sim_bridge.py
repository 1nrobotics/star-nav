#!/usr/bin/env python3
"""Star Nav's MuJoCo simulator on ROS topics, for a walking robot under
either ROS version (mujoco_bridge is the full bridge, and ROS 1 only):

  simulator state  ->  odom     nav_msgs/Odometry, frame world
  simulator lidar  ->  cloud    sensor_msgs/PointCloud2, frame world
  simulator time   ->  /clock   rosgraph_msgs/Clock
  cmd_vel          ->  simulator (forward, sideways, turn rate)

    PYTHONPATH=<star-nav>/mujoco_sim ros2 run star_nav_lite lite_sim_bridge.py

Needs pyzmq and, on PYTHONPATH, the simulator's package (for its protocol;
MuJoCo itself is not needed here).

Stamps are the simulator's time, which is also on /clock: a node started
with use_sim_time runs on it (ROS 2: the node's parameter; ROS 1:
/use_sim_time, for every node), as fast or as slowly as the simulator does.
With sim_clock false there is no /clock and the stamps are this computer's
time: for nodes without use_sim_time, and a simulator in real time.
"""

import os
import sys
import threading

import numpy as np
import zmq

_SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if os.path.isfile(os.path.join(_SRC, "star_nav_lite", "__init__.py")):
    sys.path.insert(0, _SRC)

from star_nav_lite import rosio  # noqa: E402
from star_nav_lite.node import _rotation  # noqa: E402
from star_nav_mujoco import protocol  # noqa: E402


class SimBridge:

    def __init__(self, bus):
        self.bus = bus
        host = bus.param("sim_host", "127.0.0.1")
        self.frame = bus.param("frame", "world")
        context = zmq.Context.instance()
        self.sub = context.socket(zmq.SUB)
        self.sub.connect("tcp://%s:%d" % (host, int(bus.param("state_port", 5555))))
        for topic in (protocol.TOPIC_STATE, protocol.TOPIC_LIDAR):
            self.sub.setsockopt(zmq.SUBSCRIBE, topic)
        self.pub = context.socket(zmq.PUB)
        self.pub.connect("tcp://%s:%d" % (host, int(bus.param("command_port", 5556))))
        self.send_odom = bus.advertise("odom", "odom")
        self.send_cloud = bus.advertise("cloud", "cloud")
        self.send_clock = (bus.advertise("clock", "/clock") if bus.param("sim_clock", True)
                           else None)
        self.clock_at = None
        self.sim_time = 0.0
        self.seen = False
        self.contacts = 0
        bus.subscribe("velocity" if bus.param("cmd_stamped", True) else "twist", "cmd_vel",
                      self.on_cmd)
        # A thread, not a timer of the bus: where ROS time is the simulator's
        # (ROS 1 with /use_sim_time), a timer waits for the clock this gives
        thread = threading.Thread(target=self.run, name="lite_sim_bridge")
        thread.daemon = True
        thread.start()
        bus.log("simulator at %s" % host)

    def on_cmd(self, v):
        self.pub.send_multipart([protocol.TOPIC_VEL, protocol.pack_vel(
            self.sim_time, v.forward, v.sideways, v.turn)])

    def run(self):
        while self.bus.ok():
            if not self.sub.poll(100):
                continue
            try:
                self.poll()
            except Exception as error:  # after ROS shut down, a send fails
                if self.bus.ok():
                    self.bus.log("simulator's message: %r" % (error,), "error")

    def stamp(self, sim_time):
        """The time to stamp a message of the simulator's with; the clock
        goes with each new state."""
        if self.send_clock is None:
            return self.bus.now()
        if sim_time != self.clock_at:
            self.clock_at = sim_time
            self.send_clock(sim_time)
        return sim_time

    def poll(self):
        while True:
            try:
                topic, payload = self.sub.recv_multipart(zmq.NOBLOCK)
            except zmq.Again:
                return
            if topic == protocol.TOPIC_STATE:
                s = protocol.unpack_state(payload)
                self.sim_time = s.t
                now = self.stamp(s.t)
                if not self.seen:
                    self.seen = True
                    self.bus.log("simulator's state arrives")
                if s.contacts != self.contacts:
                    self.contacts = s.contacts
                    self.bus.log("contacts with obstacles: %d" % s.contacts, "warn")
                # The message has the velocity in the body frame
                vel = _rotation(s.quat).T @ s.vel
                self.send_odom(rosio.Odom(now, self.frame, tuple(s.pos), tuple(s.quat),
                                          tuple(vel), tuple(s.omega)))
            elif topic == protocol.TOPIC_LIDAR:
                t, pos, quat, _, pts = protocol.unpack_lidar(payload)
                world = pts.astype(np.float64) @ _rotation(quat).T + pos
                now = t if self.send_clock else self.bus.now()
                self.send_cloud(rosio.Cloud(now, self.frame, world.astype(np.float32)))


def main():
    bus = rosio.connect("lite_sim_bridge")
    SimBridge(bus)
    bus.spin()


if __name__ == "__main__":
    main()
