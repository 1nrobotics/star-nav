#!/usr/bin/env python3
"""A stand-in for the dog: it speaks the protocol of Zhishen's L1 SDK on UDP,
so that the driver and the vendor's own library are tested without the robot.

    python3 fake_dog.py                    # on its own: stands, walks, counts
    python3 fake_dog.py --sim 127.0.0.1    # and moves the Lite3 in Star Nav's
                                           # MuJoCo simulator with the sticks

What it knows of the protocol was read off the SDK (genisom_L1_sdk of
2026-06-22) by sending it messages and looking at what its getters gave
back, and at what it sends:

  SDK -> robot   {"type":"heartbeat","role":"sdk"}             20 a second
                 {"type":"cmd","role":"sdk","cmd":179}         SetCmd
                 {"type":"remote","role":"sdk","joystick":[-turn, -forward,
                  -sideways, -head],"button":[14 numbers]}     SetRemote
  robot -> SDK   dog_state, feedback, speed_set, imu_info, odom_info,
                 dev_info, version, fault_info                 (messages())

What the *robot* does with them is NOT known from the SDK, and is this
file's guess, each chosen so that a test proves more, not less:

  - it obeys the SDK's sticks and commands only while the SDK has the
    control, which it gives a moment after it is asked for;
  - it keeps walking on the last sticks it got, for ever: the stop has to
    come from the driver;
  - it walks in the control modes of ``walk_modes``;
  - a full stick is ``FULL[level]``, and less stick is in proportion.

No ROS here. With --sim it needs pyzmq and the simulator's package on
PYTHONPATH (for its protocol).
"""

import argparse
import json
import math
import signal
import socket
import threading
import time

# m/s forward, m/s sideways, rad/s at a full stick: made up
FULL = {"low": (0.8, 0.4, 1.2), "mid": (1.6, 0.6, 2.0), "high": (3.0, 0.8, 3.0)}
STUNTS = set(range(0x01, 0x0D)) | {0xC1, 0xC2, 0xC3, 0xC4}


class FakeDog:

    def __init__(self, ip="127.0.0.1", port=8081, sdk_port=8080, model="XG", grant=True,
                 grant_delay=0.3, stand_time=1.0, walk_modes=("stand_up", "rl", "stay"),
                 sim_host="", rate=100.0):
        self.model = model
        self.grant = grant            # gives the SDK the control when asked
        self.grant_delay = grant_delay
        self.stand_time = stand_time
        self.walk_modes = set(walk_modes)
        self.function = "remote"      # remote, sdk
        self.control_mode = "stand_down"
        self.level = "mid"
        self.sticks = (0.0, 0.0, 0.0)  # forward, turn, sideways, as last obeyed
        self.pose = [0.0, 0.0, 0.0]    # x, y, heading
        self.velocity = (0.0, 0.0, 0.0)  # forward, sideways, turn
        self.quat = (1.0, 0.0, 0.0, 0.0)
        self.z = 0.3
        self.faults = []
        self.silent = False           # says nothing: a lost connection
        self.commands = []            # (code, role), every one received
        self.stunts = []              # the ones that must never come
        self.remotes = []             # (time, forward, turn, sideways) received
        self.ignored = 0              # sticks received without the control
        self.heard = None             # when the last heartbeat came
        self.sdk = None               # where the SDK is
        self._due = []                # (when, attribute, value)
        self._sent = {}
        self._period = 1.0 / rate
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind((ip, port))
        self._sock.setblocking(False)
        self._sdk_port = sdk_port
        self._sim = Sim(sim_host) if sim_host else None

    # -- what a test does to it -------------------------------------------

    def start(self):
        self._thread = threading.Thread(target=self.run, name="fake_dog")
        self._thread.daemon = True
        self._thread.start()
        return self

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join()
        self._sock.close()

    def take_by_remote(self):
        """A person takes the control with the remote."""
        with self._lock:
            self.function = "remote"
            self.sticks = (0.0, 0.0, 0.0)

    def moving(self):
        return any(abs(v) > 1e-6 for v in self.velocity)

    # -- the protocol -----------------------------------------------------

    def on_packet(self, data, address, now):
        try:
            message = json.loads(data.decode())
            kind, role = message["type"], message.get("role")
        except (ValueError, KeyError, UnicodeDecodeError):
            return
        if kind == "heartbeat":
            self.heard, self.sdk = now, (address[0], self._sdk_port)
        elif kind == "cmd":
            self.on_command(int(message["cmd"]), role, now)
        elif kind == "remote":
            # + 0.0: a stick at rest is 0, not -0
            turn, forward, sideways = (-float(v) + 0.0 for v in message["joystick"][:3])
            self.remotes.append((now, forward, turn, sideways))
            if role == self.function:
                self.sticks = (forward, turn, sideways)
            else:
                self.ignored += 1

    def on_command(self, code, role, now):
        self.commands.append((code, role))
        if code in STUNTS:
            self.stunts.append(code)
            return
        if code == 0x5A:  # emergency stop: from anyone
            self.control_mode, self.sticks, self._due = "emergency", (0.0, 0.0, 0.0), []
        elif code == 0xB3:  # the SDK asks for the control
            if self.grant and role == "sdk":
                self._due.append((now + self.grant_delay, "function", "sdk"))
        elif code == 0xAA:  # the control to the remote
            self.function, self.sticks = "remote", (0.0, 0.0, 0.0)
        elif role != self.function:
            return
        elif code == 0x7A:
            self._due.append((now + self.stand_time, "control_mode", "stand_up"))
        elif code == 0x6A:
            self.sticks = (0.0, 0.0, 0.0)
            self._due.append((now + self.stand_time, "control_mode", "stand_down"))
        elif code == 0x8A and self.control_mode in ("stand_up", "stay"):
            self.control_mode = "rl"
        elif code == 0x9A and self.control_mode in ("stand_up", "rl"):
            self.control_mode = "stay"
        elif code == 0x9B:
            self.control_mode, self.sticks = "lock", (0.0, 0.0, 0.0)
        elif code in (0xAE, 0xAF, 0xB0):
            self.level = {0xAE: "low", 0xAF: "mid", 0xB0: "high"}[code]

    def messages(self):
        """(name, period, message): what the robot says, and how often."""
        x, y, yaw = self.pose
        forward, sideways, turn = self.velocity
        c, s = math.cos(yaw), math.sin(yaw)
        world = [forward * c - sideways * s, forward * s + sideways * c, 0.0]
        limits = {name: dict(x=f[0], y=f[1], yaw=f[2]) for name, f in FULL.items()}
        return [
            ("dog_state", 0.2, dict(power=77, temp=31.5, sn="FAKE-0001", speed=forward,
                                    angle_speed=turn, shift_speed=sideways, angle=0.0,
                                    dev_name="fake dog", ssid="fake", model=self.model)),
            ("feedback", 0.05, dict(function=self.function, control_mode=self.control_mode,
                                    motion_mode="rest", motion_type="unknown",
                                    motor_temp=[30.0] * 16)),
            ("speed_set", 0.2, dict(level=self.level, **limits)),
            ("imu_info", 0.02, dict(acc=[0.0, 0.0, 9.81], gyro=[0.0, 0.0, turn],
                                    quat=list(self.quat), rpy=[0.0, 0.0, yaw])),
            ("odom_info", 0.02, dict(v_world=world, position=[x, y, self.z],
                                     omega_world=[0.0, 0.0, turn],
                                     v_body=[forward, sideways, 0.0],
                                     omega_body=[0.0, 0.0, turn])),
            ("dev_info", 1.0, dict(battery=dict(current=1500.0, error=0, power=77, temp=30.5,
                                                volt=25200.0))),
            ("version", 1.0, dict(version=dict(mc="fake-1", dog_task="fake-1"))),
            ("fault_info", 1.0, dict(faults=self.faults)),
        ]

    # -- the loop ---------------------------------------------------------

    def step(self, now, dt):
        while True:
            try:
                data, address = self._sock.recvfrom(65536)
            except (BlockingIOError, OSError):
                break
            self.on_packet(data, address, now)
        for item in [d for d in self._due if d[0] <= now]:
            self._due.remove(item)
            setattr(self, item[1], item[2])
        walks = self.function == "sdk" and self.control_mode in self.walk_modes
        full = FULL[self.level]
        forward, turn, sideways = self.sticks if walks else (0.0, 0.0, 0.0)
        wanted = (forward * full[0], sideways * full[1], turn * full[2])
        if self._sim:
            self._sim.step(self, wanted)
        else:
            self.velocity = wanted
            x, y, yaw = self.pose
            c, s = math.cos(yaw), math.sin(yaw)
            self.pose = [x + (wanted[0] * c - wanted[1] * s) * dt,
                         y + (wanted[0] * s + wanted[1] * c) * dt, yaw + wanted[2] * dt]
            self.quat = (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))
        if self.sdk is None or self.silent:
            return
        for name, period, message in self.messages():
            if now - self._sent.get(name, -1e9) >= period:
                self._sent[name] = now
                self._sock.sendto(json.dumps(dict(message, type=name)).encode(), self.sdk)

    def run(self):
        last = time.monotonic()
        while not self._stop.is_set():
            now = time.monotonic()
            with self._lock:
                self.step(now, now - last)
            last = now
            time.sleep(self._period)


class Sim:
    """The Lite3 in Star Nav's MuJoCo simulator as the dog's body: the
    velocity goes to it, and its state is what the dog reports."""

    def __init__(self, host, state_port=5555, command_port=5556):
        import zmq
        from star_nav_mujoco import protocol
        self.zmq, self.protocol = zmq, protocol
        context = zmq.Context.instance()
        self.sub = context.socket(zmq.SUB)
        self.sub.connect("tcp://%s:%d" % (host, state_port))
        self.sub.setsockopt(zmq.SUBSCRIBE, protocol.TOPIC_STATE)
        self.pub = context.socket(zmq.PUB)
        self.pub.connect("tcp://%s:%d" % (host, command_port))
        self.t = 0.0

    def step(self, dog, wanted):
        state = None
        while True:
            try:
                _, payload = self.sub.recv_multipart(self.zmq.NOBLOCK)
            except self.zmq.Again:
                break
            state = self.protocol.unpack_state(payload)
        if state is not None:
            self.t = state.t
            w, x, y, z = state.quat
            yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
            c, s = math.cos(yaw), math.sin(yaw)
            dog.pose = [float(state.pos[0]), float(state.pos[1]), yaw]
            dog.z = float(state.pos[2])
            dog.quat = tuple(float(v) for v in state.quat)
            dog.velocity = (float(state.vel[0] * c + state.vel[1] * s),
                            float(-state.vel[0] * s + state.vel[1] * c), float(state.omega[2]))
        self.pub.send_multipart([self.protocol.TOPIC_VEL,
                                 self.protocol.pack_vel(self.t, *wanted)])


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--ip", default="127.0.0.1", help="the address it listens on")
    parser.add_argument("--port", type=int, default=8081)
    parser.add_argument("--sdk-port", type=int, default=8080)
    parser.add_argument("--model", default="XG")
    parser.add_argument("--sim", default="", metavar="HOST",
                        help="Star Nav's MuJoCo simulator as the dog's body")
    parser.add_argument("--walk-modes", nargs="+", default=["stand_up", "rl", "stay"])
    parser.add_argument("--report", type=float, default=5.0, help="seconds between two lines")
    args = parser.parse_args()

    def end(_signal, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, end)
    signal.signal(signal.SIGINT, end)
    dog = FakeDog(args.ip, args.port, args.sdk_port, args.model, walk_modes=args.walk_modes,
                  sim_host=args.sim, rate=50.0 if args.sim else 100.0).start()
    print("fake dog on %s:%d%s" % (args.ip, args.port,
                                   ", body: the simulator at " + args.sim if args.sim else ""),
          flush=True)
    try:
        while True:
            time.sleep(args.report)
            print("fake dog: control %s, mode %s, level %s, at %.2f %.2f, commands %d, sticks "
                  "%d (%d without the control), stunts %d"
                  % (dog.function, dog.control_mode, dog.level, dog.pose[0], dog.pose[1],
                     len(dog.commands), len(dog.remotes), dog.ignored, len(dog.stunts)),
                  flush=True)
    except KeyboardInterrupt:
        pass
    dog.stop()
    print("fake dog at the end: control %s, mode %s, sticks %g %g %g, %d commands (%s), %d stunts"
          % ((dog.function, dog.control_mode) + dog.sticks + (
              len(dog.commands), " ".join("%d" % c for c, _ in dog.commands[-20:]),
              len(dog.stunts))), flush=True)


if __name__ == "__main__":
    main()
