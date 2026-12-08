"""The driver as a node: velocity commands to Zhishen's dog, through its SDK.

  in   cmd_vel    geometry_msgs/TwistStamped  (Twist with cmd_stamped false):
                                              m/s forward and to the left,
                                              rad/s, the robot's own frame
       ~command   std_msgs/String             go, release, estop, stand, sit,
                                              hold, lock, move_mode
  out  ~state     std_msgs/String             no_link, no_robot, waiting,
                                              asking, refused, lost_control,
                                              estop, standing_up,
                                              setting_speed,
                                              entering_move_mode,
                                              not_standing, not_calibrated,
                                              ready, moving
       ~status    std_msgs/String             the state and the robot's, a
                                              line a second
       ~odom      nav_msgs/Odometry           the robot's own odometry (with
                                              publish_odom)

The same file runs under ROS 1 and ROS 2, on star_nav_lite's bus. The rules
are in driver.py, the SDK is behind link.py.
"""

import threading
import time

from star_nav_lite import rosio
from star_nav_zsibot.driver import DEFAULTS, Driver
from star_nav_zsibot.link import Link, find_program

# The node's own settings, beside the Driver's
NODE_DEFAULTS = {
    "link": "",                  # zsibot_link; "": the one the workspace built
    "robot_ip": "192.168.234.1",
    "send_port": 8081,           # the robot's port
    "recv_port": 8080,           # this computer's
    "rate": 20.0,                # sticks a second
    "hold": 0.3,                 # zsibot_link's own stop: seconds without sticks
    "cmd_stamped": True,         # cmd_vel as TwistStamped; false: Twist
    "publish_odom": False,
    "odom_frame": "odom",
}


def load_profile(path):
    """The driver's settings from a YAML file: {setting: value}."""
    import yaml
    with open(path) as f:
        profile = yaml.safe_load(f) or {}
    unknown = sorted(set(profile) - set(DEFAULTS) - set(NODE_DEFAULTS))
    if unknown:
        raise ValueError("%s: not a setting of the driver: %s" % (path, ", ".join(unknown)))
    return profile


def settings(bus):
    """Every setting: its default, replaced by the profile's value (the file
    the parameter ``profile`` names), replaced by the parameter's."""
    values = dict(DEFAULTS, **NODE_DEFAULTS)
    path = bus.param("profile", "")
    if path:
        values.update(load_profile(path))
    for name, default in list(values.items()):
        value = bus.param(name, default)
        if isinstance(default, bool):
            # A launch file may give it as a word
            value = value.lower() in ("true", "1") if isinstance(value, str) else bool(value)
        elif isinstance(default, float):
            value = float(value)
        elif isinstance(default, int):
            value = int(value)
        values[name] = value
    return values


class ZsibotDriver:

    def __init__(self, bus, dog=None, clock=time.monotonic):
        self.bus = bus
        # The driver's timeouts run on this computer's clock, not on ROS
        # time: that one may be a simulator's, and stop
        self.clock = clock
        cfg = settings(bus)
        self.cfg = cfg
        self.dog = dog or Link(find_program(cfg["link"]), cfg["robot_ip"], cfg["send_port"],
                               cfg["recv_port"], rate=cfg["rate"], hold=cfg["hold"],
                               limit=cfg["max_stick"])
        self.driver = Driver(self.dog, {k: cfg[k] for k in DEFAULTS}, bus.log)
        self.lock = threading.Lock()  # rospy calls from several threads
        self.word = None
        self.status_at = None
        self.said = 0  # lines of the SDK already in the log
        self.send_state = bus.advertise("string", "~state", latched=True)
        self.send_status = bus.advertise("string", "~status")
        self.send_odom = (bus.advertise("odom", "~odom") if cfg["publish_odom"] else None)
        bus.subscribe("velocity" if cfg["cmd_stamped"] else "twist", "cmd_vel", self.on_velocity)
        bus.subscribe("string", "~command", self.on_command)
        if bus.threads:
            # A thread, not a timer of the bus: that one runs on ROS time
            thread = threading.Thread(target=self.run, name="zsibot_driver")
            thread.daemon = True
            thread.start()
        else:
            bus.timer(1.0 / cfg["rate"], self.tick)
        if self.driver.calibrated:
            bus.log("zsibot driver: robot at %s, a full stick is %.2f m/s forward, %.2f m/s "
                    "sideways, %.2f rad/s; no stick beyond %.2f"
                    % (cfg["robot_ip"], cfg["full_forward"], cfg["full_sideways"],
                       cfg["full_turn"], cfg["max_stick"]))
        else:
            bus.log("zsibot driver: full_forward, full_sideways and full_turn are not all set: "
                    "the robot will not be moved (scripts/zsibot_calibrate.py measures them)",
                    "warn")

    def on_velocity(self, velocity):
        with self.lock:
            self.driver.velocity(self.clock(), velocity.forward, velocity.sideways,
                                 velocity.turn)

    def on_command(self, word):
        with self.lock:
            refused = self.driver.order(self.clock(), word)
        if refused:
            self.bus.log("command refused: " + refused, "warn")
        else:
            self.bus.log("command: " + word.strip().lower())

    def run(self):
        period = 1.0 / self.cfg["rate"]
        while self.bus.ok():
            began = time.monotonic()
            try:
                self.tick()
            except Exception as error:  # after ROS shut down, a send fails
                if self.bus.ok():
                    self.bus.log("the driver's step: %r" % (error,), "error")
            time.sleep(max(0.0, period - (time.monotonic() - began)))

    def tick(self):
        now = self.clock()
        with self.lock:
            word = self.driver.step(now)
        if word != self.word:
            self.word = word
            self.send_state(word)
            self.bus.log("state: " + self.driver.status(),
                         "warn" if word in ("no_link", "no_robot", "refused", "lost_control",
                                            "estop") else "info")
            if word == "no_link" and getattr(self.dog, "error", ""):
                self.bus.log("zsibot_link: " + self.dog.error, "error")
        if self.status_at is None or not 0.0 <= now - self.status_at < 1.0:
            self.status_at = now
            self.send_status(self.driver.status())
            said = list(getattr(self.dog, "said", ()))
            for line in said[self.said:]:
                self.bus.log("sdk: " + line)
            self.said = len(said)
        state = self.dog.state()
        if self.send_odom and state is not None and state.connected:
            self.send_odom(rosio.Odom(self.bus.now(), self.cfg["odom_frame"], state.position,
                                      state.quat, state.v_body, state.gyro))

    def close(self):
        with self.lock:
            self.driver.close()
        if hasattr(self.dog, "close"):
            self.dog.close()


def main():
    bus = rosio.connect("zsibot_driver")
    try:
        node = ZsibotDriver(bus)
    except (RuntimeError, ValueError, OSError) as error:
        # No zsibot_link, or a setting that is none: said in a line
        bus.log("zsibot driver: %s" % error, "error")
        raise SystemExit(1)
    try:
        bus.spin()
    finally:
        node.close()
