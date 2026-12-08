"""zsibot_link from Python: starts the program (src/zsibot_link.cpp, the
vendor's SDK), gives it sticks and commands, and reads the robot's state.

    link = Link(find_program(), ip="192.168.234.1")
    link.state()                  # a State, or None while there is none
    link.command("sdk_control")
    link.sticks(0.2, 0.0, 0.0)    # forward, turn, sideways: each -1 to 1
    link.close()

No ROS here. The program stops the robot by itself when this side says
nothing for its --hold time, and when this side is gone.
"""

import collections
import os
import subprocess
import threading
import time

VERSION = 1

# What the SDK's getters give, as zsibot_link prints it (print_state). t: when
# the line was read (time.monotonic). quat: w x y z. speed: what the robot
# says of its own speed (speed, angle_speed, shift_speed, angle).
State = collections.namedtuple(
    "State", "t connected function control motion motion_type level model power faults "
             "battery_error volt current temperature quat rpy gyro acc position v_world v_body speed")

# zsibot::FunctionMode: who has the control
FUNCTION = {0: "none", 1: "remote", 2: "trace", 3: "sdk", 4: "general_sdk", 5: "roamer"}
# zsibot::ControlMode
CONTROL = {0: "none", 1: "stand_up", 2: "sit_down", 3: "lock", 4: "emergency_stop",
           5: "move", 6: "balance_stand", 7: "init"}
# zsibot::SpeedLevel
LEVEL = {0: "none", 1: "slow", 2: "normal", 3: "fast"}
# zsibot::Model: XG has feet, XGW and XGWHSPD have wheels
MODEL = {0: "XG", 1: "XGW", 2: "XGWHSPD"}
# zsibot::CmdCode, the ones zsibot_link passes on
COMMAND = {"estop": 0x5A, "stand": 0x7A, "sit": 0x6A, "move_mode": 0x8A, "hold": 0x9A,
           "lock": 0x9B, "slow": 0xAE, "normal": 0xAF, "fast": 0xB0,
           "remote_control": 0xAA, "sdk_control": 0xB3}

SDK = 3  # FunctionMode: this program has the control


def find_program(path=""):
    """zsibot_link: the given path, or the one the workspace built."""
    if path:
        if not os.access(path, os.X_OK):
            raise RuntimeError("%s: no such program" % path)
        return path
    tried = []
    for variable in ("AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "PATH"):
        for prefix in os.environ.get(variable, "").split(os.pathsep):
            candidate = (os.path.join(prefix, "zsibot_link") if variable == "PATH" else
                         os.path.join(prefix, "lib", "star_nav_zsibot", "zsibot_link"))
            if prefix and os.access(candidate, os.X_OK):
                return candidate
            tried.append(candidate)
    raise RuntimeError(
        "zsibot_link is not built. It needs Zhishen's SDK (scripts/fetch_zsibot_sdk.sh, then "
        "build again) and Ubuntu 22.04 or later; see star_nav_zsibot/README.md")


def parse_state(words, t):
    """The numbers of a state line."""
    v = [float(w) for w in words]
    if len(v) != 39:
        raise ValueError("a state line of %d numbers" % len(v))
    i = [int(x) for x in v[:10]]
    return State(t, bool(i[0]), i[1], i[2], i[3], i[4], i[5], i[6], i[7], i[8], i[9],
                 v[10], v[11], v[12], tuple(v[13:17]), tuple(v[17:20]), tuple(v[20:23]),
                 tuple(v[23:26]), tuple(v[26:29]), tuple(v[29:32]), tuple(v[32:35]),
                 tuple(v[35:39]))


class Link:

    def __init__(self, program, ip="192.168.234.1", send_port=8081, recv_port=8080, rate=20.0,
                 hold=0.3, limit=1.0, stale=0.5):
        self.about = ""    # serial number, name, versions
        self.faults = ""   # the robot's faults, as text
        self.error = ""    # why the program is of no use
        self.refused = []  # command codes the program did not pass on
        self.said = collections.deque(maxlen=50)  # the SDK's own lines
        self._state = None
        self._stale = stale
        self._lock = threading.Lock()
        self._process = subprocess.Popen(
            [program, "--ip", str(ip), "--send-port", str(int(send_port)),
             "--recv-port", str(int(recv_port)), "--rate", "%g" % rate, "--hold", "%g" % hold,
             "--limit", "%g" % limit],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, universal_newlines=True, bufsize=1,
            # A session of its own: Ctrl-C in the driver's terminal goes to the
            # driver, which stops the robot, gives the control back and then
            # ends this program
            start_new_session=True)
        self._reader = threading.Thread(target=self._read, name="zsibot_link")
        self._reader.daemon = True
        self._reader.start()

    def _read(self):
        first = True
        for line in self._process.stdout:
            words = line.split()
            if not words:
                continue
            try:
                if first:
                    first = False
                    if words[0] != "zsibot_link" or int(words[1]) != VERSION:
                        self.error = "not zsibot_link %d: '%s'" % (VERSION, line.strip())
                elif words[0] == "state":
                    self._state = parse_state(words[1:], time.monotonic())
                elif words[0] == "about":
                    self.about = " ".join(words[1:])
                elif words[0] == "faults":
                    self.faults = " ".join(words[1:])
                elif words[0] == "refused":
                    self.refused.append(int(words[1]))
                elif words[0] == "error":
                    self.error = " ".join(words[1:])
                else:
                    self.said.append(line.strip())
            except (ValueError, IndexError):
                self.said.append(line.strip())
        self._state = None

    def alive(self):
        return self._process.poll() is None and not self.error

    def state(self):
        """The robot's state as the SDK has it, or None: the program has
        ended, or has said nothing for ``stale`` seconds."""
        state = self._state
        if state is None or not self.alive() or time.monotonic() - state.t > self._stale:
            return None
        return state

    def _write(self, text):
        with self._lock:
            try:
                self._process.stdin.write(text)
                self._process.stdin.flush()
            except (OSError, ValueError):
                pass  # it has ended: alive() says so

    def sticks(self, forward, turn, sideways):
        """The remote's sticks, each -1 to 1; turn and sideways to the left."""
        self._write("s %.4f %.4f %.4f\n" % (forward, turn, sideways))

    def command(self, name):
        self._write("c %d\n" % COMMAND[name])

    def close(self, wait=4.0):
        """Ends the program; it sets the sticks to 0 before it goes."""
        with self._lock:
            try:
                self._process.stdin.close()
            except (OSError, ValueError):
                pass
        try:
            self._process.wait(timeout=wait)
        except subprocess.TimeoutExpired:
            self._process.kill()
            self._process.wait()
        self._reader.join(1.0)
        self._process.stdout.close()
