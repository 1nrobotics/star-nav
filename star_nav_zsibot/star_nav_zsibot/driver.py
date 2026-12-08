"""When the dog may walk, and how a velocity becomes the remote's sticks.

No ROS and no SDK here: the Driver works on a *dog* (link.Link, or a test's
own) with ``state()``, ``sticks(forward, turn, sideways)`` and
``command(name)``.

The SDK has no velocity command. It has the remote's sticks, each from -1 to
1, and the speed a full stick gives is the robot's affair (it depends on the
speed level, and the SDK does not tell it). So the driver needs that speed
measured (``full_forward``, ``full_sideways``, ``full_turn``;
scripts/zsibot_calibrate.py), and does not move the robot without it.

The rules:

  - It asks for the control (SDK control right) and sends sticks only once
    the robot says that the SDK has it.
  - When the robot gives the control to someone else (a person takes the
    remote), it does not ask again by itself: ``go`` does.
  - ``estop`` goes out at once and holds until ``go``. It reaches the robot
    only while the SDK has the control: the SDK passes no stop on without it
    (seen with the SDK of 2026-06-22). While a person has the remote, the
    stop is theirs, and ``estop`` here only keeps the driver from asking for
    the control.
  - Sticks other than 0 only while the robot stands in a mode it walks in, at
    the speed level the calibration is for, and with a velocity command not
    older than ``cmd_timeout``.
  - A stick is never pushed further than ``max_stick``.
"""

from star_nav_zsibot.link import COMMAND, CONTROL, FUNCTION, LEVEL, MODEL, SDK

DEFAULTS = {
    # The speed at a full stick, at ``speed_level``: m/s, m/s, rad/s. 0: not
    # measured, and the robot is not moved
    "full_forward": 0.0,
    "full_sideways": 0.0,
    "full_turn": 0.0,
    "max_stick": 0.5,          # no stick further than this (0 to 1)
    "speed_level": "slow",     # slow, normal, fast: asked for, and waited for;
                               # "": whatever the robot has
    "cmd_timeout": 0.3,        # a velocity command older than this is a stop
    "take_control": True,      # ask for the control at start (else: on "go")
    "ask_period": 1.0,         # seconds between two requests
    "ask_timeout": 10.0,       # asks for this long, then waits for "go"
    "mode_period": 5.0,        # seconds between two requests to stand up or
                               # for the move mode
    "stand_on_start": False,   # stand up once the control is there
    "move_mode": False,        # ask for the move mode once the robot stands
    "walk_modes": "stand_up move balance_stand",  # control modes it walks in
    "release_on_exit": True,   # give the control back to the remote at the end
}

ORDERS = ("go", "release", "estop", "stand", "sit", "hold", "lock", "move_mode")
_STANDING = ("stand_up", "move", "balance_stand")


class Driver:

    def __init__(self, dog, settings=None, log=None):
        cfg = dict(DEFAULTS, **(settings or {}))
        self.dog = dog
        self.cfg = cfg
        self.log = log or (lambda text, level="info": None)
        if cfg["speed_level"] not in ("", "slow", "normal", "fast"):
            raise ValueError("speed_level is '%s': slow, normal, fast or empty" % cfg["speed_level"])
        self.walk_modes = set(str(cfg["walk_modes"]).replace(",", " ").split())
        unknown = self.walk_modes - set(_STANDING)
        if unknown:
            raise ValueError("walk_modes: not a mode the robot stands in: %s" % ", ".join(sorted(unknown)))
        if not 0.0 < cfg["max_stick"] <= 1.0:
            raise ValueError("max_stick is %s: more than 0, at most 1" % cfg["max_stick"])
        self.full = (cfg["full_forward"], cfg["full_turn"], cfg["full_sideways"])
        self.calibrated = all(f > 0.0 for f in self.full)
        self.wants = bool(cfg["take_control"])  # asks for the control
        self.has = False       # had the control at the last step
        self.latch = ""        # estop, lost_control, refused: until "go"
        self.asking_since = None
        self.asked = ""        # the last request (the control, the speed level,
        self.asked_at = None   # a mode), and when
        self.estop_left = 0    # the stop is sent this many more times
        self.stand = bool(cfg["stand_on_start"])
        self.cmd = (0.0, 0.0, 0.0)  # forward, turn, sideways: m/s, rad/s
        self.cmd_at = None
        self.word = "no_link"
        self.sent = (0.0, 0.0, 0.0)  # the sticks last given

    # -- in -----------------------------------------------------------------

    def velocity(self, now, forward, sideways, turn):
        """A velocity command: m/s forward and to the left, rad/s to the left."""
        values = (float(forward), float(turn), float(sideways))
        if any(v != v for v in values):
            return
        self.cmd, self.cmd_at = values, now

    def order(self, now, word):
        """A person's order. Returns why it is not followed, or ""."""
        word = word.strip().lower()
        if word not in ORDERS:
            return "'%s' is not an order: %s" % (word, ", ".join(ORDERS))
        if word == "estop":
            self.latch, self.wants, self.stand = "estop", False, False
            self.estop_left = 5  # a packet may be lost
            if not self.has:
                self.log("estop: the SDK does not have the control (%s), and passes no stop on "
                         "without it: stop the robot with the remote" % self.word, "warn")
            self._stop_now()
            return ""
        if word == "go":
            self.latch, self.wants, self.asking_since, self.asked_at = "", True, None, None
            return ""
        if word == "release":
            self.wants, self.stand = False, False
            if self.has:
                self.dog.sticks(0.0, 0.0, 0.0)
                self.dog.command("remote_control")
                self.has = False  # given, not lost
            return ""
        if not self.has:
            return "'%s': the SDK does not have the control (%s)" % (word, self.word)
        if self.latch == "estop":
            return "'%s': stopped by estop; 'go' first" % word
        self.dog.sticks(0.0, 0.0, 0.0)
        self.dog.command(word)
        if word in ("sit", "lock"):
            self.stand = False
        return ""

    def _stop_now(self):
        self.dog.command("estop")
        self.estop_left -= 1
        if self.has:
            self.dog.sticks(0.0, 0.0, 0.0)

    # -- the step: 20 times a second ------------------------------------------

    def step(self, now):
        """Looks at the robot's state and sends what follows from it.
        Returns the driver's state as a word."""
        self.word = self._step(now)
        return self.word

    def _ask(self, now, command, period="ask_period"):
        """A command the robot answers by a change of its state: again every
        period until it has changed."""
        if (self.asked != command or self.asked_at is None
                or not 0.0 <= now - self.asked_at < self.cfg[period]):
            self.asked, self.asked_at = command, now
            self.dog.command(command)

    def _sticks(self, forward=0.0, turn=0.0, sideways=0.0):
        self.sent = (forward, turn, sideways)
        self.dog.sticks(forward, turn, sideways)

    def _step(self, now):
        cfg = self.cfg
        state = self.dog.state()
        if state is None:
            self.sent = (0.0, 0.0, 0.0)
            return "no_link"
        if self.estop_left > 0:
            self._stop_now()
        if not state.connected:
            if self.has:
                self._sticks()  # nobody may hear it
            return "no_robot"

        if state.function != SDK:
            self.sent = (0.0, 0.0, 0.0)
            if self.has:
                self.has, self.wants, self.stand = False, False, False
                if self.latch != "estop":
                    self.latch = "lost_control"
                self.log("the robot gave the control to '%s': waiting for 'go'"
                         % FUNCTION.get(state.function, state.function), "warn")
            if not self.wants:
                return self.latch or "waiting"
            if self.asking_since is None or now < self.asking_since:
                self.asking_since = now
            if now - self.asking_since > cfg["ask_timeout"]:
                self.wants, self.latch = False, "refused"
                self.log("asked for the control for %.0f s and did not get it: waiting for 'go'"
                         % cfg["ask_timeout"], "warn")
                return "refused"
            self._ask(now, "sdk_control")
            return "asking"

        if not self.has:
            self.has, self.asking_since, self.asked_at = True, None, None
            self.log("the SDK has the control")
        if self.latch == "estop":
            self._sticks()
            return "estop"
        self.latch = ""

        control = CONTROL.get(state.control, "none")
        if self.stand:
            if control in _STANDING:
                self.stand = False
            else:
                self._sticks()
                self._ask(now, "stand", "mode_period")
                return "standing_up"
        if cfg["speed_level"] and LEVEL.get(state.level) != cfg["speed_level"]:
            self._sticks()
            self._ask(now, cfg["speed_level"])
            return "setting_speed"
        if cfg["move_mode"] and control in ("stand_up", "balance_stand"):
            self._sticks()
            self._ask(now, "move_mode", "mode_period")
            return "entering_move_mode"
        if control not in self.walk_modes:
            self._sticks()
            return "not_standing"
        if not self.calibrated:
            self._sticks()
            return "not_calibrated"
        fresh = self.cmd_at is not None and 0.0 <= now - self.cmd_at <= cfg["cmd_timeout"]
        if not fresh or not any(self.cmd):
            self._sticks()
            return "ready"
        sticks = [v / full for v, full in zip(self.cmd, self.full)]
        # Further than max_stick: all three less, so that the robot walks the
        # same curve slower
        over = max(abs(s) for s in sticks) / cfg["max_stick"]
        if over > 1.0:
            sticks = [s / over for s in sticks]
        self._sticks(*sticks)
        return "moving"

    # -- out ----------------------------------------------------------------

    def status(self):
        """A line for a person."""
        state = self.dog.state()
        if state is None:
            return self.word
        if not state.connected:
            return "%s: nothing heard from the robot" % self.word
        text = ("%s | control: %s | mode: %s | speed: %s | %s | battery %d%% | faults: %d"
                % (self.word, FUNCTION.get(state.function, state.function),
                   CONTROL.get(state.control, state.control), LEVEL.get(state.level, state.level),
                   MODEL.get(state.model, state.model), state.power, state.faults))
        if self.word == "moving":
            text += " | sticks %.2f %.2f %.2f" % self.sent
        return text

    def close(self):
        """The end: no stick pushed, and the control back to the remote."""
        if self.has:
            self.dog.sticks(0.0, 0.0, 0.0)
            if self.cfg["release_on_exit"]:
                self.dog.command("remote_control")
            self.has = False


assert set(ORDERS) - {"go", "release"} <= set(COMMAND)
