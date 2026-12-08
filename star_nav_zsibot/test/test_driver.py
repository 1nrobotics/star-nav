#!/usr/bin/env python3
"""The driver's rules, without ROS, without the SDK and without a robot: on
a dog that this file scripts.

    python3 -B star_nav_zsibot/test/test_driver.py
"""

import os
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
# The lite planner's package, for its bus: beside this one in the repository
sys.path.append(os.path.join(HERE, "..", "..", "planner", "lite"))

from star_nav_lite import rosio  # noqa: E402
from star_nav_lite.rosio.local import Hub  # noqa: E402
from star_nav_zsibot import link  # noqa: E402
from star_nav_zsibot.driver import DEFAULTS, ORDERS, Driver  # noqa: E402
from star_nav_zsibot.node import NODE_DEFAULTS, ZsibotDriver, load_profile, settings  # noqa: E402

REMOTE, SDK = 1, 3
STAND_UP, SIT_DOWN, EMERGENCY, MOVE = 1, 2, 4, 5
CALIBRATED = dict(full_forward=0.8, full_sideways=0.4, full_turn=1.2)


class Dog:
    """What the driver sees of the robot. It follows commands as the fake
    dog does (fake_dog.py), at once; ``grant`` false: it keeps the control."""

    def __init__(self, **state):
        self.now = link.parse_state(["0"] * 39, 0.0)._replace(**dict(dict(
            connected=True, function=REMOTE, control=SIT_DOWN, level=2, power=77), **state))
        self.grant = True
        self.out = []  # ("sticks", forward, turn, sideways) and ("command", name)

    def state(self):
        return self.now

    def set(self, **state):
        self.now = self.now._replace(**state)

    def sticks(self, forward, turn, sideways):
        self.out.append(("sticks", forward, turn, sideways))

    def command(self, name):
        self.out.append(("command", name))
        has = self.now.function == SDK
        if name == "estop":
            self.set(control=EMERGENCY)
        elif name == "sdk_control":
            if self.grant:
                self.set(function=SDK)
        elif name == "remote_control":
            self.set(function=REMOTE)
        elif has and name in ("stand", "sit", "move_mode", "hold", "lock"):
            self.set(control={"stand": STAND_UP, "sit": SIT_DOWN, "move_mode": MOVE, "hold": 6,
                              "lock": 3}[name])
        elif has and name in ("slow", "normal", "fast"):
            self.set(level={"slow": 1, "normal": 2, "fast": 3}[name])

    def commands(self):
        return [o[1] for o in self.out if o[0] == "command"]

    def pushed(self):
        """The sticks that were not all 0."""
        return [o[1:] for o in self.out if o[0] == "sticks" and any(o[1:])]

    def last(self):
        return [o for o in self.out if o[0] == "sticks"][-1][1:]


class Run:

    def __init__(self, dog=None, **cfg):
        self.dog = dog or Dog()
        self.logs = []
        self.driver = Driver(self.dog, dict(CALIBRATED, **cfg),
                             lambda text, level="info": self.logs.append((level, text)))
        self.t = 0.0
        self.words = []

    def run(self, seconds, velocity=None):
        """Steps at 20 Hz; a velocity (forward, sideways, turn) comes with each."""
        for _ in range(int(round(seconds * 20))):
            self.t += 0.05
            if velocity is not None:
                self.driver.velocity(self.t, *velocity)
            word = self.driver.step(self.t)
            if not self.words or self.words[-1] != word:
                self.words.append(word)
        return self.driver.word

    def order(self, word):
        return self.driver.order(self.t, word)

    def standing(self):
        """In control, at the slow level, on its feet."""
        self.run(0.5)
        assert self.order("stand") == ""
        assert self.run(1.5) == "ready", self.words
        return self


class TheControl(unittest.TestCase):

    def test_it_asks_for_the_control_and_sends_no_stick_before_it_has_it(self):
        run = Run()
        run.dog.grant = False
        self.assertEqual(run.run(3.0, velocity=(0.4, 0.0, 0.0)), "asking")
        self.assertEqual(run.dog.commands(), ["sdk_control"] * 3)  # once a second
        self.assertEqual([o for o in run.dog.out if o[0] == "sticks"], [])

    def test_it_stops_asking_after_ask_timeout_and_go_asks_again(self):
        run = Run()
        run.dog.grant = False
        self.assertEqual(run.run(12.0), "refused")
        asked = len(run.dog.commands())
        self.assertLessEqual(asked, 11)
        run.run(5.0)
        self.assertEqual(len(run.dog.commands()), asked)
        run.dog.grant = True
        self.assertEqual(run.order("go"), "")
        run.run(0.2)
        self.assertEqual(run.dog.state().function, SDK)

    def test_without_take_control_it_waits_for_go(self):
        run = Run(take_control=False)
        self.assertEqual(run.run(3.0), "waiting")
        self.assertEqual(run.dog.out, [])
        run.order("go")
        run.run(0.2)
        self.assertEqual(run.dog.commands(), ["sdk_control", "slow"])

    def test_when_a_person_takes_the_control_it_does_not_take_it_back(self):
        run = Run().standing()
        self.assertEqual(run.run(1.0, velocity=(0.4, 0.0, 0.0)), "moving")
        run.dog.set(function=REMOTE)
        before = len(run.dog.out)
        self.assertEqual(run.run(5.0, velocity=(0.4, 0.0, 0.0)), "lost_control")
        self.assertEqual(run.dog.out[before:], [])  # no stick, no request
        self.assertTrue(any("gave the control" in text for _, text in run.logs))
        run.order("go")
        self.assertEqual(run.run(1.0, velocity=(0.4, 0.0, 0.0)), "moving")

    def test_release_gives_the_control_back_and_is_not_a_loss(self):
        run = Run().standing()
        self.assertEqual(run.order("release"), "")
        self.assertEqual(run.dog.commands()[-1], "remote_control")
        self.assertEqual(run.run(2.0, velocity=(0.4, 0.0, 0.0)), "waiting")
        self.assertEqual(run.dog.commands()[-1], "remote_control")

    def test_the_end_stops_the_robot_and_gives_the_control_back(self):
        run = Run().standing()
        run.run(1.0, velocity=(0.4, 0.0, 0.0))
        run.driver.close()
        self.assertEqual(run.dog.out[-2:], [("sticks", 0.0, 0.0, 0.0), ("command", "remote_control")])
        kept = Run(release_on_exit=False).standing()
        kept.driver.close()
        self.assertEqual(kept.dog.out[-1], ("sticks", 0.0, 0.0, 0.0))


class Walking(unittest.TestCase):

    def test_a_velocity_becomes_sticks_in_the_sdks_order(self):
        run = Run().standing()
        run.run(0.5, velocity=(0.2, 0.1, -0.3))  # forward, sideways, turn
        forward, turn, sideways = run.dog.last()
        self.assertAlmostEqual(forward, 0.2 / 0.8)
        self.assertAlmostEqual(sideways, 0.1 / 0.4)
        self.assertAlmostEqual(turn, -0.3 / 1.2)

    def test_no_stick_beyond_max_stick_and_the_curve_is_kept(self):
        run = Run(max_stick=0.4).standing()
        run.run(0.5, velocity=(1.6, 0.0, 1.2))  # sticks of 2 and 1
        forward, turn, sideways = run.dog.last()
        self.assertAlmostEqual(forward, 0.4)
        self.assertAlmostEqual(turn, 0.2)
        self.assertTrue(all(abs(v) <= 0.4 + 1e-9 for o in run.dog.pushed() for v in o))

    def test_a_command_that_stops_coming_is_a_stop(self):
        run = Run().standing()
        self.assertEqual(run.run(1.0, velocity=(0.4, 0.0, 0.0)), "moving")
        before = len(run.dog.pushed())
        self.assertEqual(run.run(1.0), "ready")
        # cmd_timeout is 0.3 s: at most 6 more steps with the stick pushed
        self.assertLessEqual(len(run.dog.pushed()) - before, 6)
        self.assertEqual(run.dog.last(), (0.0, 0.0, 0.0))

    def test_not_calibrated_it_never_pushes_a_stick(self):
        for missing in CALIBRATED:
            run = Run(**{missing: 0.0})
            run.run(0.5)
            run.order("stand")
            self.assertEqual(run.run(2.0, velocity=(0.4, 0.2, 0.5)), "not_calibrated")
            self.assertEqual(run.dog.pushed(), [])

    def test_it_walks_only_while_the_robot_stands(self):
        run = Run()
        self.assertEqual(run.run(2.0, velocity=(0.4, 0.0, 0.0)), "not_standing")
        self.assertEqual(run.dog.pushed(), [])
        run.order("stand")
        self.assertEqual(run.run(1.0, velocity=(0.4, 0.0, 0.0)), "moving")
        run.order("sit")
        self.assertEqual(run.run(1.0, velocity=(0.4, 0.0, 0.0)), "not_standing")
        self.assertEqual(run.dog.last(), (0.0, 0.0, 0.0))

    def test_walk_modes_names_the_modes_it_walks_in(self):
        run = Run(walk_modes="move")
        run.run(0.5)
        run.order("stand")
        self.assertEqual(run.run(1.0, velocity=(0.4, 0.0, 0.0)), "not_standing")
        run.order("move_mode")
        self.assertEqual(run.run(1.0, velocity=(0.4, 0.0, 0.0)), "moving")
        with self.assertRaises(ValueError):
            Run(walk_modes="sit_down")

    def test_it_walks_only_at_the_speed_level_it_is_calibrated_for(self):
        dog = Dog()
        run = Run(dog)
        run.run(0.5)
        self.assertEqual(dog.state().level, 1)  # asked for, and given
        run.order("stand")
        self.assertEqual(run.run(1.0, velocity=(0.4, 0.0, 0.0)), "moving")
        dog.set(level=3)  # someone sets it to fast
        dog.command = lambda name: dog.out.append(("command", name))  # and it stays there
        pushed = len(dog.pushed())
        self.assertEqual(run.run(3.0, velocity=(0.4, 0.0, 0.0)), "setting_speed")
        self.assertLessEqual(len(dog.pushed()) - pushed, 0)
        self.assertIn("slow", dog.commands()[-3:])
        any_level = Run(speed_level="")
        any_level.run(0.5)
        self.assertNotIn("slow", any_level.dog.commands())

    def test_stand_on_start_and_move_mode(self):
        run = Run(stand_on_start=True, move_mode=True)
        self.assertEqual(run.run(3.0), "ready")
        self.assertEqual(run.dog.commands(), ["sdk_control", "stand", "slow", "move_mode"])
        self.assertEqual(run.dog.state().control, MOVE)
        # It stood up once: a person who sits it down is not overruled
        run.order("sit")
        self.assertEqual(run.run(8.0), "not_standing")
        self.assertEqual(run.dog.commands().count("stand"), 1)

    def test_a_robot_that_does_not_stand_up_is_asked_again_slowly(self):
        dog = Dog(function=SDK)
        dog.command = lambda name: dog.out.append(("command", name))  # it follows nothing
        run = Run(dog, stand_on_start=True)
        self.assertEqual(run.run(11.0), "standing_up")
        self.assertEqual(dog.commands(), ["stand"] * 3)  # every 5 s


class Stopping(unittest.TestCase):

    def test_estop_goes_out_at_once_several_times_and_holds_until_go(self):
        run = Run().standing()
        run.run(1.0, velocity=(0.4, 0.0, 0.0))
        self.assertEqual(run.order("estop"), "")
        self.assertEqual(run.dog.out[-2:], [("command", "estop"), ("sticks", 0.0, 0.0, 0.0)])
        pushed = len(run.dog.pushed())
        self.assertEqual(run.run(3.0, velocity=(0.4, 0.0, 0.0)), "estop")
        self.assertEqual(run.dog.commands().count("estop"), 5)
        self.assertEqual(len(run.dog.pushed()), pushed)
        self.assertIn("estop", run.order("stand"))  # no order but go
        run.order("go")
        self.assertEqual(run.run(1.0, velocity=(0.4, 0.0, 0.0)), "not_standing")
        run.order("stand")
        self.assertEqual(run.run(1.0, velocity=(0.4, 0.0, 0.0)), "moving")

    def test_estop_is_sent_without_the_control_too(self):
        run = Run(take_control=False)
        run.run(1.0)
        run.order("estop")
        self.assertEqual(run.run(1.0), "estop")
        self.assertEqual(run.dog.commands(), ["estop"] * 5)
        self.assertEqual(run.dog.pushed(), [])
        # and the driver says that the SDK does not pass it on (test_link.py)
        self.assertIn("stop the robot with the remote", run.logs[-1][1])
        self.assertEqual(run.logs[-1][0], "warn")

    def test_no_link_and_no_robot(self):
        run = Run().standing()
        run.run(1.0, velocity=(0.4, 0.0, 0.0))
        state = run.dog.state()
        run.dog.now = None  # zsibot_link has ended
        before = len(run.dog.out)
        self.assertEqual(run.run(1.0, velocity=(0.4, 0.0, 0.0)), "no_link")
        self.assertEqual(run.dog.out[before:], [])
        run.dog.now = state._replace(connected=False)  # the robot is not heard
        self.assertEqual(run.run(1.0, velocity=(0.4, 0.0, 0.0)), "no_robot")
        self.assertEqual(run.dog.pushed()[before:], [o for o in run.dog.pushed()[before:] if not any(o)])
        self.assertEqual(run.dog.last(), (0.0, 0.0, 0.0))
        run.dog.now = state
        self.assertEqual(run.run(1.0, velocity=(0.4, 0.0, 0.0)), "moving")


class Orders(unittest.TestCase):

    def test_orders_need_the_control(self):
        run = Run(take_control=False)
        run.run(0.5)
        for word in ("stand", "sit", "hold", "lock", "move_mode"):
            self.assertIn("does not have the control", run.order(word))
        self.assertEqual(run.dog.out, [])

    def test_what_is_not_an_order_is_refused(self):
        run = Run().standing()
        before = len(run.dog.out)
        for word in ("jump", "back_flip", "fast", "sdk_control", "", "3"):
            self.assertIn("not an order", run.order(word))
        self.assertEqual(run.dog.out[before:], [])

    def test_no_stunt_has_a_name(self):
        codes = set(link.COMMAND.values())
        self.assertFalse(codes & (set(range(0x01, 0x0D)) | {0xC1, 0xC2, 0xC3, 0xC4, 0xB4, 0xB5}))
        self.assertTrue(set(ORDERS) - {"go", "release"} <= set(link.COMMAND))

    def test_the_status_is_a_line_for_a_person(self):
        run = Run().standing()
        run.run(0.5, velocity=(0.4, 0.0, 0.0))
        status = run.driver.status()
        for part in ("moving", "control: sdk", "mode: stand_up", "speed: slow", "XG", "77%",
                     "sticks 0.50"):
            self.assertIn(part, status)


class TheNode(unittest.TestCase):
    """node.py on the bus without ROS, with the scripted dog."""

    def setUp(self):
        self.hub = Hub()
        self.dog = Dog()
        self.node = ZsibotDriver(self.hub.bus("zsibot_driver", **CALIBRATED), dog=self.dog,
                                 clock=lambda: self.hub.t)
        self.bus = self.hub.bus("test")
        self.states = []
        self.status = []
        self.bus.subscribe("string", "/zsibot_driver/state", self.states.append)
        self.bus.subscribe("string", "/zsibot_driver/status", self.status.append)
        self.command = self.bus.advertise("string", "/zsibot_driver/command")
        self.cmd_vel = self.bus.advertise("velocity", "cmd_vel")

    def walk(self, seconds, forward=0.4, sideways=0.0, turn=0.0):
        self.bus.timer(0.05, lambda: self.cmd_vel(
            rosio.Velocity(self.hub.t, forward, sideways, turn)))
        self.hub.run(seconds)

    def test_from_cmd_vel_to_the_sticks(self):
        self.hub.run(1.0)
        self.command("stand")
        self.walk(2.0, forward=0.4, turn=0.6)
        self.assertEqual(self.states, ["asking", "setting_speed", "not_standing", "ready", "moving"])
        forward, turn, sideways = self.dog.last()
        self.assertAlmostEqual(forward, 0.5)
        self.assertAlmostEqual(turn, 0.5)
        self.assertEqual(sideways, 0.0)
        self.assertIn("moving | control: sdk", self.status[-1])
        self.command("estop")
        self.hub.run(1.0)
        self.assertEqual(self.states[-1], "estop")
        self.assertEqual(self.dog.last(), (0.0, 0.0, 0.0))
        self.node.close()
        self.assertEqual(self.dog.commands()[-1], "remote_control")

    def test_an_order_it_does_not_know_is_logged_and_does_nothing(self):
        self.hub.run(1.0)
        before = list(self.dog.out)
        self.command("back_flip")
        self.assertEqual(self.dog.out, before)
        self.assertTrue(any(level == "warn" and "back_flip" in text
                            for level, text in self.hub.logs))

    def test_without_the_speeds_it_says_so_and_does_not_move(self):
        hub, dog = Hub(), Dog()
        ZsibotDriver(hub.bus("zsibot_driver"), dog=dog, clock=lambda: hub.t)
        self.assertTrue(any(level == "warn" and "will not be moved" in text
                            for level, text in hub.logs))
        bus = hub.bus("test")
        bus.advertise("string", "/zsibot_driver/command")("stand")
        send = bus.advertise("velocity", "cmd_vel")
        bus.timer(0.05, lambda: send(rosio.Velocity(hub.t, 0.4, 0.0, 0.0)))
        hub.run(3.0)
        self.assertEqual(dog.pushed(), [])

    def test_settings_and_the_profile(self):
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
            f.write("full_forward: 0.9\nmax_stick: 0.3\nsend_port: 9001\n")
        try:
            got = settings(Hub().bus("zsibot_driver", profile=f.name, max_stick=0.4,
                                     release_on_exit="false"))
        finally:
            os.unlink(f.name)
        self.assertEqual((got["full_forward"], got["max_stick"], got["send_port"]), (0.9, 0.4, 9001))
        self.assertIs(got["release_on_exit"], False)
        self.assertEqual(got["cmd_timeout"], DEFAULTS["cmd_timeout"])
        with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
            f.write("full_speed: 1.0\n")
        try:
            with self.assertRaises(ValueError) as error:
                load_profile(f.name)
        finally:
            os.unlink(f.name)
        self.assertIn("full_speed", str(error.exception))

    def test_the_settings_file_has_every_setting_with_its_default(self):
        profile = load_profile(os.path.join(HERE, "..", "config", "zsibot.yaml"))
        self.assertEqual(profile, dict(DEFAULTS, **NODE_DEFAULTS))


if __name__ == "__main__":
    unittest.main()
