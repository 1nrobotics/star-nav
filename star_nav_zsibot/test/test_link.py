#!/usr/bin/env python3
"""The driver with the vendor's SDK in the loop: zsibot_link (built, with
Zhishen's library in it) talks UDP to the fake dog (fake_dog.py) on this
computer. No ROS, no robot.

    python3 -B star_nav_zsibot/test/test_link.py

It needs zsibot_link: the one the workspace built, or the file that
ZSIBOT_LINK names. Without it every test here is skipped.

What this shows is that our side and the SDK do what is meant, down to the
packets that leave for the robot. What the robot does with them, the fake
dog only guesses.
"""

import itertools
import os
import signal
import subprocess
import sys
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, PACKAGE)
sys.path.insert(0, HERE)

from fake_dog import FULL, FakeDog  # noqa: E402
from star_nav_zsibot.driver import Driver  # noqa: E402
from star_nav_zsibot.link import COMMAND, SDK, Link, find_program  # noqa: E402

try:
    PROGRAM = find_program(os.environ.get("ZSIBOT_LINK", ""))
except RuntimeError:
    PROGRAM = ""

# The speeds of the fake dog at its level "low", which the driver calls slow
SLOW = dict(full_forward=FULL["low"][0], full_sideways=FULL["low"][1], full_turn=FULL["low"][2])
_ports = itertools.count(28100, 2)

# The driver as a program of its own, to be killed
CHILD = """
import sys, time
sys.path.insert(0, sys.argv[1])
from star_nav_zsibot.driver import Driver
from star_nav_zsibot.link import Link
link = Link(sys.argv[2], "127.0.0.1", int(sys.argv[3]), int(sys.argv[4]))
driver = Driver(link, dict(full_forward=0.8, full_sideways=0.4, full_turn=1.2,
                           stand_on_start=True))
print(link._process.pid, flush=True)
while True:
    now = time.monotonic()
    driver.velocity(now, 0.3, 0.0, 0.0)
    driver.step(now)
    time.sleep(0.05)
"""


def until(condition, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.02)
    return bool(condition())


def ended(pid):
    """No such process any more (one that nobody has waited for counts)."""
    try:
        with open("/proc/%d/stat" % pid) as f:
            return f.read().rsplit(")", 1)[1].split()[0] == "Z"
    except (OSError, IndexError):
        return True


def drive(driver, seconds, velocity=None, stop=None):
    """Steps the driver as its node does; a velocity (forward, sideways,
    turn) comes with each step. Ends early on a state named in ``stop``."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        now = time.monotonic()
        if velocity is not None:
            driver.velocity(now, *velocity)
        if driver.step(now) in (stop or ()):
            break
        time.sleep(0.05)
    return driver.word


@unittest.skipUnless(PROGRAM, "zsibot_link is not built (the SDK, and Ubuntu 22.04 or later)")
class WithTheSdk(unittest.TestCase):

    def setUp(self):
        self.port = next(_ports)
        self.dog = FakeDog(port=self.port, sdk_port=self.port + 1, stand_time=0.3).start()
        self.addCleanup(self.dog.stop)
        self.link = None

    def start(self, **settings):
        self.link = Link(PROGRAM, "127.0.0.1", self.port, self.port + 1, **settings)
        self.addCleanup(self.link.close)
        return self.link

    def walking(self, **cfg):
        """The whole driver, the robot standing and walking forward."""
        link = self.start(limit=cfg.get("max_stick", 0.5))
        driver = Driver(link, dict(SLOW, stand_on_start=True, **cfg))
        word = drive(driver, 10.0, velocity=(0.2, 0.0, 0.0), stop=("moving",))
        self.assertEqual(word, "moving", list(link.said))
        self.assertTrue(until(self.dog.moving, 1.0))
        return driver

    def test_the_robots_state_arrives(self):
        link = self.start()
        self.assertTrue(until(lambda: link.state() and link.state().connected, 5.0), link.said)
        self.assertTrue(until(lambda: "FAKE-0001" in link.about and link.state().level == 2, 3.0))
        state = link.state()
        self.assertEqual((state.function, state.control, state.model, state.power), (1, 2, 0, 77))
        self.assertAlmostEqual(state.volt, 25.2, places=3)
        self.assertEqual(state.faults, 0)
        self.assertIn("mc=fake-1", link.about)
        self.dog.faults = [dict(module="motor", submodule="fl_hip", error_code=12, level="warn",
                                info="too warm")]
        self.assertTrue(until(lambda: "fl_hip 12 warn: too warm" in link.faults, 3.0), link.faults)
        self.assertEqual(link.state().faults, 1)
        self.dog.faults = []
        self.assertTrue(until(lambda: link.faults == "" and link.state().faults == 0, 3.0))
        self.assertEqual(self.dog.commands, [])  # looking asks nothing of the robot

    def test_the_driver_takes_the_control_stands_the_robot_up_and_walks_it(self):
        link = self.start(limit=0.5)
        driver = Driver(link, dict(SLOW, stand_on_start=True))
        self.assertEqual(drive(driver, 10.0, velocity=(0.2, 0.1, -0.3), stop=("moving",)), "moving")
        drive(driver, 1.0, velocity=(0.2, 0.1, -0.3))
        self.assertEqual((self.dog.function, self.dog.control_mode, self.dog.level),
                         ("sdk", "stand_up", "low"))
        # The speed that was asked for, each the right way round
        forward, sideways, turn = self.dog.velocity
        self.assertAlmostEqual(forward, 0.2, places=3)
        self.assertAlmostEqual(sideways, 0.1, places=3)
        self.assertAlmostEqual(turn, -0.3, places=3)
        state = link.state()
        self.assertAlmostEqual(state.v_body[0], 0.2, places=3)
        self.assertAlmostEqual(state.v_body[1], 0.1, places=3)
        self.assertAlmostEqual(state.gyro[2], -0.3, places=3)
        codes = [code for code, _ in self.dog.commands]
        self.assertEqual(sorted(set(codes), key=codes.index),
                         [COMMAND["sdk_control"], COMMAND["stand"], COMMAND["slow"]])
        self.assertEqual({role for _, role in self.dog.commands}, {"sdk"})
        self.assertEqual(self.dog.ignored, 0)  # no stick before it had the control
        self.assertEqual(self.dog.stunts, [])
        # The end: stopped, and the control back with the remote
        driver.close()
        self.assertTrue(until(lambda: self.dog.function == "remote" and not self.dog.moving(), 1.0))

    def test_a_driver_that_hangs_is_a_stop(self):
        self.walking()
        # Not one step more: the fake dog walks on its last sticks for ever,
        # so the stop is zsibot_link's (its --hold, 0.3 s)
        began = time.monotonic()
        self.assertTrue(until(lambda: not self.dog.moving(), 2.0))
        self.assertLess(time.monotonic() - began, 0.6)
        self.assertTrue(self.link.alive())

    def test_a_driver_that_is_killed_is_a_stop(self):
        child = subprocess.Popen(
            [sys.executable, "-B", "-c", CHILD, PACKAGE, PROGRAM, str(self.port),
             str(self.port + 1)], stdout=subprocess.PIPE, universal_newlines=True)
        self.addCleanup(child.stdout.close)
        self.addCleanup(child.wait)
        self.addCleanup(child.kill)
        link = int(child.stdout.readline())
        self.addCleanup(lambda: ended(link) or os.kill(link, signal.SIGKILL))
        self.assertTrue(until(self.dog.moving, 10.0))
        child.send_signal(signal.SIGKILL)
        began = time.monotonic()
        self.assertTrue(until(lambda: not self.dog.moving(), 2.0))
        self.assertLess(time.monotonic() - began, 0.5)
        self.assertTrue(until(lambda: ended(link), 4.0), "zsibot_link is still there")
        child.wait()

    def signalled(self, sig):
        self.walking()
        process = self.link._process
        process.send_signal(sig)
        began = time.monotonic()
        self.assertTrue(until(lambda: not self.dog.moving(), 2.0))
        self.assertLess(time.monotonic() - began, 0.5)
        self.assertEqual(process.wait(timeout=4.0), 0)

    def test_sigterm_to_zsibot_link_is_a_stop(self):
        self.signalled(signal.SIGTERM)

    def test_sigint_to_zsibot_link_is_a_stop(self):
        self.signalled(signal.SIGINT)

    def test_a_stunt_cannot_be_asked_for(self):
        link = self.start()
        self.assertTrue(until(lambda: link.state() and link.state().connected, 5.0))
        link.command("sdk_control")
        self.assertTrue(until(lambda: link.state().function == SDK, 3.0))  # commands do arrive
        for code in (0x01, 0x05, 0x0C, 0xC1, 0xC3, 0xB4, 0xB5, 0, -1, 999):
            link._write("c %d\n" % code)
        link._write("c\nc jump\n")
        self.assertTrue(until(lambda: len(link.refused) == 12, 2.0), link.refused)
        link.command("stand")
        self.assertTrue(until(lambda: self.dog.control_mode == "stand_up", 3.0))
        self.assertEqual([code for code, _ in self.dog.commands],
                         [COMMAND["sdk_control"], COMMAND["stand"]])
        self.assertEqual(self.dog.stunts, [])

    def test_no_stick_goes_out_beyond_the_limit(self):
        link = self.start(limit=0.3, hold=5.0)
        self.assertTrue(until(lambda: link.state() and link.state().connected, 5.0))
        link.command("sdk_control")
        # The SDK sends no stick before it has heard that it has the control
        self.assertTrue(until(lambda: link.state().function == SDK, 3.0))
        # The second is no line of three numbers: a stop
        for sticks in ((1.0, -1.0, 0.5), (0.2, float("nan"), -7.0), (0.1, 0.2, -0.3)):
            link.sticks(*sticks)
            time.sleep(0.2)
        self.assertEqual([tuple(round(v, 3) for v in r[1:]) for r in self.dog.remotes],
                         [(0.3, -0.3, 0.3), (0.0, 0.0, 0.0), (0.1, 0.2, -0.3)])

    def test_a_person_who_takes_the_remote_keeps_the_control(self):
        driver = self.walking()
        self.dog.take_by_remote()
        self.assertEqual(drive(driver, 3.0, velocity=(0.2, 0.0, 0.0), stop=("lost_control",)),
                         "lost_control")
        time.sleep(0.5)  # zsibot_link's own zero
        asked, sticks = len(self.dog.commands), len(self.dog.remotes)
        self.assertEqual(drive(driver, 3.0, velocity=(0.2, 0.0, 0.0)), "lost_control")
        self.assertEqual((len(self.dog.commands), len(self.dog.remotes)), (asked, sticks))
        self.assertEqual(self.dog.function, "remote")
        driver.order(time.monotonic(), "go")
        self.assertEqual(drive(driver, 5.0, velocity=(0.2, 0.0, 0.0), stop=("moving",)), "moving")

    def test_estop_reaches_the_robot_and_holds(self):
        driver = self.walking()
        driver.order(time.monotonic(), "estop")
        self.assertTrue(until(lambda: self.dog.control_mode == "emergency", 0.5))
        self.assertEqual(drive(driver, 2.0, velocity=(0.2, 0.0, 0.0)), "estop")
        self.assertFalse(self.dog.moving())
        self.assertEqual([code for code, _ in self.dog.commands].count(COMMAND["estop"]), 5)

    def test_without_the_control_the_sdk_passes_nothing_on_not_even_a_stop(self):
        # What the SDK of 2026-06-22 does, and why the driver's "estop" is no
        # stop while a person has the remote. A newer SDK that passes the
        # stop on fails here: then driver.py and the README say it wrong
        self.dog.grant = False
        link = self.start(hold=5.0)
        self.assertTrue(until(lambda: link.state() and link.state().connected, 5.0))
        for name in ("stand", "slow", "estop", "sit", "move_mode", "hold", "lock"):
            link.command(name)
            link.sticks(0.3, 0.0, 0.0)
            time.sleep(0.1)
        link.command("sdk_control")
        self.assertTrue(until(lambda: self.dog.commands, 2.0))
        time.sleep(0.3)
        self.assertEqual([code for code, _ in self.dog.commands], [COMMAND["sdk_control"]])
        self.assertEqual(self.dog.remotes, [])
        self.assertEqual(self.dog.control_mode, "stand_down")

    def test_a_robot_that_is_not_heard_any_more(self):
        driver = self.walking()
        self.dog.silent = True
        # The SDK says "not connected" after about 5 s of silence
        self.assertEqual(drive(driver, 10.0, velocity=(0.2, 0.0, 0.0), stop=("no_robot",)),
                         "no_robot")
        time.sleep(0.3)
        self.assertEqual(self.dog.sticks, (0.0, 0.0, 0.0))  # it says stop, heard or not
        self.dog.silent = False
        self.assertEqual(drive(driver, 5.0, velocity=(0.2, 0.0, 0.0), stop=("moving",)), "moving")

    def test_the_calibration_finds_the_speed_of_a_full_stick(self):
        script = os.path.join(PACKAGE, "scripts", "zsibot_calibrate.py")
        done = subprocess.run(
            [sys.executable, "-B", script, "--ip", "127.0.0.1", "--send-port", str(self.port),
             "--recv-port", str(self.port + 1), "--link", PROGRAM, "--yes", "--stand",
             "--seconds", "0.8", "--sticks", "0.2", "0.4"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True, timeout=120)
        self.assertEqual(done.returncode, 0, done.stdout)
        found = {}
        for line in done.stdout.splitlines():
            name, _, value = line.partition(":")
            if name.startswith("full_"):
                found[name] = float(value.split("#")[0])
        self.assertEqual(sorted(found), sorted(SLOW), done.stdout)
        for name, value in SLOW.items():
            self.assertAlmostEqual(found[name], value, delta=0.02 * value, msg=done.stdout)
        self.assertIn("speed_level: slow", done.stdout)
        self.assertNotIn("not in proportion", done.stdout)
        # It left the robot standing still, with the remote
        self.assertTrue(until(lambda: self.dog.function == "remote", 1.0))
        self.assertFalse(self.dog.moving())
        self.assertEqual(self.dog.stunts, [])


@unittest.skipUnless(PROGRAM, "zsibot_link is not built (the SDK, and Ubuntu 22.04 or later)")
class WithoutARobot(unittest.TestCase):

    def test_nothing_heard_is_no_robot_and_the_program_still_ends(self):
        port = next(_ports)
        link = Link(PROGRAM, "127.0.0.1", port, port + 1)
        driver = Driver(link, dict(SLOW))
        self.assertEqual(drive(driver, 2.0, velocity=(0.2, 0.0, 0.0)), "no_robot")
        began = time.monotonic()
        link.close(wait=6.0)
        # By its own deadline, not by close()'s kill
        self.assertLess(time.monotonic() - began, 4.0)
        self.assertEqual(link._process.returncode, 0)
        self.assertEqual(driver.step(time.monotonic()), "no_link")

    def test_a_program_that_is_not_zsibot_link(self):
        link = Link("/bin/echo")
        self.assertTrue(until(lambda: not link.alive(), 2.0))
        self.assertIsNone(link.state())
        link.close()
        with self.assertRaises(RuntimeError):
            find_program("/no/such/zsibot_link")


if __name__ == "__main__":
    unittest.main()
