#!/usr/bin/env python3
"""End-to-end test of fetching (scripts/fetch_mission.py).

Triggers the mission and checks that it reaches FINISH without a failure,
that the bottle then stands on the goal table within ~tolerance of its place,
upright, and, with ~contacts_topic set, that the robot touched nothing but
the bottle, that with its fingers only, and the bottle nothing but the
fingers and the tables.
"""

import math

import numpy as np

import mission_test
from mission_test import MissionTest
from star_nav_lite import rosio

PKG = "star_nav_bringup"
EDGE = 0.12  # m from the table's front edge to the bottle (fetch_mission.py)


class FetchSmokeTest(MissionTest):
    EXPLORER = "/fetch_mission"
    PROBLEMS = ("FAILED", "TIMEOUT")
    MISSION_TIMEOUT = 300.0

    def setUp(self):
        self.track, self.pos, self.objects = 0.0, None, {}
        super().setUp()
        self.tolerance = self.bus.param("tolerance", 0.05)
        for name in ("bottle", "goal_table"):
            self.bus.subscribe("pose", "/objects/" + name,
                               lambda pose, name=name: self.objects.__setitem__(name, pose),
                               sensor=True)

    def odom_cb(self, odom):
        pos = np.array(odom.pos[:2])
        with self.lock:
            if self.pos is not None:
                self.track += float(np.hypot(*(pos - self.pos)))
            self.pos = pos

    def test_fetch(self):
        self.wait_for_explorer()
        self.trigger("GO_TO_SOURCE")
        start = self.bus.now()
        with self.lock:
            self.track = 0.0
        self.wait_for_finish()
        took = self.bus.now() - start
        self.sleep(1.0)

        with self.lock:
            problems, contacts, track = list(self.problems), self.contacts, self.track
        bottle, table = self.objects["bottle"], self.objects["goal_table"]
        yaw = rosio.yaw_of(table.quat)
        place = np.array(table.pos) + [EDGE * math.cos(yaw), EDGE * math.sin(yaw), 0.0]
        off = float(np.hypot(*(np.array(bottle.pos) - place)[:2]))
        _, x, y, _ = bottle.quat
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))
        self.bus.log("[fetch_smoke] off=%.0fmm above=%.3fm tilt=%.1f time=%.0fs track=%.1fm "
                     "problems=%d contacts=%s" % (1000 * off, bottle.pos[2] - table.pos[2], tilt,
                                                  took, track, len(problems), contacts))
        self.assertEqual(problems, [], "the mission reported: %s" % problems)
        self.assertLess(off, self.tolerance, "the bottle is not in its place")
        self.assertLess(tilt, 5.0, "the bottle does not stand")
        self.assertGreater(bottle.pos[2], table.pos[2], "the bottle is not on the table")
        self.check_contacts(contacts)


if __name__ == "__main__":
    mission_test.run(PKG, "fetch_smoke", FetchSmokeTest)
