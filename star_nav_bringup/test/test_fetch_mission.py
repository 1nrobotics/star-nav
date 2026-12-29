#!/usr/bin/env python3
"""Tests of the fetch mission (scripts/fetch_mission.py) without ROS and
without a simulator:

    python3 -B star_nav_bringup/test/test_fetch_mission.py

A point that goes where it is sent stands in for the robot, its planner and
its hands. Whether the G1 can do it is fetch_smoke.test's question.
"""

import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "scripts"),
                os.path.join(HERE, "..", "..", "planner", "lite")]
import fetch_mission  # noqa: E402
from star_nav_lite import rosio  # noqa: E402
from star_nav_lite.rosio.local import Hub  # noqa: E402

SOURCE = fetch_mission.Table(3.0, 1.0, 0.7, 0.2)
GOAL = fetch_mission.Table(-2.0, 2.0, 0.8, 2.0)


class World:
    """The planner walks the robot to within 0.25 m of a goal; a hand is
    where it is told to be at once."""

    planner_works = True
    grip_works = True

    def __init__(self):
        self.hub = Hub()
        self.mission = fetch_mission.FetchMission(self.hub.bus("fetch_mission"))
        bus = self.hub.bus("world")
        self.pose = np.array([0.0, 0.0, 0.0])
        self.goal, self.manual_at, self.twist = None, -1.0, (0.0, 0.0, 0.0)
        self.tip, self.opening = np.array([0.2, -0.25, 0.6]), 0.095
        self.held = False
        self.bottle = SOURCE.point(fetch_mission.EDGE, 0.15, 0.1)
        self.states, self.goals = [], []
        self.send = {t: bus.advertise("", t) for t in (
            "odom", "hands/state", "hands/opening", "objects/bottle", "objects/source_table",
            "objects/goal_table", "/exploration/trigger", "/exploration/finish")}
        bus.subscribe("pose", "/move_base_simple/goal", self.on_goal)
        bus.subscribe("velocity", "/cmd_vel_manual", self.on_manual)
        bus.subscribe("reach", "hands/goal", self.on_reach)
        bus.subscribe("joints", "hands/grip", self.on_grip)
        bus.subscribe("string", "/exploration/state", self.on_state)
        bus.timer(0.02, self.step)

    def on_state(self, state):
        if not self.states or self.states[-1] != state:
            self.states.append(state)

    def on_goal(self, pose):
        self.goal = np.array(pose.pos[:2])
        self.goals.append(self.goal)

    def on_manual(self, velocity):
        self.manual_at = self.hub.t
        self.twist = velocity[1:]

    def on_reach(self, goal):
        before = self.tip
        if "right" in goal.poses:
            pos = np.array(goal.poses["right"][0])
            if goal.frame == "base":
                c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
                pos = np.array([self.pose[0] + c * pos[0] - s * pos[1],
                                self.pose[1] + s * pos[0] + c * pos[1], pos[2]])
            self.tip = pos
        if self.held:
            self.bottle = self.bottle + self.tip - before

    def on_grip(self, joints):
        opening = joints.positions["right"]
        reaches = np.linalg.norm((self.tip - self.bottle)[:2]) < 0.05
        self.held = opening < 0.06 and reaches and self.grip_works
        self.opening = 0.06 if self.held else min(max(opening, 0.006), 0.095)

    def step(self):
        if self.hub.t - self.manual_at < 0.5:
            f, l, turn = self.twist
            c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
            move = 0.02 * np.array([c * f - s * l, s * f + c * l, turn])
        elif self.goal is not None and self.planner_works:
            way = self.goal - self.pose[:2]
            far = np.hypot(*way)
            move = np.array([*(0.01 * way / far), 0.0]) if far > 0.25 else np.zeros(3)
        else:
            move = np.zeros(3)
        self.pose = self.pose + move
        t = self.hub.t
        if self.held:
            self.bottle[:2] += move[:2]
        self.tip[:2] += move[:2]
        self.send["odom"](rosio.Odom(t, "world", (*self.pose[:2], 0.76),
                                     rosio.quat_of(self.pose[2]), (*(move[:2] / 0.02), 0.0),
                                     (0.0, 0.0, move[2] / 0.02)))
        self.send["hands/state"](rosio.Hands(t, "world", {
            "right": (tuple(self.tip), (1.0, 0.0, 0.0, 0.0))}))
        self.send["hands/opening"](rosio.Joints(t, {"right": self.opening}))
        self.send["objects/bottle"](rosio.Pose(t, "world", tuple(self.bottle),
                                               (1.0, 0.0, 0.0, 0.0)))
        for name, table in ("source_table", SOURCE), ("goal_table", GOAL):
            self.send["objects/" + name](rosio.Pose(
                t, "world", (table.x, table.y, table.height), rosio.quat_of(table.yaw)))

    def run(self, seconds=400.0, until="FINISH"):
        self.hub.run(1.0, 0.01)
        self.send["/exploration/trigger"](None)
        end = self.hub.t + seconds
        while self.hub.t < end and until not in self.states:
            self.hub.run(0.1, 0.01)

    def failures(self):
        return [text for _, text in self.hub.logs if "FAILED" in text]


class FetchMissionTest(unittest.TestCase):

    def test_brings_the_bottle_to_the_goal_table(self):
        world = World()
        world.run()
        self.assertEqual(world.failures(), [])
        self.assertEqual(world.states, ["WAIT_TRIGGER", "GO_TO_SOURCE", "TAKE", "GO_TO_GOAL",
                                        "PUT", "FINISH"])
        place = GOAL.point(fetch_mission.EDGE, 0.0, 0.1)
        np.testing.assert_allclose(world.bottle[:2], place[:2], atol=0.005)
        self.assertFalse(world.held)

    def test_puts_a_bottle_that_moved_in_the_hand_in_its_place(self):
        world = World()
        world.run(until="PUT")
        world.bottle = world.bottle + [0.02, 0.0, -0.005]
        world.run()
        self.assertEqual(world.failures(), [])
        place = GOAL.point(fetch_mission.EDGE, 0.0, 0.1)
        np.testing.assert_allclose(world.bottle[:2], place[:2], atol=0.005)

    def test_the_planner_is_sent_to_where_the_robot_can_turn(self):
        world = World()
        world.run()
        for goal, table in zip((world.goals[0], world.goals[-1]), (SOURCE, GOAL)):
            c, s = math.cos(table.yaw), math.sin(table.yaw)
            before = -(c * (goal[0] - table.x) + s * (goal[1] - table.y))
            self.assertGreater(before, 0.7)  # m in front of the table's edge

    def test_a_grasp_beside_the_bottle_is_a_failure(self):
        world = World()
        world.grip_works = False
        world.run()
        self.assertEqual(len(world.failures()), 1)
        self.assertIn("TAKE", world.failures()[0])
        self.assertEqual(world.states[-1], "FINISH")

    def test_notices_that_the_bottle_is_lost_on_the_way(self):
        world = World()
        world.run(until="GO_TO_GOAL")
        world.held, world.opening = False, 0.006
        world.run()
        self.assertIn("lost the bottle", world.failures()[0])

    def test_a_robot_that_does_not_get_there_is_a_failure(self):
        world = World()
        world.planner_works = False
        world.run()
        self.assertIn("TIMEOUT", world.failures()[0])
        self.assertGreater(len(world.goals), 10)  # it was sent again meanwhile
        # Then the planner is to keep it where it is
        np.testing.assert_allclose(world.goals[-1], world.pose[:2], atol=0.01)

    def test_the_operator_stops_it(self):
        world = World()
        world.run(until="GO_TO_GOAL")
        world.send["/exploration/finish"](None)
        world.run(until="FINISH")
        self.assertIn("stopped", world.failures()[0])
        np.testing.assert_allclose(world.goals[-1], world.pose[:2], atol=0.01)

    def test_waits_for_the_trigger(self):
        world = World()
        world.hub.run(5.0, 0.01)
        self.assertEqual(world.states, ["WAIT_TRIGGER"])
        self.assertEqual(world.goals, [])


if __name__ == "__main__":
    unittest.main()
