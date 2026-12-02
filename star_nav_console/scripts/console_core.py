"""What the console does with what an operator asks (no ROS, no gRPC).

The mission, a route of waypoints and manual control each send the robot
somewhere, so only one of them holds it at a time and the last one asked
wins:

* the mission is the navigation's own (exploration_manager or
  frontier_explorer): the console starts it with /exploration/trigger and
  ends it with /exploration/finish;
* a route is the console's: it gives the planner one waypoint at a time as a
  goal and judges the arrival from the odometry, like the mission manager;
* Stop, and the end of manual control, hold the robot. A legged robot is
  stopped, then its planner gets a goal where it stands. The quadrotor's
  planner gets a goal as far ahead as the quadrotor needs to stop;
* manual control depends on the kind of robot. A legged robot is sent the
  velocity itself, in place of its planner's (cmu_turn_guard passes it on,
  as far as the way is free of obstacles, and says when it is not).
  The quadrotor flies where its planner takes it, at the height it has: the
  console gives the planner a goal ``lookahead`` seconds ahead at that
  velocity, again and again, so it still flies round obstacles, at the
  planner's speed.

The quadrotor's planner does not take every goal it gets while it hovers
(docs/QUADROTOR.md, "A goal that is not taken"): one at certain round
distances, which the console's own goals would often be (1.5 s at 1.5 m/s is
2.25 m). Every goal goes 1 mm a metre further, which leaves those distances;
and when the quadrotor has not left its place, the console sends the goal
again, a little further.

``Console.tick`` does the work that takes time, 20 times a second.
"""

import collections
import math
import threading

# The mission manager's states in which it sends no goals
IDLE_STATES = ("", "INIT", "WAIT_TRIGGER", "FINISH")

NONE, PENDING, RUNNING, DONE, FAILED, CANCELLED = range(6)  # Route.Status


class Console:
    """One robot's console. ``out`` sends what it decides:

      out.goal(x, y, z)                  a goal for the planner
      out.trigger(), out.finish()        start and end of the mission
      out.manual(forward, sideways, turn)  a legged robot's velocity

    ``clock`` gives the robot's time (simulated in simulation), which the
    route is timed by; ``wall`` this computer's, for everything that waits
    for the operator or for another node.
    """

    def __init__(self, out, clock, wall, arrive=0.3, waypoint_timeout=120.0,
                 command_timeout=0.4, lookahead=1.5, goal_period=0.5, brake_time=1.0,
                 min_goal=0.3, stop_time=0.5, answer_time=2.0):
        self.out = out
        self.clock = clock
        self.wall = wall
        self.arrive = arrive  # m: a waypoint is reached within this
        self.waypoint_timeout = waypoint_timeout  # s of the robot's time
        self.command_timeout = command_timeout  # s: manual control without a command
        self.lookahead = lookahead  # s: how far ahead the quadrotor's goal is
        self.goal_period = goal_period  # s: between two of those goals
        self.brake_time = brake_time  # s: a legged robot is stopped before it is held
        # The quadrotor's planner takes no goal nearer than 0.2 m, and flies on
        # to the old one: its goals are at least this far (m)
        self.min_goal = min_goal
        self.stop_time = stop_time  # s: the quadrotor is held this far ahead at its speed
        # s: a route's waypoint the quadrotor has not left its place for is sent again
        self.answer_time = answer_time
        self.lock = threading.RLock()

        self.robot_type = ""  # aerial, legged
        self.max_speed = 1.0
        self.max_turn = 1.0
        self.altitude = 1.0

        self.pose = None  # x, y, z, yaw
        self.track = collections.deque()  # (wall, x, y) of the last 0.3 s
        self.speed = self.climb = self.turn = 0.0
        self.odom_wall = None
        self.mission_state = ""
        self.mission_wall = None
        self.last_goal = None  # the planner's goal, whoever sent it
        self.contacts = None
        self.blocked_wall = None  # when a manual command was last stopped

        self.status = NONE
        self.waypoints = []
        self.reached = 0
        self.note = ""
        self.leg_start = None

        self.command = None  # forward, sideways, turn
        self.command_wall = None
        self.carrot_wall = None
        self.manual_z = None  # the height the quadrotor is flown at by hand
        self.sent_from = None  # where the quadrotor was when its last goal went
        self.sent_wall = None
        self.unanswered = 0  # goals in a row it has not left that place for
        self.trigger_until = None  # the mission is being started
        self.finish_until = None  # the mission is being ended
        self.signal_wall = -1e9  # last trigger or finish sent
        self.hold = False  # a goal where the robot is, once the mission is over
        self.brake_until = None  # a legged robot is sent no velocity until then

    # -- what the robot reports ------------------------------------------

    def on_odom(self, x, y, z, yaw, speed, climb, turn):
        with self.lock:
            self.pose = (x, y, z, yaw)
            self.speed, self.climb, self.turn = speed, climb, turn
            self.odom_wall = wall = self.wall()
            self.track.append((wall, x, y))
            while wall - self.track[0][0] > 0.3:
                self.track.popleft()

    def on_mission_state(self, state):
        with self.lock:
            self.mission_state = state
            self.mission_wall = self.wall()

    def on_goal(self, x, y, z):
        with self.lock:
            self.last_goal = (x, y, z)

    def on_contacts(self, count):
        with self.lock:
            self.contacts = count

    def on_blocked(self, blocked):
        """Whether an obstacle stopped the manual command just sent."""
        with self.lock:
            self.blocked_wall = self.wall() if blocked else None

    def odom_ok(self):
        return self.odom_wall is not None and self.wall() - self.odom_wall < 1.0

    def mission_heard(self):
        return self.mission_wall is not None and self.wall() - self.mission_wall < 2.0

    def mission_active(self):
        return self.mission_heard() and self.mission_state not in IDLE_STATES

    def manual(self):
        return self.command is not None

    # -- what the operator asks ------------------------------------------

    def start_mission(self):
        """(ok, note)"""
        with self.lock:
            if not self.mission_heard():
                return False, "no mission manager is running"
            if self.mission_active() and self.finish_until is None:
                return True, "the mission is running already"
            self._end_route("the mission was started")
            self._end_manual()
            self.finish_until = None
            self._free()
            self.trigger_until = self.wall() + 5.0
            return True, "mission started"

    def send_waypoints(self, points):
        """points: (x, y, z), z = 0 for the height the robot travels at. (ok, note)"""
        with self.lock:
            points = [tuple(float(v) for v in p) for p in points]
            if not points:
                return False, "no waypoints"
            if len(points) > 200:
                return False, "more than 200 waypoints"
            if not all(math.isfinite(v) for p in points for v in p):
                return False, "a waypoint is not a number"
            if not self.robot_type:
                return False, "the navigation is not running"
            if not self.odom_ok():
                return False, "no odometry"
            self._end_manual()
            self._end_mission()
            self._free()
            self.waypoints = [(x, y, z if z else self.altitude) for x, y, z in points]
            self.reached = 0
            self.note = ""
            self.status = PENDING
            return True, "%d waypoint%s" % (len(points), "" if len(points) == 1 else "s")

    def stop(self):
        with self.lock:
            self._end_route("stopped")
            self._end_manual()
            self._end_mission()
            self._hold()
            return True, "stopped"

    def teleop(self, forward, sideways, turn):
        """One command of manual control. (ok, note)"""
        with self.lock:
            if not all(math.isfinite(v) for v in (forward, sideways, turn)):
                return False, "a velocity is not a number"
            aerial = self.robot_type == "aerial"
            over = math.hypot(forward, sideways) / self.max_speed
            if over > 1.0:
                forward, sideways = forward / over, sideways / over
            turn = 0.0 if aerial else max(-self.max_turn, min(self.max_turn, turn))
            if not (forward or sideways or turn):
                # All zero, or nothing this kind of robot does
                if self.manual():
                    self._end_manual()
                    self._hold()
                return True, ""
            if not self.robot_type:
                return False, "the navigation is not running"
            if not self.odom_ok():
                return False, "no odometry"
            if not self.manual():
                self._end_route("manual control")
                self._end_mission()
                self._free()
                self.carrot_wall = None
                self.manual_z = self.pose[2]
            self.command = (forward, sideways, turn)
            self.command_wall = self.wall()
            return True, ""

    # -- the work ----------------------------------------------------------

    def tick(self):
        with self.lock:
            wall = self.wall()
            signal = wall - self.signal_wall >= 0.2  # trigger and finish: 5 times a second
            if self.trigger_until is not None:
                if self.mission_active() or wall > self.trigger_until:
                    self.trigger_until = None
                elif signal:
                    self.out.trigger()
                    self.signal_wall = wall
            ending = False
            if self.finish_until is not None:
                if not self.mission_active():
                    self.finish_until = None
                elif wall > self.finish_until:
                    self.finish_until = None
                    if self.status == PENDING:
                        self.status, self.note = FAILED, "the mission did not end"
                else:
                    ending = True
                    if signal:
                        self.out.finish()
                        self.signal_wall = wall
            self._tick_manual(wall)
            braking = self.brake_until is not None and (ending or wall < self.brake_until)
            if braking:
                self.out.manual(0.0, 0.0, 0.0)
            else:
                self.brake_until = None
            if self.hold and not ending and not braking:
                self.hold = False
                self._hold_goal()
            if not ending:
                self._tick_route()

    def _tick_manual(self, wall):
        if not self.manual():
            return
        if wall - self.command_wall > self.command_timeout:
            self._end_manual()
            self._hold()
            return
        forward, sideways, turn = self.command
        if self.robot_type != "aerial":
            self.out.manual(forward, sideways, turn)
        elif self.pose is not None:
            # Sooner when the quadrotor has not left its place for the last one
            period = self.goal_period * (0.5 if self._still() else 1.0)
            if self.carrot_wall is None or wall - self.carrot_wall >= period:
                self.carrot_wall = wall
                ahead = max(self.lookahead, self.min_goal / math.hypot(forward, sideways))
                self._goal(self.pose[0] + forward * ahead, self.pose[1] + sideways * ahead,
                           self.manual_z)

    def _tick_route(self):
        if self.status == PENDING:
            self.status = RUNNING
            self._next_goal()
        if self.status != RUNNING or self.pose is None:
            return
        target = self.waypoints[self.reached]
        d = math.hypot(self.pose[0] - target[0], self.pose[1] - target[1])
        if self.robot_type == "aerial":
            d = math.hypot(d, self.pose[2] - target[2])
        if d < self.arrive:
            self.reached += 1
            if self.reached == len(self.waypoints):
                self.status = DONE
            else:
                self._next_goal()
        elif self.clock() - self.leg_start > self.waypoint_timeout:
            self.status = FAILED
            self.note = "waypoint %d was not reached in %.0f s" % (
                self.reached + 1, self.waypoint_timeout)
            self._hold()
        elif (self.robot_type == "aerial" and self._still() and
              self.wall() - self.sent_wall > self.answer_time):
            self._goal(*target)

    def _next_goal(self):
        self.leg_start = self.clock()
        self._goal(*self.waypoints[self.reached])

    def _goal(self, x, y, z):
        """Gives the planner a goal. The quadrotor's goes 1 mm a metre
        further; one that follows a goal the quadrotor has not left its place
        for, 2 cm more, the next 4 cm, up to 10 cm."""
        if self.robot_type == "aerial" and self.pose is not None:
            here = self.pose[:3]
            self.unanswered = min(self.unanswered + 1, 5) if self._still() else 0
            self.sent_from, self.sent_wall = here, self.wall()
            d = math.dist(here, (x, y, z))
            if d > 0.0:
                k = 1.001 + 0.02 * self.unanswered / d
                x, y, z = (h + (g - h) * k for h, g in zip(here, (x, y, z)))
        self.out.goal(x, y, z)

    def _still(self):
        """Whether the quadrotor is where it was when its last goal went."""
        return (self.sent_from is not None and self.pose is not None and
                math.dist(self.pose[:3], self.sent_from) < 0.01)

    def _hold(self):
        """The robot is to stay where it is. Its planner gets a goal there; a
        legged robot is first stopped with manual commands of no velocity,
        because its planner may walk on to the old goal while it plans the
        way to the new one."""
        self.hold = True
        if self.robot_type != "aerial":
            self.brake_until = self.wall() + self.brake_time

    def _hold_goal(self):
        if self.pose is None:
            return
        x, y, z = self.pose[:3]
        if self.robot_type != "aerial":
            self._goal(x, y, z)
            return
        # Ahead on its way while it flies; when it hovers short of the
        # planner's goal, towards that goal; hovering at it, nothing. Whether
        # it flies is taken from where it was: the lightweight simulator's
        # odometry keeps the last velocity commanded while it hovers
        dx, dy = self.track[-1][1] - self.track[0][1], self.track[-1][2] - self.track[0][2]
        span = self.track[-1][0] - self.track[0][0]
        speed = math.hypot(dx, dy) / span if span > 0.0 else 0.0
        if speed < 0.1:
            if self.last_goal is None:
                return
            speed = 0.0
            dx, dy = self.last_goal[0] - x, self.last_goal[1] - y
            if math.hypot(dx, dy) < self.min_goal:
                return
        ahead = (self.min_goal + speed * self.stop_time) / math.hypot(dx, dy)
        self._goal(x + dx * ahead, y + dy * ahead, z)

    def _free(self):
        self.hold = False
        self.brake_until = None

    def _end_route(self, why):
        if self.status in (PENDING, RUNNING):
            self.status, self.note = CANCELLED, why

    def _end_manual(self):
        if self.manual():
            self.command = None
            if self.robot_type != "aerial":
                self.out.manual(0.0, 0.0, 0.0)

    def _end_mission(self):
        self.trigger_until = None
        if self.mission_active():
            self.finish_until = self.wall() + 3.0

    # -- what the operator sees ------------------------------------------------

    def state(self):
        """The fields of the interface's State, as a dict."""
        with self.lock:
            x, y, z, yaw = self.pose or (0.0, 0.0, 0.0, 0.0)
            return {
                "stamp": self.clock(),
                "odom_ok": self.odom_ok(),
                "position": (x, y, z),
                "yaw": yaw,
                "speed": self.speed,
                "climb": self.climb,
                "turn": self.turn,
                "mission_state": self.mission_state if self.mission_heard() else "",
                "mission_active": self.mission_active(),
                "route": {"status": self.status, "waypoints": list(self.waypoints),
                          "reached": self.reached, "note": self.note},
                "goal": self.last_goal,
                "manual": self.manual(),
                "blocked": (self.manual() and self.blocked_wall is not None and
                            self.wall() - self.blocked_wall < 0.5),
                "contacts": self.contacts,
            }
