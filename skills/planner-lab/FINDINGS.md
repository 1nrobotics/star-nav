# Planner lab: what the rounds have shown

Facts about the `legged` stack (Lite3 and T1, the CMU planner) that a round
of [planner-lab](SKILL.md) established, so that the next one does not start
from the belief they replaced. Each has its round in [JOURNAL.md](JOURNAL.md).
Step 8 of a round adds what the round showed, and takes out what it showed
to be wrong.

## Turns next to an obstacle

- **Lite3: the router's `robot_radius` does not set how near the robot
  stands to an obstacle when it turns.** The router moves the waypoint; the
  way there is the local planner's. With 0.40 m instead of 0.25 m the
  nearest pass in a turn moved by 0.005 m (round 1).
- **Lite3: a turn on the spot reaches 0.40 m from the robot's centre**
  (a lower leg; the body's box alone 0.36 m). Room for a turn with 0.10 m
  to spare: 0.50 m (round 1).
- **Lite3, frontier exploration: 9 of 10 passes under 0.10 m are turns on
  the spot**, 8 of 10 within 3 s of a new goal, most at a wall's end by a
  door: the frontier behind the door is seen from the doorway (round 1).
- **Lite3: CMU's check of a turn (`checkRotObstacle`) makes contacts.**
  It forbids the turn and leaves the robot beside the obstacle with no
  path: 4 of 30 runs touched with the body's box, 6 of 30 with a box for
  the measured reach, none of the base's 30 (round 2).
- **Lite3: the room a turn on the spot begins with decides it.** Of 365
  turns that began with 0.50 m or more between the robot's centre and the
  nearest obstacle, none came within 0.10 m of one; of 187 that began
  with less, 62 did, and the room was 0.18 m away at most. With a step to
  it first (`cmu_turn_guard.py`, `turn_room` 0.5, the Lite3's default):
  0 of 107 (round 3); no contact in 40 runs of houses with the corridor
  (4 in 40 without it), 65 missions and 230 explorations (round 4).
- **Lite3: what the guard leaves is the walk into the turn.** The local
  planner walks it to 0.25 m (centre) from a wall's end; 7 turns in 335
  runs began within 0.10 m of the wall, the nearest 0.052 m (round 4).
- **Lite3: going up the corridor's steps at 0.6 m/s it can end on the
  platform** (1 of 10 climbs; down the steps, 65 of 65 without). A rate a
  run hides it: frontier exploration climbs them in 1 run in 23 (round 4).
- **A generated house gives nearly the same nearest pass every run.** Runs
  of one house differ far less than houses do; half the houses have no
  close pass at all (round 1).

## The router's grid

- **Clearing what the lidar does not see opens walls.** The rule before
  round 5 cleared every cell within 3.5 m that had no obstacle point in
  the newest terrain map, seen or not. Of the 50 cells of the corridor's
  west wall 7 to 18 were left when the mission's last leg began, and its
  first route led through the wall and up the corridor's steps in 63 of
  64 runs, both robots, both ROS (round 5).
- **The terrain map has wrong obstacle points, and that clearing removed
  them by accident.** Passing the corridor's north end 3.5 to 4.5 m away,
  the map has points on the platform next to both walls as obstacles (the
  platform's height over the floor outside the wall); other maps have the
  same cells as floor (one cell: 12 maps against 294). A rule in which the
  last map with a point in a cell decides keeps them: the walkway is 1.0 m
  wide in the grid, not 1.6 m, and the Lite3's route went round the
  corridor in 20 of 20 missions. The T1's lidar, at 1.25 m, sees more of
  them than the Lite3's (round 5).
- **So a cell is decided by a count of maps, and floor counts at any
  distance.** +1 for a map with an obstacle point in the cell, -1 for one
  with floor points only, between -40 and +40, an obstacle above 0; unseen
  cells keep their count. With floor maps counted within 3.5 m only, the
  wrong points, set from farther away, stayed, and the T1 went round the
  corridor in 3 of 10 missions. With the count as it is: no route of the
  last leg through the corridor in 88 missions and the corridor walked
  through on leg 7 in every one (round 5).
- **A right route does not keep the Lite3 from the corridor's mouth.** With
  the waypoint in the strip that leads home from the leg's start, the
  Lite3 still comes round the wall's end at 0.6 m/s, arrives at the mouth
  and is turned back by the guard: the last leg takes 27 s with either
  rule. With the count it turns there with 1 to 2 cm less room (0.401
  next to 0.415 m, 44 runs each) (round 5).

## What reaches a node

- **Under ROS 2 a best-effort subscription loses most of a topic of
  megabytes.** The terrain map is 1.3 to 3.7 MB at 10 Hz; subscribed best
  effort, the router and the turn guard got about 1 map in 16 in a mission
  run one at a time, up to 9 s apart. The guard was late or silent at the
  corridor's mouth in 7 of 24 missions (2 falls on the steps, 1 contact at
  the wall's end), and the router counted maps a minute old. Subscribed
  reliable with a depth of one (the bus's `newest=True`), every map
  arrives and the numbers are ROS 1's: the guard within 0.25 s in 53 of
  53 turns at the mouth, 48 missions without a fault. Under ROS 1 the
  same code was never affected (TCP, a queue of one) (round 5).
- **A trace recorded from 2026-12-09 to 2026-12-16 marks about half of
  the commands a node changed** (`sv`, `sy`, `sw`): in those days a stamp
  written through the bus was cut off below the nanosecond, and the
  recorder pairs the planner's command with the guard's by the stamp. A
  delay to the first changed command read from such a trace (`turns.py`)
  is the true one or longer by a few commands: "within 0.25 s" holds, a
  delay just above it may have been in time; a count of changed commands
  is about half. Round 5's traces are such, under ROS 1 and ROS 2; rounds
  1 to 4 were recorded before the guard and the recorder were on the bus
  (found by a review, not by a round).
- **A fault whose rate differs between ROS 1 and ROS 2, or between
  `--jobs`, in a file both run, is a difference in what the nodes
  receive** until the messages have been counted. "One file, so it can
  only be chance" was written down in round 5 and was false.

## The robots on the house's steps

- **The T1 falls going down the corridor's steps under both ROS**, with
  either rule of the router: 7 of 84 missions in round 5 (8 of 36 before
  it, under ROS 1). The 15 of 15 without a fall under ROS 2 before the
  round were chance.
- **Generated house 5 has a step the Lite3 goes down on** in frontier
  exploration, at (-1.1, -4.3): 5 of 16 runs of that house in round 5.
