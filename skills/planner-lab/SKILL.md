---
name: planner-lab
description: Find out why a robot's planning goes wrong and show that a change makes it better. Use it for a planning or control fault that shows in some runs only (a contact in a turn, a stall, a detour, a goal given up), or to try a planner parameter. It measures the fault in every run instead of counting failures, shows what the planner was doing at that moment, compares variants on the same worlds, and decides by rules fixed before the runs. Each round ends by improving this skill. For the legged robots (Lite3, T1, the CMU planner).
---

# Planner lab

A fault that shows in one run of twenty cannot be worked on by counting
failures: sixty runs say whether one change helped. This skill works on a
number that every run has and that the fault is the far end of. A contact
is a distance of zero; the distance by which the robot missed is there in
every run.

It is for the `legged` robots (Lite3 and T1, the CMU planner): the bench
runs their tests, and the parameter hook is in their launch file. Say which
robot a result is for. Nothing here runs the quadrotor (`aerial`).

Work in rounds. A round answers one question and has the eight steps
below. [JOURNAL.md](JOURNAL.md) has every round so far: read its last
entries before step 1, and write the new entry as the round goes, not at
its end.

Every command runs from the repository root and prints one line of JSON on
stdout. They need what the `legged` test steps need
([docs/TESTING.md](../../docs/TESTING.md#procedure)).

## Before a round

- `scripts/bench.py --jobs N` runs N simulators side by side. On a machine
  where that has not been checked, run the same worlds with `--jobs 1` and
  with `--jobs N` and compare `time_s`, `track_m`, `close` and `wall_s`:
  they must agree within what runs of one world differ by. JOURNAL.md has
  the check for the machines used so far.
- Nothing else may use the simulator's ports (5555, 5556 and every tenth
  above, one pair a job): no second bench, no test step, no `pytest` in
  `mujoco_sim/`.

## 1. State the fault

Write in the journal: the robot, the test and the world it shows in, the
sign it leaves in the log, and how often it has shown (`k` of `n` runs; the
table in [docs/TESTING.md](../../docs/TESTING.md#failures-that-do-not-happen-every-time)
and the robot's page have the known ones). Then the question of this round,
one sentence.

Done when someone else could tell from the entry whether a run shows the
fault.

## 2. Choose the measure

The measure is a number that every run has, that gets worse as the run
gets nearer to the fault, and that the fault is the end of. What a run of
`bench.py` gives:

| Measure | What it is | Fault it is the margin of |
|---|---|---|
| `near_min` | Smallest distance between the robot and any obstacle, m | A contact (0 or less) |
| `near_turn` | The same in a turn on the spot, or within a second of one | A contact in a turn |
| `close`, `close_turn` | Passes nearer than 0.10 m; those in a turn. Counts: most runs have 0 or 1, so they need many worlds | A contact |
| `turns`, `turn_s` | Turns on the spot, and seconds spent in them | Time lost; a turn next to an obstacle |
| `time_s`, `track_m` | Mission time and distance walked | A detour, a stall |
| `coverage`, `frontiers`, `problems` | Floor mapped; frontiers visited; frontiers given up | A frontier given up |
| `touched`, `fell`, `down`, `passed` | The fault itself (`down`: the body itself lies on something, which `fell` misses on raised ground), and the test's verdict | |

Each pass in a run's record (`near`) has the distance `d`, the time, the
robot's part, the obstacle (`what`: wall, wall end, leg, box, cylinder),
how far the robot's centre was from it (`centre`), the robot's speed `v`
and turn rate `w`, what it had been told to do (`how`: `turn` on the spot,
`walk` or `stand`), the seconds to the nearest turn on the spot (`turn_dt`)
and how old the goal was (`goal_age`, s).

If no measure fits the fault, building one is the round. The two
instruments so far: the simulator's `--near M`
(`mujoco_sim/star_nav_mujoco/clearance.py`) and the trace
(`star_nav_bringup/scripts/trace_recorder.py`, started by `STAR_NAV_TRACE`).
A node that changes the velocity command keeps the message's stamp: the
trace then has what the planner asked and what was sent, and the measures
read what it asked, the same for every variant.

Done when the journal names the measure and says why the fault is its end.

## 3. Measure the code as it is

```bash
skills/planner-lab/scripts/bench.py --name base --seeds 1-10 --no-terrain --jobs 4
```

| Option | |
|---|---|
| `--name` | The bench's folder under `/tmp/star_nav_tests/lab/` (`STAR_NAV_TEST_LOG_DIR`). The same name again goes on where it stopped |
| `--test frontier` | Frontier exploration (default). `--test mission`: the waypoint mission, in the fixed house only |
| `--world rooms` | Generated houses, `--seeds 1-10` (default; [room-worlds](../room-worlds/SKILL.md)). `--world house`: the fixed house of the test steps |
| `--no-terrain`, `--clutter C` | Options of the generated houses. Without the corridor the falls on its steps stay out of a round that is not about them |
| `--repeat N` | Runs of each world |
| `--robot t1` | The T1 instead of the Lite3 |
| `--near M` | Log the passes nearer than this (0.3 m) |
| `--drop N` | Stop running a variant once N more of its runs than of the first variant's failed or touched |

Then check the measure against the fault: in the runs that show the fault
the measure must be at its end, and the other runs must spread over a
range (a measure that is the same in every run measures nothing).

Then name the worlds that show the measure:

```bash
skills/planner-lab/scripts/passes.py /tmp/star_nav_tests/lab/base
```

Its last two lines have each world's nearest passes and the worlds with no
close pass (`quiet`). A quiet world is the same with every variant: it
tells the cost of a change, not its effect. The variants of step 6 run on
the worlds that show the measure, with `--repeat`, and on a few quiet ones.

Done when the journal has the base's numbers, the check, and the worlds.

## 4. See what the planner did

Numbers say how often; a drawing says why. For the runs at the bad end:

```bash
skills/planner-lab/scripts/show.py RUN --png /tmp/run.png             # the whole run
skills/planner-lab/scripts/show.py RUN --png /tmp/pass.png --pass 1   # round the nearest pass
```

`RUN` is the run's `folder` in its record. Look at the drawing (it is a
picture: open it). The JSON lists the passes with `how` and `goal_age`.
Then count over all runs, not only the worst one: `passes.py` splits the
close passes by phase (turn, walk, stand), obstacle, part and goal age.
`turns.py` takes every turn on the spot, close or not: the room it began
with (the robot's centre to the nearest obstacle), how near it came, and
how far away the room was. With `--list` it names the turns that came
close (and how long after the turn began: 0 is a robot that arrived that
near) and the places where turns had too little room.

Write the mechanism as a chain of events with times, each link something a
log line, a trace record or the drawing shows. A link that nothing shows is
a guess: mark it as one.

Done when the journal has the chain and the share of the bad passes it
explains.

## 5. Predict

Before any run of a change, write in the journal: the change, the number
the measure will move to if the mechanism is right, and what would show it
wrong. "Fewer contacts" is not a prediction; "`close_turn` from 1.2 to
under 0.3 a run, `time_s` within 5 %" is.

Write the costs too: what the change could make worse (time, distance,
coverage, a place the robot no longer gets through), and how that would
show.

Then test the prediction on the runs there already are. A change acts
through some quantity (the room a turn has, the age of a goal): look at
that quantity in the base's bad passes. If most of them already have what
the change would give, the change cannot move them, and no run is needed
to know it. And look at it in the good ones: a quantity that the good and
the bad passes share decides nothing. For a turn, `turns.py DIR` has it.

## 6. Make the change a variant

A variant is a set of ROS parameters on top of the launch files' own:

```bash
skills/planner-lab/scripts/bench.py --name scale --seeds 1-10 --no-terrain --jobs 4 \
    --variant base='{}' --variant scale='{localPlanner: {minPathScale: 0.8}}'
```

- A parameter that exists: nothing to write. `launch/planners/cmu.xml` and
  `exploration_ground.launch` list them by node.
- New behaviour: write it behind a new parameter whose default keeps the
  old behaviour, so that `base='{}'` is still the code before the change
  and both run from one build.
- `planner/cmu` is CMU's code and is not edited. Change what goes into it
  or what comes out of it (the waypoint router, the terrain map, the
  velocity command).

- More than one parameter: write the variant in a file and give
  `--variant name=@file.yaml`. The shell splits `{a: 1, b: 2}` at the
  comma when it is not quoted.

The variants take turns world by world. Never compare a variant with a
base that ran at another time, on another build or with another `--jobs`.
`compare.py` takes several benches: the worlds that show the measure in
one, the quiet ones in another.

## 7. Decide

```bash
skills/planner-lab/scripts/compare.py /tmp/star_nav_tests/lab/scale
```

The table on stderr has each variant's means, the runs that failed or
touched with the test's reason, and, against the base, in how many worlds
each measure got better or worse. Read the failed runs first
(`show.py RUN --pass 1 --rows` prints what the robot was told second by
second): a variant whose runs fail walks less and so has fewer close
passes. The rules, fixed before the runs:

1. **The measure moved**: better than the base in most worlds, sign test
   `p` under 0.05. With fewer than 6 worlds that differ, no `p` is under
   0.05: add worlds or runs.
2. **The prediction held**: the number of step 5, not only its direction,
   and the quantity the change acts through moved in the variant's runs
   (`turns.py`). A change that helps for another reason than the one
   predicted is not understood yet: go back to step 4.
3. **Nothing else got worse**: `time_s`, `track_m`, `coverage`, `passed`,
   `fell`, each within what the base's own runs differ by.
4. **The fault itself**: the measure is not the fault. A fault seen in `k`
   of `n` runs is fixed when `3 n / k` runs of the scenario where it was
   seen show none (`fix_needs` in the JSON;
   [docs/TESTING.md](../../docs/TESTING.md#failures-that-do-not-happen-every-time)).
   Run them with the change as the default, in the tests that showed it;
   where a base is needed, it is the variant that turns the change off
   (`compare.py --base`). Count the runs that were at the fault's place
   (`turns.py --list`): only those are runs of the scenario.
5. **The whole test script** passes: `./scripts/run_local_tests.sh`.

A variant that fails rule 1 or 2 is a result too: record it, with its
numbers, where the next person would otherwise try it again.

## 8. Record, then improve this skill

Record on the robot's page ([docs/QUADRUPED.md](../../docs/QUADRUPED.md),
[docs/HUMANOID.md](../../docs/HUMANOID.md)): what was measured, with the
command, and what was tried and did not work. A fault that is fixed leaves
the table in docs/TESTING.md by rule 4 only.

Then the skill ([RSI.md](RSI.md): why, and what would make this step run
by itself). The round is not done until this file, a script or an
instrument is better than when the round began. Answer from what happened
in the round, not from what might:

1. What did I do by hand that a script should do?
2. Which step was wrong, missing or in the wrong place?
3. Which number or picture did I want and not have?
4. What did I believe at the start that the runs showed to be false?
5. What in this file did the round not use?

Rules for the changes:

- Each change names the event of the round that caused it, in the round's
  entry in JOURNAL.md ("Skill"). No event, no change.
- A script before a paragraph: what a script does, nobody has to remember.
- A rule of step 7 does not change in a round whose verdict it would
  change. It changes for the next round.
- A step that three rounds did not use is removed or merged. This file
  stays under 300 lines.
- A change to a script is tried on the round's own data (`compare.py` and
  `show.py` run again in seconds) before it is committed.
- The skill measures and reports; it does not loosen a check
  ([skills/README.md](../README.md)).

## What the rounds have shown

Facts about the stack that a round established, so that the next one does
not start from the belief they replaced. Each has its round in JOURNAL.md.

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

## Limits

- `legged` only: the parameter hook and the trace are in
  `exploration_ground.launch`.
- The distance is between collision geoms; a mesh counts as its convex
  hull.
- The sign test counts worlds, not runs: `--repeat` makes each world's
  mean steadier, not the test stronger.
- One machine's timing: the simulator runs in real time, and a result may
  depend on how fast the planner's nodes run beside it.
