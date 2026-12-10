# Journal of the planner lab

One entry a round, newest last. An entry has the question, the prediction
written before the runs, the runs (the command, so that they can be made
again), the result, the verdict by the rules of
[SKILL.md](SKILL.md#7-decide), and under "Skill" what the round showed the
skill to lack and what was changed in it.

Bench folders are under `/tmp/star_nav_tests/lab/` (or
`$STAR_NAV_TEST_LOG_DIR/lab/`) and are not kept; the numbers that matter
are copied here.

## Round 0 — 2026-11-30 — the instruments

**Robot**: Lite3 (`legged`, the CMU planner).

**Fault**: a turn next to an obstacle touches it
([docs/QUADRUPED.md](../../docs/QUADRUPED.md#limitations)). Seen as a
contact in 1 of 21 runs of `lite3`, 1 of 76 runs of `frontier`, and 3 of 36
runs of frontier exploration in generated houses 1 to 10.

**Question**: can the fault be measured in a run that passes?

**Why it had to be asked**: two fixes were tried on 2026-11-28 by counting
contacts. One needed 228 runs to judge and was dropped for a fault seen in
one of them. At 1 contact in 12 to 76 runs, no change can be compared with
another.

**Built**:

- `--near M` of the simulator: for each obstacle the robot comes within
  `M` of, one line when it leaves with the smallest distance between their
  collision geoms, the robot's part, the place, the speed and the turn
  rate. 1105 pairs of geoms (the Lite3 in house 2) take 0.65 ms; at 50
  measurements a second that is 3 % of real time.
- `STAR_NAV_PARAMS`: ROS parameters from the environment, set last in
  `exploration_ground.launch`, so that a variant needs no launch argument
  passed down through three files.
- `STAR_NAV_TRACE`: a recorder of the pose, the velocity command, the
  goals, the router's waypoint and route (`trace_recorder.py`).
- `bench.py`, `compare.py`, `show.py`.

**Result**: yes. The first run with `--near 0.3` (house 2 without the
corridor) passed with 0 contacts and had three passes under 0.15 m: 0.064 m
(a lower leg and the bed), 0.088 m (a lower leg and a wall), 0.141 m (the
torso and a wall's end). The second run of the same house passed with
0.005 m between a lower leg and the bed's corner.

**Skill**: version 0 written from this round.

## Round 1 — 2026-11-30 — where the close passes come from, and the planner's size

**Robot**: Lite3 (`legged`). **Fault**: as round 0.

**Question**: what is the robot doing when it comes within 0.10 m of an
obstacle, and does it stop when the planner takes the robot for as large
as the circle it turns in?

**Measure**: `close` and `close_turn` (passes under 0.10 m in a run, and
those during a turn on the spot) and `near_min`. A contact is a pass of
0 m.

**Machine check** (20 cores): houses 1 to 10 without the corridor, 10 runs
with `--jobs 1` and 20 with `--jobs 5`.

| | `near_min` | `close` | `close_turn` | `time_s` | `track_m` | wall / simulated time |
|---|---|---|---|---|---|---|
| `--jobs 1` | 0.081 | 0.80 | 0.50 | 54.8 | 22.9 | 1.2 |
| `--jobs 5` | 0.091 | 0.65 | 0.50 | 55.3 | 22.7 | 1.2 |

Five at a time measure the same as one at a time.

**The code as it is** (those 30 runs, `bench.py --name j1 --seeds 1-10
--no-terrain`, and `--name j5 --jobs 5 --repeat 2`): 30 passed, 0 contacts,
0 falls. 21 passes under 0.10 m, 12 under 0.05 m, the nearest 0.001 m.
A house gives nearly the same number every time (house 4: 0.037, 0.012,
0.022 m; house 3: 0.167, 0.170, 0.160 m): runs of one house differ far less
than houses do.

Check of the measure: none of the 30 runs showed the fault, so the runs
cannot say that a contact is where `near_min` ends. What speaks for it: the
nearest pass (0.001 m, 0.034 m, 0.055 m in the three runs of house 2) is at
the bed's corner where the contact of 2026-11-30 was
([docs/QUADRUPED.md](../../docs/QUADRUPED.md#limitations)).

**Mechanism** (`show.py --pass 1` on house 2, and the count over all 21
passes under 0.10 m):

1. The Lite3 walks at 0.6 m/s to a frontier. Its centre is 0.3 to 0.4 m
   from a door's jamb or a piece of furniture (trace: `pose`).
2. The frontier is seen and the explorer sends the next goal (trace:
   `goal`), which lies at the robot's side or behind it.
3. The path follower stops the walk and turns the robot on the spot
   (trace: `cv` 0, `cw` 0.7), 1 to 2 s after the goal came.
4. The turn takes a circle of 0.36 m round the centre and the legs more: a
   lower leg passes the obstacle (log: `Near at ... SHANK`).

19 of the 21 passes are this: 15 during the turn, 4 in the half second
before or after it (`how` says `walk`, the speed is under 0.2 m/s and the
goal 1.4 to 2.2 s old). 15 of the 21 are at a wall's end: a frontier
behind a door is seen from the doorway, so the goal changes there. The
other 2 of the 21 are a hind thigh passing a wall's end at 0.55 m/s with a
goal 17 to 20 s old: the route round the corner, not a turn on the spot.

Not shown by anything: why the robot's centre is 0.3 m from the obstacle
at link 1. The router keeps its route 0.25 m clear (`robot_radius`) and
checks its straight line to the waypoint against that only; the local
planner's paths go down to 0.5 of their scale, 0.225 m clear
(`minPathScale`). Which of the two lets the robot that near is this
round's test.

**Prediction** (written before the runs):

| Variant | Parameters | If the mechanism is right |
|---|---|---|
| `r40` | `cmu_waypoint_router: {robot_radius: 0.40}` | `close_turn` from 0.5 to under 0.15 a run; `near_min` from 0.09 to over 0.13 m; `time_s` within 5 % |
| `s75` | `localPlanner: {minPathScale: 0.75}` (CMU's own default; 0.34 m clear) | the 2 passes at walking speed go; `close_turn` falls less than with `r40`, because the route still passes at 0.25 m |
| `r40s75` | both | the least of the three |

Wrong if `close_turn` stays over 0.3 with `r40s75`: then the place of the
turn does not follow from either size. Costs to look for: longer ways
(`track_m`, `time_s`), goals the router finds no route to (its `route`
empty: a frontier nearer than 0.40 m to an obstacle; the explorer keeps
its goals 0.40 m clear), frontiers given up, lower coverage.

**Runs**: houses 1 to 20 without the corridor, each variant once, the four
taking turns house by house (80 runs, 27 minutes).

```bash
skills/planner-lab/scripts/bench.py --name r1 --seeds 1-20 --no-terrain --jobs 5 \
    --variant base='{}' --variant r40='{cmu_waypoint_router: {robot_radius: 0.40}}' \
    --variant s75='{localPlanner: {minPathScale: 0.75}}' \
    --variant r40s75='{cmu_waypoint_router: {robot_radius: 0.40}, localPlanner: {minPathScale: 0.75}}'
```

**Result**:

| Variant | Passed | Contacts | `near_min` | `close` | `close_turn` | `time_s` | `near_min` against the base: better, worse (p) |
|---|---|---|---|---|---|---|---|
| `base` | 20 | 0 | 0.123 | 0.40 | 0.30 | 47.0 | |
| `r40` | 20 | 0 | 0.156 | 0.25 | 0.25 | 46.6 | 17, 3 (0.003) |
| `s75` | 20 | 0 | 0.134 | 0.30 | 0.20 | 48.9 | 12, 8 (0.50) |
| `r40s75` | 19 | 1 | 0.158 | 0.25 | 0.20 | 44.9 | 15, 5 (0.04) |

`close` and `close_turn` differ from the base in 3 to 5 of the 20 houses;
no `p` is under 0.25.

**Verdict**:

- `r40`: rule 1 holds for `near_min` only. Rule 2 fails: `close_turn` was
  to go under 0.15 and is 0.25. Not understood, not taken.
- `s75`: no measure moved. No.
- `r40s75`: a contact in house 2 (a thigh and a wall's end, in a turn on
  the spot 2.9 s after a new goal, the robot's centre 0.28 m from the
  wall's end). No.

The mechanism's links 2 to 4 stand: the passes that are left are the same
turns. Link 1's guess was wrong: the router's radius does not set where
the robot's centre is when the goal changes. In the close turns the centre
was 0.30 to 0.52 m from the obstacle with the base and 0.35 to 0.52 m with
`r40` (median 0.43 and 0.44 m). The router gives a waypoint up to 3 m
ahead; the way there is the local planner's, and the router's radius only
moves the waypoint.

Measured on the way: in a turn on the spot the Lite3 reaches up to 0.40 m
from its centre (a lower leg; the box of its body alone is 0.36 m). A turn
with 0.10 m to spare needs the centre 0.50 m from everything.

**Skill** (what the round showed it to lack):

1. I counted the passes by phase, obstacle, part and goal age with a
   snippet, twice. Now `passes.py`, tried on the 30 runs of the machine
   check: 19 of 21 in turns, as counted by hand.
2. `how` called 4 of the 21 passes `walk` that were the half second before
   or after a turn. Each pass now has `turn_dt` (seconds to the nearest
   turn on the spot), and `lab.phase` counts a pass within 1 s of a turn as
   that turn's.
3. I worked out by hand, from three passes, how far the robot's centre was
   from the obstacle. Each pass now has `centre`, and `passes.py` prints
   the room the turns had and the room they took. This is the number that
   refuted the prediction, and it was in the base's runs before any
   variant ran: half the close turns already had more than the 0.40 m that
   `r40` asks for. Step 5 now says to look, in the base's bad passes, at
   the quantity the change acts through, before running anything.
4. 13 of the 20 houses had no pass under 0.10 m with the base, and the
   counts `close` and `close_turn` differed from the base in 3 to 5
   houses: no verdict possible. Step 3 now ends by naming the worlds that
   show the measure (`passes.py` lists the others as `quiet`), and step 6
   runs the variants on those with `--repeat`, and on some quiet ones for
   the costs.
5. `near_min` moved with `r40` (p 0.003) and the turns did not: it mixes
   the passes while walking with those in turns. `compare.py` now has
   `near_turn`, the nearest pass in a turn. On this round's runs: `r40`
   +0.005 m, better in 9 houses and worse in 5 (p 0.42). That is the
   round's result in one line, and it was found after the runs; it does
   not change the verdict.
6. `show.py --pass` wrote a picture with a blank page under the drawing
   (labels outside the frame counted for its size). Fixed.
7. `compare.py` now shows `problems` (frontiers given up), the cost round
   2 looks for.

## Round 2 — 2026-11-30 — the local planner's own check of a turn

**Robot**: Lite3 (`legged`). **Fault**: as round 0.

**Question**: does the turn keep clear when the local planner checks, as
CMU's code can (`checkRotObstacle`), that the robot has room to turn, with
the room the Lite3 was measured to take?

**Measure**: `near_turn` and `close_turn`, on the houses that show them.
From the 50 runs of the base so far, houses 1, 2, 4, 6, 7 and 8 have a turn
under 0.10 m in 21 of their 24 runs (`near_turn` 0.047 m, `close_turn`
1.04 a run); houses 11 and 16 are at the limit (0.097 and 0.106 m, one run
each). Houses 3, 5, 9, 10, 12 and 13 have none: they are run for the costs.

**Mechanism**: as round 1, links 2 to 4. The check under test acts on
link 3: with it the local planner drops the paths whose direction the
robot cannot turn to because an obstacle is inside the circle of its box
(`vehicleLength`, `vehicleWidth`). Tried on 2026-11-28 with the box of the
body (0.61 by 0.39 m: a circle of 0.36 m) and judged by contacts: "no
better", and one stop without a path.

Checked on the base's data before running (round 1's lesson): of the 44
turn passes under 0.15 m, the centre was nearer than 0.36 m to the
obstacle in 10 and nearer than 0.50 m in 36. A circle of 0.36 m can act on
10 of 44; one of 0.50 m on 36.

**Prediction** (written before the runs):

| Variant | Parameters | If the mechanism is right |
|---|---|---|
| `rot36` | `localPlanner: {checkRotObstacle: true}` | `close_turn` falls by a quarter at most (1.04 to 0.8 a run or more) |
| `rot50` | the same and `vehicleLength: 0.84, vehicleWidth: 0.54` (a circle of 0.50 m, the same shape) | `close_turn` under 0.25 a run in houses 1, 2, 4, 6, 7, 8; `near_turn` there from 0.047 to over 0.10 m, better in all six |

Wrong if `close_turn` with `rot50` stays over 0.5: then the robot turns
although the check forbids it (the path follower turns towards a path the
planner already gave), or the check does not see the obstacle.

Costs to look for: the robot standing with no path (the explorer gives a
frontier up after 6 s: `problems`, `frontiers`, `coverage`), `time_s` more
than 10 % up, a run that does not end. An obstacle at the robot's side
nearer than 0.27 m is inside the larger box and is not checked.

**Runs**: houses 1, 2, 4, 6, 7, 8, 11 and 16 three times each, then houses
3, 5, 9, 10, 12 and 13 once, the three variants in turn (90 runs):

```bash
skills/planner-lab/scripts/bench.py --name r2 --seeds 1,2,4,6,7,8,11,16 --repeat 3 \
    --no-terrain --jobs 5 --variant base='{}' \
    --variant rot36=@rot36.yaml --variant rot50=@rot50.yaml
skills/planner-lab/scripts/bench.py --name r2q --seeds 3,5,9,10,12,13 \
    --no-terrain --jobs 5 --variant base='{}' \
    --variant rot36=@rot36.yaml --variant rot50=@rot50.yaml
skills/planner-lab/scripts/compare.py /tmp/star_nav_tests/lab/r2 /tmp/star_nav_tests/lab/r2q
```

**Result**:

| | `base` | `rot36` | `rot50` |
|---|---|---|---|
| Runs passed, of 30 | 30 | 26 | 16 |
| Runs with a contact | 0 | 4 | 6 |
| Houses 1, 2, 4, 6, 7, 8 (18 runs): `close_turn` a run | 0.78 | 0.78 | 0.56 |
| The same: `near_turn`, m | 0.071 | 0.056 | 0.103 |
| The same: `time_s` | 54.2 | 66.8 | 56.3 |
| The same: frontiers given up a run (`problems`) | 0 | 1.83 | 1.67 |
| Houses 11, 16 (6 runs): passed | 6 | 6 | 1 |
| Quiet houses (6 runs): passed | 6 | 6 | 4 |

No measure differs from the base's with `p` under 0.05, in either
direction (8 worlds). What differs is the fault itself and the test's
verdict.

**Verdict**: both fail, and not by rule 1: they make the fault.

- `rot50`: the prediction (`close_turn` under 0.25) fails at 0.56, and 14
  of 30 runs do not pass: "did not get home" in houses 3, 8, 10, 11 and 16
  (every run of 8 and 16), frontiers given up in houses 2, 4 and 10.
- `rot36`: `close_turn` as the base's, as predicted, and house 1 fails in
  3 runs of 3 at one box, (0.27, -1.61), with a contact each time.
- The ten contacts have one form: the robot stays within 0.3 m of the
  obstacle for 9 to 107 s and touches it with a leg or a foot at 0.02 to
  0.08 m/s, its centre 0.19 to 0.38 m away. In the one read second by
  second (`rot50`, house 16, `show.py --pass 1 --rows`) it is told to
  turn one way, then the other, then to walk 0.2 m, and again. With the
  check the local planner has no path it allows from where the robot
  stands (a guess: nothing logs which paths the check dropped), and the
  robot stays beside the obstacle until the explorer gives the frontier
  up. The check forbids a turn; it does not move the robot to where it
  can turn.

What the turn needs is room at the place where it starts. Nothing tried so
far gives it that: the router's radius moves the waypoint (round 1), the
local planner's check forbids the turn (this round).

**Skill**:

1. `compare.py` lists, under each variant, the runs that failed or
   touched, with the test's reason. Event: the table of means showed
   `rot50`'s `near_turn` as better than the base's (0.103 against 0.071)
   while 14 of its 30 runs had failed; I found the failures with a script
   written on the spot.
2. `show.py --rows`: the trace round a pass as a table (pose, speed,
   command, goals, states). Event: the drawing of a contact showed where;
   to see that the robot was told to turn to and fro I printed the trace
   by hand.
3. `bench.py --drop N`: a variant stops running once N more of its runs
   than of the base's have failed or touched. Event: `rot50` had failed 7
   of its first 15 runs, and 15 more were run to learn nothing new (a
   sixth of the bench).
4. SKILL.md, step 6: a variant of more than one parameter goes in a file,
   `--variant name=@file.yaml`. Event: the bench did not start, the shell
   had split `{a: 1, b: 2}` at the comma.
5. SKILL.md, step 7: read the failed runs before the measures. A variant
   whose runs fail has fewer close passes because it walks less.
6. "What the rounds have shown" has the result.

## Round 3 — 2026-11-30 — a step away before the turn

**Robot**: Lite3 (`legged`). **Fault**: as round 0.

**Question**: does the turn keep clear when the robot first steps to where
it has room?

**Measure**: `near_turn` and `close_turn`, on the houses of round 2. And
the quantity the change acts through, which no script gave: the room a
turn begins with (the distance from the robot's centre to the nearest
obstacle). `turns.py` is new for it.

**Checked on the runs there are** (the base's 80 runs of rounds 1 and 2,
`turns.py j1 j5 r1 r2 r2q --variant base`):

| The turn began with | Turns | Came within 0.10 m | Nearest, m |
|---|---|---|---|
| under 0.40 m of room | 18 | 11 | 0.001 |
| 0.40 to 0.50 m | 117 | 32 | 0.012 |
| over 0.50 m | 268 | 0 | 0.107 |

The room at the start decides it: no turn of 268 that began with 0.50 m
came within 0.10 m. For each of the 135 that began with less, the room was
a step away: 0.06 m (median), 0.18 m at most, going where the room grows.
The close pass comes 1.3 s (median; 0.3 s the earliest) after the turn
begins.

Also checked, and dropped without a run: the path follower's `dirDiffThre`
(0.2 rad; the robot walks while it turns when the path's direction is
within it). Of the 43 turns with a close pass, 12 were of less than
0.6 rad; the other 31 would stay turns on the spot at 0.6.

**Change**: `cmu_turn_guard.py`, a node between the path follower and the
robot (`planner/cmu` is not touched). While the planner asks for a turn on
the spot and a point of the terrain map is nearer than `turn_room` to the
robot's centre, it sends a velocity towards where the room is larger
(forward and sideways, up to 0.3 m/s) and holds the turn rate back: none
at `reach` (0.40 m) of room or less, all of it at `turn_room`. No step
that gives more room, or 3 s gone: the turn as asked. `turn_room` 0 (the
default): every command passes unchanged, and that is `base`.

The trace now has what the planner asked (`cv`, `cw`, as before) and, where
the guard changed it, what was sent (`sv`, `sy`, `sw`): `how` and
`near_turn` are read from what the planner asked, the same for every
variant.

**Prediction** (written before the bench; one run each of `base` and
`guard50` in house 2 had been made to see that the node runs):

| Variant | Parameters | If the mechanism is right |
|---|---|---|
| `guard50` | `cmu_turn_guard: {turn_room: 0.5}` | Houses 1, 2, 4, 6, 7, 8: `close_turn` from 0.8 to 1.0 a run to under 0.2; `near_turn` from 0.05 to 0.07 m to over 0.10 m, better in all six. Of the turns that begin with less than 0.50 m, under 1 in 20 comes within 0.10 m (base: 1 in 3). `time_s` within 5 % |
| `guard50n` | the same and `reach: 0.0` (the turn does not wait) | Between `base` and `guard50`: the pass comes 1.3 s into the turn and the step takes 0.3 to 0.6 s, so some turns get there first |

Wrong if `close_turn` with `guard50` stays over 0.4: then the robot does
not step as told while it turns (the trace's `sy` against where it went),
or the terrain map does not have the obstacle (the guard's log line gives
the room it saw; `turns.py` the room there was).

Costs to look for: `time_s` (a wait of up to 3 s a turn); the robot off
its path after the step (`problems`, `passed`); a step towards something
the terrain map does not hold (lower than 0.15 m). The houses here have no
corridor: the steps are for rule 4.

**Runs**: as round 2, the three variants in turn (90 runs):

```bash
skills/planner-lab/scripts/bench.py --name r3 --seeds 1,2,4,6,7,8,11,16 --repeat 3 \
    --no-terrain --jobs 5 --drop 4 --variant base='{}' \
    --variant guard50='{cmu_turn_guard: {turn_room: 0.5}}' --variant guard50n=@guard50n.yaml
skills/planner-lab/scripts/bench.py --name r3q --seeds 3,5,9,10,12,13 \
    --no-terrain --jobs 5 --drop 3 --variant base='{}' \
    --variant guard50='{cmu_turn_guard: {turn_room: 0.5}}' --variant guard50n=@guard50n.yaml
skills/planner-lab/scripts/compare.py /tmp/star_nav_tests/lab/r3
skills/planner-lab/scripts/turns.py /tmp/star_nav_tests/lab/r3 /tmp/star_nav_tests/lab/r3q
```

(`base` was the code with `turn_room` 0, the default when these ran.)

**Result**:

| | `base` | `guard50` | `guard50n` |
|---|---|---|---|
| Runs passed, of 30 | 30 | 30 | 30 |
| Runs with a contact | 0 | 0 | 0 |
| Houses 1, 2, 4, 6, 7, 8 (18 runs): `close_turn` a run | 0.89 | 0.00 | 0.00 |
| The same: `near_turn`, m | 0.058 | 0.144 | 0.142 |
| The same: the nearest pass of all 18 runs, m | 0.017 | 0.092 | 0.110 |
| The same: `time_s` | 52.8 | 52.6 | 54.0 |
| Houses 11, 16 (6 runs): `close_turn`; `near_turn`, m | 0.67; 0.115 | 0; 0.158 | 0; 0.161 |
| Quiet houses (6 runs): `near_turn`, m; `time_s` | 0.225; 48.7 | 0.199; 49.5 | 0.190; 47.8 |
| Turns that began with less than 0.50 m of room | 52 | 56 | 51 |
| Of those, came within 0.10 m of an obstacle | 19 | 0 | 0 |
| The room at their end, m (median) | 0.47 | 0.51 | 0.52 |
| Turns that began with 0.50 m or more; came within 0.10 m | 97; 0 | 92; 0 | 92; 0 |

Against the base, over the 8 houses that show the measure: `near_turn`
+0.075 m with either variant, better in 8 of 8 (`p` = 0.008);
`close_turn` better in 7, worse in none (`p` = 0.016); `time_s` -0.3 s
(`guard50`, better in 3, worse in 2) and +0.8 s (`guard50n`, better in 2,
worse in 6, `p` = 0.29); `coverage`, `problems`, `passed` the same. Over
the 6 quiet houses nothing differs (`near_turn` better in 2, worse in 4,
`p` = 0.69; all of it over 0.15 m).

The one pass under 0.10 m left with a guard: 0.092 m from a wall's end,
walking through a door at 0.41 m/s (`guard50`, house 2). Not a turn.

**Verdict**:

- `guard50` passes rules 1 to 3. Rule 1: `near_turn` better in 8 of 8.
  Rule 2: every number of the prediction held (`close_turn` 0.00 for under
  0.2; `near_turn` 0.144 m for over 0.10 m, better in each of the six; 0
  of 56 short turns within 0.10 m for under 1 in 20; `time_s` 0.4 % off).
  Rule 3: nothing got worse. The guard changed the command in 61 turns of
  148; 56 began with less than 0.50 m and ended with 0.51 m (median).
- `guard50n`: the prediction was wrong. It is not between the two: it does
  as well as `guard50`. The step is done before the corners come round
  (the pass came 1.3 s into a turn; a step of 0.06 m at 0.1 to 0.3 m/s
  takes less). The wait
  buys nothing that these runs can show; it is kept in the default because
  the turns that begin under 0.40 m are few here (6) and it cost no time.
- With the base's 110 runs of rounds 1 to 3: 365 turns began with 0.50 m
  or more and none came within 0.10 m; 187 began with less and 62 did.
- Rules 4 and 5 are the next entry: the guard as the Lite3's default
  (`turn_room` 0.5 in `exploration_lite3.launch`), with the corridor.

**Skill**:

1. `turns.py`: every turn on the spot by the room it began with, how near
   it came and the room at its end; for the short ones, the step to where
   there is room. With `lab.room` and `lab.step_to_room`. Event: step 5
   says to look at the quantity the change acts through in the base's
   runs; no script gave the room of a turn, and I computed the table of
   403 turns by hand. The same table from the variants' runs is the check
   of rule 2.
2. `turns.py` gives a pass to one turn, the nearest in time. Event: the
   base's table showed one close pass among the turns with room; it was
   the pass of the turn before, 0.8 s earlier, counted for both.
3. The trace has the command the planner asked and, where a node changed
   it, the command sent (`sv`, `sy`, `sw`), paired by the message's stamp;
   `show.py --rows` prints both. Event: the guard changes the command that
   `how` and `near_turn` are read from, so a guarded turn would have
   counted as walking and left the measure. Paired by stamp because the
   first version sampled the two topics apart and showed the base
   "changing" 3 turns.
4. SKILL.md, steps 4, 5 and 7 name `turns.py`; "What the rounds have
   shown" has the room rule.
5. Question 5 of step 8 (what did the round not use): `passes.py`'s
   "places that come up in more than one run" was not read in rounds 2
   and 3. One more round without and it goes.

## Round 4 — 2026-11-30 — the guard as the Lite3's default, and the fault itself

**Robot**: Lite3 (`legged`). **Fault**: as round 0, and its two rows in
[docs/TESTING.md](../../docs/TESTING.md#failures-that-do-not-happen-every-time).

**Question**: with `turn_room` 0.5 as the Lite3's own setting
(`exploration_lite3.launch`), does the contact stay away in the tests that
showed it (rule 4), and does the corridor cost anything (rule 3; rounds 1
to 3 ran without it)?

**Measure**: the fault itself (`touched`), `fell` and `passed`. `near_turn`
and `turns.py` as round 3, to see that the guard does in these worlds what
it did there.

**Prediction** (the rule was fixed before; the numbers needed are those of
"Claiming a fix"):

| Scenario | The fault showed in | Runs without it needed |
|---|---|---|
| Frontier exploration, generated houses 1 to 10 with the corridor | 3 of 36 runs (before this round) | 36 |
| `lite3` (the waypoint mission, fixed house): the wall's end | 1 of 21 | 63 |
| `frontier` (fixed house): the cabinet | 1 of 76 | 228 |

Wrong if a run touches in a turn on the spot. A fall on the corridor's
steps is a known fault of its own (2 of 26 runs before this round): more
falls with the guard than without it would be a cost of the guard.

**Runs**: `guard` is the code as it is now; `off` sets the guard's
`turn_room` to 0.

```bash
skills/planner-lab/scripts/bench.py --name r4c --seeds 1-10 --repeat 4 --jobs 5 \
    --variant off='{cmu_turn_guard: {turn_room: 0.0}}' --variant guard='{}'
skills/planner-lab/scripts/bench.py --name r4m --test mission --world house --repeat 65 \
    --jobs 5 --variant guard='{}'
skills/planner-lab/scripts/bench.py --name r4f --test frontier --world house --repeat 230 \
    --jobs 5 --variant guard='{}'
skills/planner-lab/scripts/compare.py /tmp/star_nav_tests/lab/r4c --base off
```

**Result**, generated houses 1 to 10 with the corridor (80 runs):

| | `off` | `guard` |
|---|---|---|
| Runs passed, of 40 | 36 | 40 |
| Runs with a contact | 4 (house 2 in 3 runs of 4, house 8 in 1) | 0 |
| Falls | 0 | 0 |
| `near_turn`, m | 0.095 | 0.141 |
| `close_turn` a run | 0.80 | 0.15 |
| `time_s`; `coverage` | 71.0; 0.997 | 69.2; 0.996 |
| Turns that began with less than 0.50 m; came within 0.10 m | 110; 31 | 105; 6 |
| Turns that began with 0.50 m or more; came within 0.10 m | 173; 1 (0.099 m) | 180; 0 |

`near_turn` better in 10 of 10 houses (`p` = 0.002), `close_turn` in 8,
worse in none (`p` = 0.008); `time_s`, `coverage`, `turns` and `problems`
do not differ (`p` over 0.5).

The 6 turns that still came within 0.10 m (0.052 m the nearest; houses 2
and 8, at the two wall ends where `off` touched, and house 6): the pass is
within 0.2 s of the turn's start. In 5 of them the Lite3 arrived with its
centre 0.25 to 0.36 m from the wall's end and a thigh or a foot 0.05 to
0.10 m from it; the guard then took it to 0.54 to 0.56 m. The sixth (house
6, 0.097 m) is a hind thigh at 0.32 m/s just before the turn. What is left
is how near the walk into the turn comes, which the guard does not act on.

The waypoint mission, fixed house (65 runs): 65 passed, 0 contacts, 0
falls, 140 to 173 s. At the wall's end of the fault's row, (1.0, 2.0), the
Lite3 began a turn with 0.35 to 0.48 m of room in every run (66 turns);
the guard took each to 0.52 to 0.56 m, and the nearest pass there was
0.083 m (the others 0.10 m and more).

Frontier exploration, fixed house (230 runs): 229 passed, 0 contacts with
an obstacle. No turn on the spot came within 0.10 m of anything (1486
turns; 498 began with less than 0.50 m, the nearest of them 0.104 m).
`turns.py --list` has the places: next to the cabinet of the fault's row,
round (4.0, -2.5), the Lite3 turned with 0.36 to 0.49 m of room in 171 of
the 230 runs (174 turns, nearest 0.109 m), and at the wall's end of the
other row, round (1.0, 2.0), in 54 runs (68 turns, nearest 0.104 m). No
frontier was given up in any run.

The run that failed (run 223) is another fault. The last frontiers took
the Lite3 south through the corridor, up its three 7 cm steps at 0.61 m/s
as the planner asked. At t = 62.66 s, 0.26 m onto the platform, it pitched
onto its nose (the body's first contact is with the platform's top, the
body's centre 0.27 m above it), and from 63.2 s it lay on the platform
with no command but 0 until the explorer's time for the way home ran out:
`[frontier] TIMEOUT: did not get home`. The simulator reported no fall
(the body lay 0.28 m above the floor, on the 0.21 m platform). The guard
changed no command in the 9 s before; its last step was at the turn into
the corridor's mouth, at 51 s. The Lite3 went south through the corridor
in 10 of the 230 runs and came through in 9, and the entry does not tell
the one from the nine (all at 0.6 m/s, 0.06 to 0.26 m off the axis, up to
9° to 20° across it; run 223 0.18 m and 20°); the mission takes it north
(up the ramp, down the steps) in every run, 65 of 65 without a fault. The
same end was seen once before, in 1 of 228 runs of the branch of
2026-11-28, also after a wait at the corridor's north mouth.

**Verdict** (Lite3):

- Rule 4, generated houses with the corridor: 0 contacts in 40 runs (36
  needed). The same bench without the guard: 4 in 40.
- Rule 4, the wall's end in `lite3`: 0 in 65 runs (63 needed), and the
  Lite3 turned there in every one. The row leaves the table.
- Rule 4, the cabinet in `frontier`: 0 in 230 runs (228 needed), 171 of
  them with a turn next to it. The row leaves the table.
- Rule 3: with the corridor, time, coverage and falls do not differ in the
  generated houses. The one run down on the platform cannot be put on the
  guard or taken off it: 1 of 230 with it, 0 of 76 on `main` before it, 1
  of 228 on the other branch, and the guard did not act where it happened.
  It gets its own row in docs/TESTING.md, with the route as its scenario:
  1 of the 10 runs that climbed the steps.
- The row "a frontier is given up" needed 168 runs without it: 250 now
  (20 before this round, 230 here). It leaves the table too; the cause of
  the one run of 2026-11-27 stays unknown.
- Rule 5: `./scripts/run_local_tests.sh` passed whole on 2026-11-30, with
  the guard as the Lite3's default: all 14 steps of `common`, `aerial`
  and `legged`, once.

Not solved, the next rounds' questions:

1. The walk into a turn. The local planner walks the Lite3 to 0.25 m
   (centre) from a wall's end before the path follower turns it: 6 turns
   in 40 runs of the corridor houses began within 0.10 m of the wall, the
   nearest 0.052 m, and 1 in 65 missions (0.083 m). The guard cannot move
   those: the pass is there when the turn begins.
2. The Lite3 going up the corridor's steps at the planner's full speed: 1
   of 10 climbs ended on the platform. The measure would be the body's
   pitch or its height above the ground on the steps, in every climb; the
   scenario a route south through the corridor, which the tests take in 1
   run in 23.
3. The T1: its guard is off (`turn_room` 0), and its turns have not been
   measured.

**Skill**:

1. *By hand, twice*: the turns that still came close, with their run,
   place and time, in rounds 3 and 4. `turns.py --list` prints them, with
   how long after the turn's start the pass was. That number (0.0 to
   0.2 s in all six) is what told the walk-in from the turn.
2. *Wanted and not had*: how often the runs were at the fault's place. 230
   runs without a contact at the cabinet prove little if few of them
   turned there (171 did); and the corridor's fault is 1 of 10 climbs, not
   1 of 230 runs. `turns.py --list` names the places where turns began
   with too little room and the runs that turned there. Rule 4 now asks
   for that count. `passes.py` listed places too, by pass; rounds 2 to 4
   did not use it, and it is removed there.
3. *Wrong instrument*: run 223 lay on the platform and the record said
   `fell: false`. `bench.py` records `down` (the body itself on
   something), and `compare.py` counts it and says "went down" for the
   run.
4. *Wrong instrument*: the bench without the guard reported "the command
   was changed in 4 turns". Two commands can carry one stamp (it is the
   odometry's), and the recorder kept one command a stamp. It keeps all of
   them and calls the sent one changed only when it equals none. Checked
   with four runs after the change (houses 2 and 8, once each way): no
   turn changed without the guard, 10 of 18 with it. (Both runs without
   the guard touched a wall, neither with it: 6 of 42 and 0 of 42 with
   the round's.)
5. *Missing in a step*: rule 4 says "with the change as the default", and
   then `base='{}'` is the fix. The bench needs the variant that turns it
   off, first on the line or named with `compare.py --base`: step 7 says
   so.


## Round 5 — 2026-12-10 — the router's memory of walls it does not see

**Robot**: Lite3 (`legged`, the CMU planner). The T1 uses the same router:
it is run for rule 3.

**Fault**: the row `lite3`, `lite3-ros2` of
[docs/TESTING.md](../../docs/TESTING.md#failures-that-do-not-happen-every-time).
On the waypoint mission's last leg in the fixed house (goal 12, from the
north-west room home) the Lite3 walks into the corridor's north end and
falls going up its steps. In the log: `Contact at t=...:
world:walk/step0(...) / lite3/FL_THIGH...` about 147 s into the
simulation, `lite3 fell at t=...`, `TIMEOUT: Waypoint 11 timeout`. Seen in
1 of 15 runs of `lite3_smoke.test` under ROS 2; in none under ROS 1 (65
runs on 2026-11-30, 10 traced ones and three of the whole script on
2026-12-10).

**What was known before the round**
([docs/QUADRUPED.md](../../docs/QUADRUPED.md#limitations), from 20 traced
runs, 10 under each ROS): with every terrain map the router clears each
cell within 3.5 m of the robot that has no obstacle point in that map,
also the cells the lidar cannot see. At goal 11 the corridor's west wall
(x = 0.6 m) is cleared south of y = 1.0 m, and the first route home goes
through it, by the corridor's north end and up its steps, until the lidar
sees the wall again, about 10 s into the leg. A rule that clears a cell
only where the terrain map has a point (floor or obstacle), computed next
to the router's on 3 recorded runs, kept the walls and gave no route into
the corridor.

**Question**: with that rule in the router, does the last leg's route stay
out of the corridor, does the Lite3 with it, and does it cost anything on
the other legs, in frontier exploration or for the T1, under ROS 1 and
under ROS 2?

**Measure**: on the last leg, with the corridor between its walls as the
region (`legs.py --goal -1 --box 0.6,-3.2,2.4,1.8`, new in this round):

- `robot_d`, the smallest distance from the Lite3's centre to the region.
  The fall is at its end: the steps are in the region, and the run that
  fell lay at (1.20, 1.31), 0.5 m inside it.
- `route_s`, the seconds the route led through the region, and `way_s`,
  the seconds the waypoint lay in it: what the change acts through.

Checked on the 20 traces recorded before the round, with the code before
the change (`legs.py` on them):

| Last leg | ROS 1, 10 runs | ROS 2, 10 runs |
|---|---|---|
| `route_s` | 8.0 (7.0 to 9.0), over 0 in 10 | 10.0 (8.0 to 12.0), over 0 in 10 |
| `way_s` | 0 in 10 | 0.4 (0 to 1.5), over 0 in 5 |
| `robot_d`, m | 0.195 (0.148 to 0.248) | 0.162 (0.086 to 0.218) |
| `leg_s`; `leg_m` | 27.1 (26.2 to 28.0); 10.06 | 28.1 (26.7 to 31.3); 10.18 |

Every run has the measures and they spread. Under ROS 2 the route leads
through the corridor 1.9 s longer (rank test over the runs, p = 0.002),
and only there the waypoint gets into it (p = 0.015): what was a count of
5 against 2 on the robot's page is a difference in a number every run has.
The run that fell has no trace (it was the whole test script's).

**Change**: `Router.update` gets all the terrain map's points and clears,
within `refresh_radius`, only the cells that have one. The node's
parameter `keep_unseen` (default true) turns it on; `keep_unseen: false`
is the code before, so both run from one build and the base is the variant
`old`.

**Prediction** (written before a result with the change was seen, while
one trial run of `bench.py --ros2` was under way, and committed before the
benches):

- `route_s` and `way_s` of the last leg: 0 in every run, under ROS 1 and
  ROS 2 (from 7 to 12 s and 0 to 1.5 s).
- `robot_d` of the last leg: over 0.40 m in every run (from 0.09 to
  0.25 m): the route down the strip is 0.6 m from the corridor's wall, and
  a Lite3 that is sent there from the leg's start does not walk on to the
  corridor's mouth. `leg_s` from 27 to 28 s to under 24 s: no walk to the
  mouth and back, no turn of 4 s there.
- Wrong if a route of the last leg leads through the region in any run.
  If `route_s` is 0 and `robot_d` stays under 0.25 m, the route was not
  why the Lite3 walks to the mouth: the walk is the local planner's, and
  the change takes away the wrong waypoint only.

Costs, and how they would show:

- A wall that is kept is a route that is longer where the old route cut
  through it (on the recorded runs: up to 4.1 m at goal 7). The Lite3 did
  not walk through the wall then either, so the mission's `time_s` and
  `track_m` should stay within what the base's runs differ by (136 to
  156 s, 61.4 to 64.7 m in the 20 traces).
- An obstacle cell that the map never covers again stays for good: a
  point seen once on a leg of the robot, on a step's edge or through a
  door. It would show as seconds without a route (`no_route_s`, 0 in all
  20 traces), as a frontier given up (`problems`) or as coverage lost in
  frontier exploration, and as a longer `track_m`.
- The T1's lidar sits higher and its terrain map differs: the same
  numbers for its mission.

**Runs** (the commands; results below them when they are made):

```bash
# The mission in the fixed house, both rules in turn, under ROS 1 and ROS 2
skills/planner-lab/scripts/bench.py --name r5m --test mission --world house --repeat 20 --jobs 5 \
    --variant old='{cmu_waypoint_router: {keep_unseen: false}}' --variant keep='{}'
skills/planner-lab/scripts/bench.py --name r5m2 --ros2 --test mission --world house --repeat 15 \
    --jobs 4 --variant old='{cmu_waypoint_router: {keep_unseen: false}}' --variant keep='{}'
# Rule 4: 1 fall in 15 runs under ROS 2 needs 45 without one; 30 more with the change
skills/planner-lab/scripts/bench.py --name r5m2k --ros2 --test mission --world house --repeat 30 \
    --jobs 4 --variant keep='{}'
# Rule 3: frontier exploration (fixed house, generated houses 1 to 10), and the T1
skills/planner-lab/scripts/bench.py --name r5f --test frontier --world house --repeat 10 --jobs 5 \
    --variant old='{cmu_waypoint_router: {keep_unseen: false}}' --variant keep='{}'
skills/planner-lab/scripts/bench.py --name r5f2 --ros2 --test frontier --world house --repeat 5 \
    --jobs 4 --variant old='{cmu_waypoint_router: {keep_unseen: false}}' --variant keep='{}'
skills/planner-lab/scripts/bench.py --name r5c --seeds 1-10 --repeat 2 --jobs 5 \
    --variant old='{cmu_waypoint_router: {keep_unseen: false}}' --variant keep='{}'
skills/planner-lab/scripts/bench.py --name r5t --robot t1 --test mission --world house --repeat 10 \
    --jobs 5 --variant old='{cmu_waypoint_router: {keep_unseen: false}}' --variant keep='{}'
skills/planner-lab/scripts/legs.py /tmp/star_nav_tests/lab/r5m --base old --goal -1 \
    --box 0.6,-3.2,2.4,1.8
```

**Result of the first variant** (`keep`: the last map that has a point in a
cell decides it). One trial run under ROS 2 (the first of `bench.py --ros2`)
and `r5m`, 20 runs of each rule under ROS 1:

| `r5m`, ROS 1, 20 runs each | `old` | `keep` |
|---|---|---|
| Passed | 20 | **0**: `never got high enough`, peak torso z 0.35 m |
| Last leg: `route_s` | 8.4 (6.7 to 13.0), over 0 in 20 | 0.05, over 0 in 1 (1.0 s) |
| Last leg: `way_s` | over 0 in 5 (up to 0.3) | over 0 in 1 (0.3) |
| Last leg: `robot_d`, m | 0.194 (0 to 0.268) | 0.201 (0.117 to 0.248) |
| Last leg: `leg_s` | 27.2 (26.1 to 31.5) | 27.3 (26.0 to 28.6) |
| Leg 7 (the corridor): `route_s`; `robot_s` | 13.5; 8.4 | 0; 0 |
| Leg 7: `leg_s`; `leg_m` | 17.9; 8.85 | 23.7; 11.41 |
| Mission: `time_s`; `track_m` | 144.9; 62.1 | 149.6; 64.6 |

- The route of the last leg stayed out of the corridor (p < 0.0001 over
  the runs): that part of the prediction held. In one run a route crossed
  it for a second, through the west wall at y = 0.75 m: one terrain map
  with a floor point in a wall's cell clears the cell under this rule.
- `robot_d` did not move (p = 0.85) and `leg_s` did not: **that part of
  the prediction was wrong.** The waypoint is in the strip from the leg's
  start and the Lite3 walks to the corridor's mouth all the same. The walk
  is the local planner's: it comes round the end of the wall at
  x = -0.6 m at 0.6 m/s and turns wide.
- **The variant fails rule 3 with every run.** On leg 7 the mission goes
  through the corridor, up the ramp and down the steps, and the test
  checks that the Lite3 was up there. With `keep` the route went round
  the corridor in 20 of 20 runs (2.6 m and 5.7 s longer). In the trial
  run under ROS 2 it went through.
- In one `old` run (run 18) the Lite3 was in the corridor on the last leg
  for 6 s, 0.08 m inside its north end, and walked out again: the fault's
  place, seen under ROS 1 for the first time.

Why the route went round (one run of each rule with every terrain map
recorded as cells, and the rules computed on them): on leg 1, passing the
corridor's north end 3.5 to 4.5 m away, the terrain map has points on the
platform next to both walls that are 0.17 to 0.21 m "above the ground":
the platform's height, in cells whose ground the terrain analysis takes
from the floor outside the wall. The same cells are floor in other maps
(one of them: an obstacle in 12 maps, floor in 294; another: 103 and 226).
When the Lite3 walks on, the last map that covers them has them as
obstacles; with `keep` they stay, the walkway is 1.0 m wide in the grid
instead of 1.6 m, and the route round the corridor is cheaper. The old
rule cleared them by accident: on leg 5 the Lite3 passes 2.5 m east of
them, the corridor's wall hides them, and it clears what it does not see.
So the forgetting that lets a route through a wall is also what removed
the terrain map's wrong points; the cost named before the runs ("an
obstacle cell that the map never covers again stays") is this, and it
decides the variant.

**Second variant** (`count`): a cell is not decided by one map. Each map
with an obstacle point in a cell adds 1 to the cell's count, each map with
floor points only (near the robot) takes 1 off, between -`floor_maps` and
+`obstacle_maps`; the cell is an obstacle while the count is above 0. A
cell no map covers keeps its count. With 0 and 1 this is `keep`. With 5
and 10 (maps come at 10 Hz): a cell that was floor needs 6 maps in a row
to become an obstacle, a wall seen for a second needs 10 floor maps to go.
Computed on the two recorded runs, counts from 5 and 10 to 20 and 20 gave
the old rule's route at leg 7 in every second and no route through the
corridor on the last leg; 1 and 3, and 2 and 5, did not at leg 7.

**Prediction for `count`** (5 and 10; written before any run with it):

- Passed: every run, the Lite3 on the platform on leg 7 (`route_s` 12.5 to
  14.5 s and `robot_s` 8.0 to 8.8 s there, as `old`).
- Last leg: `route_s` 0 and `way_s` 0 in every run, under ROS 1 and ROS 2;
  `robot_s` 0 in every run. `robot_d` and `leg_s` as `old` (0.12 to
  0.27 m, 26 to 29 s): the walk to the mouth stays.
- Mission `time_s` and `track_m` within `old`'s spread.
- Wrong if a run fails with `never got high enough`, or a route of the
  last leg leads through the corridor for a second or more.

```bash
skills/planner-lab/scripts/bench.py --name r5n --test mission --world house --repeat 20 --jobs 5 \
    --variant old='{cmu_waypoint_router: {keep_unseen: false}}' --variant count='{}'
```
(the other benches as listed above, with `count` in place of `keep`).

**Result of `count` on the mission under ROS 1** (`r5n`, 20 runs each,
`--jobs 5`):

| `r5n`, ROS 1, 20 runs each | `old` | `count` |
|---|---|---|
| Passed; contacts; falls | 20; 0; 0 | 20; 0; 0 |
| Last leg: `route_s` | 8.1 (7.0 to 9.0), over 0 in 20 | **0 in 20** |
| Last leg: `way_s` | over 0 in 1 (0.2) | 0 in 20 |
| Last leg: `robot_d`, m | 0.204 (0.135 to 0.262) | 0.200 (0.131 to 0.251), p = 0.88 |
| Last leg: `leg_s`; `leg_m` | 27.2; 10.06 | 27.2; 10.06 |
| Leg 7: `route_s`; `robot_s` | 13.4 (13.0 to 14.0); 8.3 | 13.4 (12.2 to 14.5); 8.3 (8.0 to 8.6) |
| Leg 7: `leg_s`; `leg_m` | 17.8; 8.84 | 17.8; 8.84 |
| Mission: `time_s`; `track_m` | 143.9; 61.9 | 146.3; 62.3 |

Every part of the prediction held on this bench. Leg by leg, the time and
the distance of `count` are `old`'s (p from 0.20 to 0.94 for the twelve
legs). The 2.4 s between the missions' means is leg 4 alone: goal 4 comes
when the Lite3 stands 0.30 m from it, which is the mission's tolerance; in
most runs it counts as reached at once, in some the Lite3 has to turn and
walk, 15 s. That happened in 2 of 20 `old` runs and 5 of 20 `count` runs
here, and in 3 of 20 runs of each rule in `r5m` (the Lite3 stood at
(4.35, 4.24) to the centimetre in all 80): a coin the router has no part
in, which moves a mission's `time_s` by 15 s.

**Prediction for the other benches** (written before they ran): frontier
exploration in the house, `coverage` and `time_s` within `old`'s spread and
no run with a route that leads onto the walkway more often than `old`'s;
the generated houses 1 to 10, passed runs not fewer than `old`'s and no
world worse in `near_min` by more than its spread; the T1's mission, falls
not more than `old`'s (it falls going down the steps in about 2 of 10, a
fault the router has no part in), and its leg 7 through the corridor.
Wrong if the T1's route goes round the corridor, or a generated house
that `old` passes in both runs fails in both with `count`.

```bash
skills/planner-lab/scripts/bench.py --name r5f --test frontier --world house --repeat 10 --jobs 5 \
    --variant old='{cmu_waypoint_router: {keep_unseen: false}}' --variant count='{}'
skills/planner-lab/scripts/bench.py --name r5c --seeds 1-10 --repeat 2 --jobs 5 \
    --variant old='{cmu_waypoint_router: {keep_unseen: false}}' --variant count='{}'
skills/planner-lab/scripts/bench.py --name r5t --robot t1 --test mission --world house --repeat 10 \
    --jobs 5 --variant old='{cmu_waypoint_router: {keep_unseen: false}}' --variant count='{}'
```

**Result of `count` (5 and 10) on the other benches**, ROS 1:

| Bench | `old` | `count` |
|---|---|---|
| `r5f`, Lite3, frontier exploration in the house, 10 runs each | 10 passed; `coverage` 0.986; 83.9 s; 37.9 m | 10 passed; 0.986; 81.0 s; 36.9 m |
| `r5c`, Lite3, frontier exploration in houses 1 to 10, twice each | 19 passed; in house 5 it fell once, 34 s in | 20 passed, no contact; no house worse in both runs |
| `r5t`, T1, the mission in the house, 10 runs each | 10 passed; leg 7 through the corridor in 10 | **6 passed**; round the corridor in 3 (`never got high enough`); a fall going down the steps in 1 |

The prediction held for the Lite3's two benches and **was wrong for the
T1**: in 3 of 10 runs its route of leg 7 went round the corridor (12.7 m
instead of 9.4 m), as the Lite3's did with `keep`. The fall (74.6 s, on
the steps, going down) is the T1's known one, 8 of 36 runs before this
round ([HUMANOID.md](../../docs/HUMANOID.md)); it is 1 of 10 here and 0 of
10 with `old`, which 10 runs do not tell apart.

Four more T1 missions with every terrain map recorded (2 passed, 1 with
the fall on the steps, 1 round the corridor), and the rules computed on
them and on the Lite3's two:

| Wrong obstacle cells on the walkway when leg 7 starts | T1, 4 runs | Lite3, 2 runs |
|---|---|---|
| `old` | 49 to 52 | 14, 16 |
| `count`, 5 and 10 | 68 to 73 | 44, 45 |
| `count`, 20 and 20 | 61 to 64 | 31, 32 |
| floor maps counted at every distance, 5 and 10 | 25 to 41 | 28, 28 |
| the same, 20 and 20 | 20 to 24 | 20, 22 |
| the same, 40 and 40 | **4 to 9** | 16, 18 |
| the same, 100 and 100 | 2 to 4 | 16, 18 |

The T1's lidar is at 1.25 m and looks down onto the platform over the
corridor's walls: it has more of these points than the Lite3, also with
the old rule. On the recording of the run that went round, `count` with 5
and 10 gives the route round the corridor (12.5 m) and every other row of
the table the route through it (9.0 m). What decides is not the size of
the counts: `count` took an obstacle map at any distance and a floor map
within `refresh_radius` (3.5 m) only, as the old rule cleared. The wrong
points are set from 3.5 to 4.5 m away, where nothing counted against
them. Without a cell that is cleared unseen, the radius has no reason
left. In every row no route of the last leg led through the corridor and
the corridor's west wall was whole (49 or 50 of its 50 cells; `old`: 7
to 18).

**Third variant** (`count`, as it is in the code from here on): a floor
map counts wherever the map has points, and the counts go to 40 each way
(4 s of maps). `refresh_radius` is the old rule's only.

**Prediction** (written before any run with it):

- Lite3, the mission: as the second variant's (every run passes, leg 7
  through the corridor, `route_s` and `way_s` of the last leg 0, the
  legs' times `old`'s).
- T1, the mission: leg 7 through the corridor in every run (`route_s`
  15.5 to 17.5 s there); no `never got high enough`; `route_s` of the
  last leg 0 in every run (`old`: 9.0 s, in 10 of 10); falls on the steps
  not more than 3 of 10.
- Frontier exploration, the house and houses 1 to 10: passed runs,
  `coverage` and `time_s` within `old`'s spread. This is where the cost
  would show: a cell seen as floor 40 times is an obstacle only after 41
  obstacle maps, 4 s.
- Wrong if a run of either robot goes round the corridor on leg 7, or a
  route of the last leg leads through the corridor for a second or more.

```bash
skills/planner-lab/scripts/bench.py --name r5p --test mission --world house --repeat 20 --jobs 5 \
    --variant old='{cmu_waypoint_router: {keep_unseen: false}}' --variant count='{}'
skills/planner-lab/scripts/bench.py --name r5pt --robot t1 --test mission --world house --repeat 10 \
    --jobs 5 --variant old='{cmu_waypoint_router: {keep_unseen: false}}' --variant count='{}'
```
and `r5pf`, `r5pc` as `r5f`, `r5c`; then the same four under ROS 2
(`--ros2`), and the mission's 45 runs there.

**Result of the third variant under ROS 1** (`r5p`, `r5pt`, `r5pf`, `r5pc`;
`--jobs 5`, each bench with its own `old` runs):

| ROS 1 | `old` | `count` |
|---|---|---|
| Lite3, mission, 20 runs each: passed; contacts | 20; 0 | 20; 0 |
| Last leg: `route_s`; `way_s` | 8.3 (6.7 to 9.3), over 0 in 20; 0 | **0 in 20**; 0 |
| Last leg: `robot_d`, m; `leg_s` | 0.200; 27.3 | 0.193 (p = 0.67); 27.4 |
| Leg 7: `route_s`; `robot_s`; `leg_s` | 13.7; 8.4; 17.9 | 13.5; 8.3; 17.8 |
| Mission: `time_s`; `track_m` | 145.1; 62.1 | 144.7; 62.0 |
| T1, mission, 10 runs each: passed | 10 | 9; a fall going down the steps in 1 (77.0 s) |
| T1, leg 7: through the corridor; `route_s` | 10 of 10; 16.8 | **10 of 10**; 16.0 to 17.0 in the nine |
| T1, last leg: `route_s` | 8.9 (8.0 to 9.7), over 0 in 10 | **0 in 10** |
| T1, passed runs: `time_s`; `track_m` | 180.0; 68.1 | 178.8; 67.8 |
| Lite3, frontier, the house, 10 each: passed; `coverage`; `time_s` | 10; 0.986; 80.8 | 10; 0.986; 81.0 |
| Lite3, frontier, houses 1 to 10, twice each: passed | 19; a fall in house 5 | 19; a fall in house 5 |

The prediction held in every part. Two things the table does not settle:

- **The T1's fall on the steps.** With a counting rule it fell in 1 of 10
  runs twice (`r5t`, `r5pt`) and in 1 of the 4 recorded runs; with `old` in
  0 of 20 in the same benches. 3 of 24 against 0 of 20 is no difference
  (an exact test: p = 0.24), and against the 8 of 36 measured before this
  round it is fewer. The T1 walks the corridor the same way with both
  rules: it reaches the top of the steps at x = 1.46 m (1.41 to 1.60) with
  `count` and 1.49 m (1.41 to 1.59) with `old`, and is 1.2 s on them with
  either; the run that fell was at 1.46 m. Nothing here says the rule has
  a part in the fall, and 24 runs cannot say it has none.
- **House 5.** The Lite3 went down at the same place, (-1.1, -4.3), with
  both rules in `r5pc` (and with `old` in `r5c`): 2 of 4 `old` runs and 1
  of 4 `count` runs of that house. A fault of that house's, not looked
  into here.

**Under ROS 2**, the same four benches and the prediction unchanged (the
rule is one file and one set of numbers for both), written before they
ran. One run each of a generated house and of the T1's mission with
`bench.py --ros2` passed first (`try3c`, `try3t`). `--jobs 4` there is not
checked yet: `r5q1` has 3 missions one at a time for it.

```bash
B=skills/planner-lab/scripts/bench.py; O='{cmu_waypoint_router: {keep_unseen: false}}'
$B --name r5q1 --ros2 --test mission --world house --repeat 3 --jobs 1 --variant count='{}'
$B --name r5q --ros2 --test mission --world house --repeat 15 --jobs 4 --variant old="$O" --variant count='{}'
$B --name r5qk --ros2 --test mission --world house --repeat 30 --jobs 4 --variant count='{}'
$B --name r5qt --ros2 --robot t1 --test mission --world house --repeat 10 --jobs 4 --variant old="$O" --variant count='{}'
$B --name r5qf --ros2 --test frontier --world house --repeat 10 --jobs 4 --variant old="$O" --variant count='{}'
$B --name r5qc --ros2 --seeds 1-10 --repeat 2 --jobs 4 --variant old="$O" --variant count='{}'
```
`r5q` and `r5qk` together are the 45 missions of rule 4 (the fall was 1 of
15 under ROS 2).

**Result under ROS 2** (2026-12-11, `--jobs 4` but `r5q1`; each bench with
its own `old` runs):

| Bench | `old` | `count` |
|---|---|---|
| Lite3 mission, `r5q` (15 each) | 15 passed, no contact; last leg `route_s` 8.3 (7.5 to 10.2, over 0 in 15), `way_s` over 0 in 4 | 15 passed, no contact; `route_s` 0 in 15 |
| The same, `r5qk` (30 more) | | 30 passed, no contact, no fall; `route_s` 0 in 30 |
| The same one at a time, `r5q1` (3) | | 2 passed; in 1 the Lite3 touched the end of the corridor's west wall |
| T1 mission, `r5qt` (10 each) | 8 passed; 2 falls going down the steps (75.0 s, 75.8 s) | 10 passed |
| Frontier in the house, `r5qf` (10 each) | 10 passed, 98.6 % seen, 80.8 s | 10 passed, 98.6 %, 81.7 s |
| Houses 1 to 10 twice, `r5qc` | 19 passed; down in house 5 | 20 passed |

The prediction held in the five benches at `--jobs 4`, and rule 4 has its
45 missions without the fall (0 of 45, and 0 of 48 with `r5q1`). The T1's
falls on the steps do not follow the rule: with a count 3 of 34 runs under
both ROS, with `old` 2 of 30 in the same benches, and these 2 are the first
under ROS 2 (15 of 15 before). House 5 again went down with `old` only.

**The run that touched** (`r5q1`, run 3) is not the fall: 129.7 s into the
simulation, on the last leg, the Lite3 stood at the corridor's mouth
(0.93, 1.89), turned round on the spot and its front right shank touched
the end of the west wall at (0.65, 1.79). That is the turn of round 3: the
guard stepped away first (`0.32 m of room at (0.97, 1.84)`), and not far
enough. The walk to the mouth and this turn are in every run with either
rule (the first prediction's wrong half), so each run has two numbers for
it: the room the guard reports there and the nearest the simulator saw the
Lite3 to that wall on the last leg (`Near at`).

| Runs | Guard's room at the mouth (m) | Nearest to the wall (m) |
|---|---|---|
| `r5q` `old`, 15 | 0.409 (0.37 to 0.46) | 0.151 (0.098 to 0.183) |
| `r5q` `count`, 15 | 0.396 (0.37 to 0.42), p = 0.09 | 0.139 (0.110 to 0.185), p = 0.03 |
| `r5qk` `count`, 30 | 0.398 (0.36 to 0.43) | 0.146 (0.106 to 0.199) |
| `r5p` `old`, 20 (ROS 1) | 0.414 (0.37 to 0.47) | 0.146 (0.112 to 0.183) |
| `r5p` `count`, 20 (ROS 1) | 0.402 (0.38 to 0.44), p = 0.18 | 0.140 (0.104 to 0.164), p = 0.28 |
| `r5q1` `count`, 3, one at a time | 0.38, 0.38, 0.32 | 0.144, 0.155, 0 |
| 10 traced runs of 2026-12-10, ROS 2, the rule before, one at a time | 0.42 (0.33 to 0.50) | |

With the count the Lite3 turns about 1 cm nearer the wall's end, in each
bench (`r5n` and `r5m` too: 0.410 and 0.404 next to 0.417 and 0.420). And
one at a time under ROS 2 the room spreads further down than four at a
time, with the rule before as well (0.33 and 0.36 in yesterday's runs, of
another build): `time_s`, `track_m` and `wall_s` of `r5q1` agree with
`r5q`'s (148.7 s, 62.6 m, 153 s next to 147.5 s, 62.5 m, 152 s), `close`
and the room do not, and 3 runs do not decide it. So the bench under
ROS 2 at `--jobs 4` is not yet shown to stand for the test step, which
runs one mission at a time, and rule 3 is open for this turn.

**Question for `r5qj`**: one at a time under ROS 2, does the count touch
the wall's end more often than the rule before, or leave less room there?
12 runs each, the variants in turn. Prediction, before the runs: the
count's room is lower by 0.02 m or less and neither rule has more than one
contact. Wrong, and the rule is not accepted as it is, if the count's room
is lower by more than 0.02 m with p < 0.05, or the count touches in two
runs more than `old`.

```bash
$B --name r5qj --ros2 --test mission --world house --repeat 12 --jobs 1 --variant old="$O" --variant count='{}'
```

**Result of `r5qj`** (ROS 2, one at a time, 12 each): the prediction was
wrong.

| | `old` | `count` |
|---|---|---|
| Passed | 10 of 12 | 11 of 12 |
| Fell on the corridor's steps, last leg | 2 (141.9 s, 151.4 s; `TIMEOUT: Waypoint 11`) | 0 |
| In the corridor on the last leg (`robot_s` over 0) | 3 (46.0 s, 45.7 s, and 15.5 s in a run that came out and passed) | 0 |
| Last leg `route_s`, `way_s` over 0 | 12 of 12, 7 of 12 | 0 of 12, 0 of 12 |
| Touched the wall's end at the mouth | 0 | 1 (run 3: 144.4 s, front right shank at (0.65, 1.77), body (0.93, 1.87)) |
| Guard's room at the mouth (m) | 0.429 (0.38 to 0.50), 8 steps away in 12 runs | 0.376 (0.33 to 0.41), 13 steps; p = 0.007 |
| Nearest to the wall on the last leg (m) | 0.165 (0.103 to 0.238) | 0.115 (0 to 0.168; under 0.10 in 3); p = 0.057 |
| `time_s`, `track_m` of the runs that passed | 151.0, 63.4 | 150.9, 63.2 |

The count's room is lower by 0.053 m with p < 0.05: by what was written
before the runs, the rule is not accepted as it is. What the runs say
beside that: one at a time under ROS 2 the rule before falls in 2 of 12
(3 of 27 with the whole script's 15), the count in 0 of 15 (0 of 60 with
the benches four at a time), and the count touches the wall's end in 2 of
15 (`r5q1` and this). One fault for another, at about the same rate.

**Why one at a time differs: the turn guard is late.** Per run, from the
trace: the time from the planner's first turn on the spot at the mouth
(centre nearer than 0.5 m to the wall's end) to the guard's first changed
command (`sv` in the trace).

| Runs | Guard's first step later than 0.25 s |
|---|---|
| ROS 1, four at a time: `r5p`, `r5n` (80, both rules) | 0 |
| ROS 2, four at a time: `r5q`, `r5qk` (60, both rules) | 0 |
| ROS 2, one at a time, `count`: `r5qj`, `r5q1` (15) | 6: 0.3 s, 0.7 s, 0.8 s, 1.7 s, and in the two runs that touched 4.4 s and not in the 6 s looked at |
| ROS 2, one at a time, `old`: `r5qj`, the 9 runs that turned at the mouth | 1 (not in 6 s) |

The centre's distance to the wall's end when the turn is asked is the same
in all of them (0.365 m one at a time, 0.366 and 0.373 m four at a time,
with the count): the Lite3 does not arrive nearer one at a time, the guard
lets the turn pass. In the run that touched, the turn was sent as asked for
more than 2.4 s with the centre 0.29 to 0.35 m from the wall's end; the
contact came 0.8 s into it.

The guard lets a turn pass when it has no obstacle point within
`turn_room`. Its points are the last terrain map it received. A listener
in a second container, subscribed as the guard was (best effort, depth 1),
during one mission under ROS 2 one at a time (`diag/d1`): **85 terrain
maps in 139 s, of about 1390 sent**, with up to 9.0 s between two; a map is
1.3 to 3.7 MB. In a second mission (`d2`) a reliable subscription next to
it got every map (1287, never more than 0.10 s apart) and the best-effort
one 544. A message of megabytes travels in pieces, and best effort drops
the message when a piece is lost. So under ROS 2 the guard decided from a
map up to seconds old, cut to 1.5 m round where the robot was then: at
0.6 m/s the wall's end is not in it. And the router has the same
subscription: under ROS 2 it counted about one map in 16, so 40 maps took
a minute, not 4 s, and the rule before marked a wall it had cleared that
much later (QUADRUPED.md had "why the route would come right later under
ROS 2 was not measured": 5 of 10 runs with the waypoint in the corridor
next to 2 of 10 under ROS 1). Under ROS 1 the subscription is TCP with a
queue of one: every map the node has time for. Why four at a time loses
fewer maps was not measured.

Every bench of this round under ROS 2 was run on that transport: they
compare the rules as the port had them, not as ROS 1 has them.

**Change**: the bus has `newest=True` for a topic a node of ours sends, of
which only the newest message counts and which has to arrive: under ROS 2
reliable with depth 1, under ROS 1 what `sensor=True` is (a queue of one).
The router and the turn guard subscribe to the terrain map with it.
`sensor=True` stays best effort: a lidar's driver may send best effort,
and a reliable subscriber gets nothing from it. With it, in one mission
(`d3`): the guard takes 30 % of a core and the router 34 %, and the guard
stepped away at (0.95, 2.08) with 0.42 m of room.

**Question for `r5r`**: with the terrain map arriving, one at a time under
ROS 2, are both rules what they are under ROS 1? 12 runs each, the
variants in turn. Prediction, before the runs:

- the guard's first step at the mouth comes within 0.25 s of the planner's
  turn in every run of both rules (80 of 80 under ROS 1);
- `count`: no contact, `route_s` 0 on the last leg in 12 of 12, and the
  guard's room at the mouth within 0.02 m of `old`'s (ROS 1, `r5p`: 0.402
  next to 0.414);
- `old`: `route_s` over 0 in 12 of 12 (the forgetting is the rule's, not
  the transport's), and the Lite3 not in the corridor in any run
  (`robot_s` 0; under ROS 1 it never was). 12 runs without the fall are
  weak evidence against a fault of 3 in 27: such a fault would leave 12
  runs clean one time in four.

Wrong if a step of the guard is later than 0.25 s, if the count touches
or its room is lower than `old`'s by more than 0.02 m with p < 0.05, or
if the rule before still walks into the corridor.

```bash
$B --name r5r --ros2 --test mission --world house --repeat 12 --jobs 1 --variant old="$O" --variant count='{}'
```

**Result of `r5r`** (ROS 2, one at a time, 12 each, the terrain map
subscribed with `newest=True`): the prediction held in every part.

| ROS 2, one at a time | `old` | `count` |
|---|---|---|
| Passed; contacts; falls | 12; 0; 0 | 12; 0; 0 |
| The guard's first changed command at the mouth | within 0.25 s in 12 of 12 | within 0.25 s in 12 of 12 |
| Last leg: `route_s`; `robot_s` | 8.0 (6.7 to 10.0), over 0 in 12; 0 | **0 in 12**; 0 |
| Last leg: `way_s` | over 0 in 2 (0.2 s, 0.3 s) | 0 |
| Last leg: `leg_s`; `robot_d`, m | 26.7; 0.205 | 27.2 (p = 0.08); 0.193 (p = 0.44) |
| The guard's room at the mouth, m | 0.420 (0.39 to 0.48) | 0.402 (0.38 to 0.43), p = 0.050 |
| Nearest to the wall on the last leg, m | 0.147 (0.128 to 0.172) | 0.139 (0.111 to 0.160), p = 0.31 |
| Mission: `time_s`; `track_m` | 146.1; 62.3 | 149.1; 62.7 |

These are the numbers of ROS 1 (`r5p`: `route_s` 8.3 and 0, the room 0.414
and 0.402, the nearest 0.146 and 0.140, 145.1 and 144.7 s). With the
terrain map arriving, the rule before keeps its route through the corridor
(the forgetting is the rule's) and loses what the transport added: the
waypoint in the corridor in 2 of 12 runs for 0.3 s at most, not in 5 of 10
for up to 2.0 s, and no run in the corridor (3 of 12 in `r5qj`, 2 of them
falls). The count's contact at the wall's end is gone with the late guard.

What the table leaves: **the count turns at the mouth with 1 to 2 cm less
room.** 0.018 m here, inside the 0.02 m of the prediction and at its edge
(p = 0.050); 0.012 m under ROS 1; both benches together 0.403 next to
0.416 m (32 runs each, p = 0.023). The nearest pass on the last leg
follows (0.139 next to 0.146 m, p = 0.18), none under 0.10 m in 32 runs of
either rule. A cost of the rule, small and real: with the route down the
strip from the start, the Lite3 arrives at the mouth a little further
south-west (x 0.96, y 2.04 next to 0.97, 2.06). It is the walk into the
turn of round 4, which the guard does not change.

The mission's time, 149.1 next to 146.1 s, is the runs that take the long
way at another goal (155 to 159 s: 5 of 12 with `count`, 3 of 12 with
`old`); the others take 141 to 146 s with either. `r5s` has 12 more each.

`turns.py` now says how soon the guard acted (below, "Skill"): `r5r` 26
turns asked for with less than 0.50 m, all changed within 0.25 s; `r5qj`
29, of which 4 later (0.3 to 1.7 s) and 3 not at all; `r5p` (ROS 1) 40 of
40 in time.

**The benches under ROS 2 again**, on the transport that delivers the map.
Those of `r5q` to `r5qc` stay in the journal as runs of the port as it was;
no number of theirs goes into the verdict. Prediction, before the runs
(the rule and its numbers are those of ROS 1, so the prediction is the
third variant's, with what `r5r` adds):

- `r5s`, the Lite3's mission four at a time, 12 each: every part of
  `r5r`'s table within what its runs differ by: all pass, no contact, the
  guard in time in every run, `route_s` over 0 in 12 of 12 with `old` and
  0 in 12 of 12 with `count`, the room at the mouth within 0.02 m of
  `r5r`'s for each rule, `time_s` within 5 s. That is the check of
  `--jobs 4` on this transport; if a part fails, the runs for rule 4 are
  made one at a time.
- `r5sk`, 24 more with `count`: none touches, none falls, `route_s` 0 and
  the guard in time in all. With `r5r` and `r5s` they are 48 missions
  with the change under ROS 2, for the 45 of rule 4.
- `r5st`, the T1's mission, 10 each: leg 7 through the corridor in every
  run and `route_s` of the last leg 0 with `count`, over 0 with `old`;
  falls going down the steps not more than 3 of 10 with either (the known
  fault: 8 of 36 under ROS 1), and no other failure.
- `r5sf`, frontier exploration in the house, 10 each, and `r5sc`, houses
  1 to 10 twice: passed runs, `coverage` and `time_s` within `old`'s
  spread; a failure only where `old` fails too or in house 5.
- Wrong if a run of either robot goes round the corridor on leg 7, a
  route of the last leg leads through the corridor for a second or more
  with `count`, a run with `count` touches at the wall's end, or the guard
  is late in a run.

```bash
$B --name r5s --ros2 --test mission --world house --repeat 12 --jobs 4 --variant old="$O" --variant count='{}'
$B --name r5sk --ros2 --test mission --world house --repeat 24 --jobs 4 --variant count='{}'
$B --name r5st --ros2 --robot t1 --test mission --world house --repeat 10 --jobs 4 --variant old="$O" --variant count='{}'
$B --name r5sf --ros2 --test frontier --world house --repeat 10 --jobs 4 --variant old="$O" --variant count='{}'
$B --name r5sc --ros2 --seeds 1-10 --repeat 2 --jobs 4 --variant old="$O" --variant count='{}'
```

**Result of the benches under ROS 2** (2026-12-11, `--jobs 4`, the terrain
map subscribed with `newest=True`; each bench with its own `old` runs):

| ROS 2 | `old` | `count` |
|---|---|---|
| Lite3, mission, `r5s`, 12 each: passed; contacts; falls | 12; 0; 0 | 12; 0; 0 |
| Last leg: `route_s`; `way_s`; `robot_s` | 7.8 (6.7 to 9.0), over 0 in 12; 0; 0 | **0 in 12**; 0; 0 |
| Last leg: `leg_s`; `robot_d`, m | 27.8; 0.168 | 27.6; 0.161 (p = 0.84) |
| The guard's room at the mouth, m; nearest on the last leg, m | 0.413 (0.38 to 0.47); 0.147 | 0.398 (0.38 to 0.42), p = 0.57; 0.149 |
| Mission: `time_s`; `track_m` | 146.7; 62.5 | 149.2; 63.0 |
| The same, `r5sk`, 24 more | | 24 passed, no contact, no fall; `route_s` 0 and `way_s` 0 in 24; room 0.399 (0.36 to 0.43); nearest 0.142 (0.109 to 0.174); 148.4 s |
| T1, mission, `r5st`, 10 each: passed | 9; a fall going down the steps (78.4 s) | 9; a fall going down the steps (76.2 s) |
| T1, leg 7: through the corridor; `route_s` | 10 of 10; 16.0 to 18.5 in the nine | **10 of 10**; 15.8 to 17.7 in the nine |
| T1, last leg: `route_s` | 7.8, over 0 in the nine that got there | **0 in 10** (p = 0.0002) |
| T1, passed runs: `time_s`; `track_m` | 180.2; 68.3 | 179.8; 68.0 |
| Lite3, frontier, the house, `r5sf`, 10 each: passed; `coverage`; `time_s` | 10; 0.986; 82.9 | 10; 0.986; 82.1 |
| Lite3, frontier, houses 1 to 10 twice, `r5sc`: passed; `coverage`; `time_s` | 19, a fall in house 5; 0.989; 70.4 | 20; 0.997; 70.9 |

The prediction held for the three mission benches in every part, and for
the two of exploration in what it said of passed runs, `coverage` and
`time_s`. One clause failed by its letter, the last one below.

- **`--jobs 4` on this transport** gives `r5r`'s numbers (`r5s` next to
  `r5r`: `route_s` 7.8 and 0 next to 8.0 and 0; the room 0.413 and 0.398
  next to 0.420 and 0.402; `time_s` 146.7 and 149.2 next to 146.1 and
  149.1), so `r5sk` counts for rule 4.
- **Rule 4**: 48 missions with the count under ROS 2 (`r5r` 12, `r5s` 12,
  `r5sk` 24), no fall, no contact, the last leg's route never through the
  corridor, the guard's first changed command within 0.25 s in each of the
  53 turns asked for with less than 0.48 m. In one run of `r5sk` (21) the
  Lite3's centre was 4 to 8 mm inside the box's north edge for 0.2 s at
  the mouth, 0.17 m from the wall, the guard already turning it: the walk
  to the mouth, which the count does not change.
- **The room at the mouth** is the same finding again: 0.398 next to
  0.413 m in `r5s`; the three benches of this rule together (ROS 1 and
  ROS 2, 44 runs each) 0.401 next to 0.415 m (p = 0.017), the nearest
  pass 0.142 next to 0.147 m (p = 0.35), none under 0.10 m.
- **The mission's time** with `count` is 2 to 3 s more in `r5r` and `r5s`
  and 0.4 s less in `r5p`. It is legs 4 and 5: in some runs the Lite3
  takes 15 s for leg 4, not 0.1 s, or 12 s more for leg 5 (why was not
  looked into). One of the two was long in 18 of 68 runs with `count` and
  9 of 44 with `old` over `r5p`, `r5r`, `r5s`, `r5sk` (an exact test:
  p = 0.38); the other ten legs took 121.6 s next to 121.2 s (p = 0.15).
  These runs show no difference in time between the rules.
- **The T1** fell going down the steps once with each rule, its body at
  (2.04, 0.92) and (1.80, 0.56): the known fault, now seen under ROS 2 on
  the transport that delivers the map as well (`r5qt` had 2 of 10 with
  `old`). Over this round with a counting rule 4 of 44 runs, with `old` 3
  of 40; the 15 of 15 under ROS 2 before the round were chance.
- **House 5** went down with `old` again, at the same place ((-1.1, -4.3),
  the torso on that house's step 25.3 s in). Over the round: `old` 4 of 8
  runs of that house, `count` 1 of 8.
- **Turns on the spot in the houses**: 7.55 a run with `count`, 6.65 with
  `old`, more in 9 of the 10 houses (sign test p = 0.021); `turn_s`,
  `time_s`, `near_min` and `close` do not differ (p 0.34 to 0.75). Under
  ROS 1 (`r5pc`) it was 6.95 next to 6.55, more in 5 houses and fewer in 3
  (p = 0.73); both together +0.5 a run, more in 6 and fewer in 2
  (p = 0.29). One measure of ten at p = 0.02 in one of two benches: put
  down, not concluded from. If it is real it is a turn more in two runs,
  at no cost in time or room that these runs show.
- **The clause "the guard is late in a run"** was written for the mouth,
  where the lateness was 0.7 to 1.7 s or no command at all, and holds
  there. By its letter it failed: one turn in `r5sf` and one in `r5sc`
  with `count` got its first changed command after 0.3 s, and one in
  `r5sc` with `old` after 1.2 s. ROS 1 has the same in the same benches
  (`r5pf`: one after 0.3 s with `count`; `r5pc`: 0.8 s with `count`, 0.3 s
  and one never with `old`), 4 of 126 turns there and 3 of 136 here, so
  it is not the transport. What it is was not looked into.

**Verdict**, by the five rules of step 7:

1. The measure moved: the last leg's route led through the corridor (for
   7.8 to 8.9 s, a bench's mean) in 63 of 64 runs with `old` (the one: the
   T1 that fell before the leg) and in 0 of 88 with `count`, both robots,
   both ROS (`r5p`, `r5pt`, `r5r`, `r5s`, `r5sk`, `r5st`).
2. The prediction of the third variant held under ROS 1; under ROS 2 it
   failed once (`r5qj`), for a reason outside the rule (the terrain map
   did not arrive), and held when that was repaired, but for the letter of
   the clause above.
3. Nothing else got worse that the runs can show: leg 7 through the
   corridor in every run of both robots, exploration's `coverage` and
   `time_s` unchanged, the T1's falls at the rate of `old`. Two small
   things are worse or may be: the Lite3 turns at the mouth with 1 to 2 cm
   less room (real, p = 0.017), and a turn more in the generated houses
   under ROS 2 (not settled).
4. The fall was 1 of 15 under ROS 2: 48 missions there without it (and
   the 20 of `r5p` under ROS 1, where no run has shown it with either
   rule).
5. The whole test script (`./scripts/run_local_tests.sh`, 2026-12-11,
   35 min): 38 of 38 passed, under ROS 1 and ROS 2.

Kept: the count, 40 maps each way, in `cmu_waypoint_router.py`; and
`newest=True` for the terrain map in the router and the turn guard, which
is a repair of the port and not of the rule.

**What the fault was, in the end**: two things in a row. The router's
rule forgot the corridor's wall and sent the last leg's first route
through the corridor in every run, under both ROS; the Lite3 walked to the
corridor's mouth and the turn guard turned it back there. Under ROS 2 the
guard got one terrain map in 16 and was late or silent in some runs, and
then the Lite3 walked in and up the steps. Either repair alone removes the
fall in these runs (`r5r` with `old`: 0 of 12); the route through a wall
is wrong under both.

**Open**

- The walk to the corridor's mouth: with the route right from the start
  the Lite3 still arrives there and turns with 0.40 m of room. Round 4's
  "walk into a turn"; the CMU planner's path choice, not the router's.
- The T1's fall going down the steps, 7 of 84 runs in this round.
- House 5's step.
- The other subscriptions to clouds with `sensor=True` (the lite planner,
  the frontier explorer, the console) were not counted for loss; neither
  was why four simulators at a time lost fewer terrain maps than one.

**Skill**

- `turns.py` prints how soon the turn guard's first changed command came.
  The event: `r5qj` failed its prediction, and what was different in its
  runs (the guard 0.7 to 1.7 s late, or silent, in 7 of 24) was found by
  hand with three scratch scripts over a morning. The line was then
  corrected on this round's data: a turn of less than 0.5 s that nothing
  changed is not counted (a 0.1 s one in `r5sk` read "not at all"), and
  the limit is 2 cm under `--room`, because the table measures to the
  simulator's shapes and the guard to its points (turns at 0.49 m read
  "not at all" in `r5sf`, 9 with `count`). With it: `r5p` 40 of 40 in
  time, `r5r` 25 of 25, `r5s` 27 of 27, `r5sk` 28 of 28; `r5qj` 27, of
  which 4 later and 2 not at all.
- SKILL.md, "Before a round": the check of `--jobs` includes the round's
  own measure and is made again under another ROS; and "a node decides
  from what reaches it". The events: `r5q1` (3 runs one at a time) was
  compared on `time_s` and `track_m` only and passed, while the fault's
  rate differed; and the belief "one file, so ROS 2 can differ only by
  chance" stood in docs/QUADRUPED.md for a day and was false.
- SKILL.md names `--ros2` and `legs.py`, which the round used and the
  guide did not have.
- [FINDINGS.md](FINDINGS.md) is new: what the rounds established, moved
  out of SKILL.md, which was at 299 of its 300 lines with three facts to
  add. Step 8 writes there.
