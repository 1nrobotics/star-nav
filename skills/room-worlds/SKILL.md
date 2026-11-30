---
name: room-worlds
description: Generate furnished houses (rooms, doors, furniture, a ramp and steps) for the walking robots in the MuJoCo simulator, check that a robot can reach every part of them, and measure frontier exploration over many seeds. Use it to get a new indoor test world, to see how a change to the legged stack (Lite3, T1, the CMU planner, the frontier explorer) does in houses it was not tuned on, or to change the generator itself.
---

# Room worlds

`--world rooms --seed N` gives the simulator a generated house: one seed, one
house, the same for every robot. The generator is
`mujoco_sim/star_nav_mujoco/rooms.py` (Python and numpy, no ROS). The fixed
house of the smoke tests (`--world house`, `house.py`) is a different world
and does not change.

This is for the `legged` robots (Lite3 and T1, the CMU planner). Say which of
the two a result is for. The quadrotor (`aerial`) can be started in a
generated house, but nothing here measures it.

Use it to:

- get a house to look at or to drive a robot through (steps 1 and 3),
- measure a change over houses nobody tuned it on (step 4),
- change what the generator builds (last section).

Do not use it as a test step: `./scripts/run_local_tests.sh` stays on the
fixed house, whose results are comparable from one change to the next. The
waypoint mission (`lite3_smoke.test`, `t1_smoke.test`) does not run in
generated houses: its lawnmower rows would cross walls.

Every command below runs from the repository root and prints one line of
JSON on stdout. Steps 1 and 2 need `./scripts/setup_mujoco_env.sh` only;
steps 3 and 4 need what the `legged` test steps need
([docs/TESTING.md](../../docs/TESTING.md#procedure)).

## 1. Generate a house and look at it

```bash
skills/room-worlds/scripts/generate.sh --seed 7
skills/room-worlds/scripts/generate.sh --seed 7 --ascii
skills/room-worlds/scripts/generate.sh --seed 7 --png /tmp/house7.png
```

Done when the JSON has `"check": {…, "ok": true}`. What to read in it:

| Field | Meaning |
|---|---|
| `rooms` | Kind and floor area of each room |
| `doors` | Width of each door, m (1.2 at least) |
| `furniture` | Pieces by kind |
| `terrain` | The corridor with the ramp and the steps: room, direction, rise, risers; `null` when the house has none |
| `removed` | Pieces taken out again to make the house pass its check (0 nearly always) |
| `attempt` | Layouts thrown away before this one (0 nearly always) |
| `check` | `unreached_m2` must be 0; `rooms` and `doors` must be all of them; `terrain.around`: there is a way round the corridor |

`--full` adds every footprint (rooms, doors, furniture) in metres: the ground
truth of the house. `--ascii` draws it as text instead; the `--png` drawing
is from above, 50 pixels a metre, doors yellow, the start a cross.

Options that shape the house (the simulator takes the same ones):

| Option | Default | |
|---|---|---|
| `--rooms-size X Y` | 11 11 | Plot, m. 11 x 11 fits the launch files' exploration area |
| `--rooms-count MIN MAX` | 2 4 | Rooms; a plot gets as many as fit |
| `--clutter C` | 0.5 | Furniture: 0 none, 1 about a piece per 4 m2 |
| `--no-terrain` | | No ramp and steps. The rooms and doors of a seed stay; the furniture is placed anew |

## 2. Check a range of seeds

After any change to the generator, and before trusting a new combination of
options:

```bash
skills/room-worlds/scripts/generate.sh --seeds 1-200
skills/room-worlds/scripts/generate.sh --seeds 1-200 --clutter 1
```

Done when `"ok"` equals `"seeds"` and `"failed"` is empty (exit code 0).
`repaired` and `retried` list the seeds that needed furniture removed or a
new layout; a few are fine, many mean a rule and the check disagree. Then
the unit tests:

```bash
cd mujoco_sim && .venv/bin/python -m pytest -q tests/test_rooms.py
```

## 3. Run a robot in one house

```bash
roslaunch star_nav_bringup exploration_lite3.launch world:=rooms seed:=7 explore:=frontier use_rviz:=true
rostopic pub -1 /exploration/trigger geometry_msgs/PoseStamped "{}"    # in a second terminal
```

`exploration_t1.launch` is the same with the T1. `sim_args:="--clutter 0.8"`
passes the options of step 1. The simulator logs the house it built
(`generated house: {…}`, the JSON of step 1). As a test with a verdict:

```bash
rostest star_nav_bringup frontier_smoke.test world:=rooms seed:=7            # Lite3
rostest star_nav_bringup frontier_smoke.test world:=rooms seed:=7 robot:=t1
```

Done when rostest reports `RESULT: SUCCESS`. The checks are those of the
`frontier` step ([docs/TESTING.md](../../docs/TESTING.md#frontier-exploration)).
Run this way, the coverage counts the floor under the furniture too, which
no lidar sees: a house with a bed can stay under 95 % with all of its open
floor mapped. Step 4 leaves the furniture out.

## 4. Measure over many houses

```bash
skills/room-worlds/scripts/explore.py --seeds 1-10
skills/room-worlds/scripts/explore.py --seeds 1-10 --robot t1
```

One run of the test of step 3 per seed, about a minute and a half each with
the Lite3. The coverage is that of the floor without the furniture's
footprints, which the script takes from the house's plan (`not_counted` of
the test). A line per finished run goes to stderr; the last line on stdout
is the result:

```json
{"world": "rooms", "robot": "lite3", "sim_args": "", "runs": 10, "passed": 9,
 "failed": [{"seed": 2, "run": 1, "why": "386 != 0 : the robot collided with an obstacle"}],
 "coverage": {"min": 0.966, "mean": 0.996, "max": 1.0}, "time_s": {"min": 48, "mean": 69.4, "max": 99},
 "track_m": {"min": 18.2, "mean": 27.7, "max": 46.5}, "contacts": 1, "logs": "/tmp/star_nav_tests/rooms",
 "each": [{"seed": 1, "run": 1, "passed": true, "house": {"rooms": 3, "furniture": 15, "steps": 3},
           "frontiers": 8, "coverage": 0.999, "free_m2": 107.7, "time_s": 52, "track_m": 18.2,
           "home_m": 0.26, "problems": 0, "contacts": 0}, …]}
```

(Wrapped here; the real one is one line.) `contacts` counts the runs with a
contact; a run's own `contacts` is the simulator's count of steps in
contact. A failed run's record has `why` and `log`.

Done when it has run every seed (exit code 0 or 1; 2 means nothing could
run, and `error` says what is missing). `failed` gives each failed run's
seed and the reason: the simulator's line when the robot fell, else the
test's own words.

A house that failed once: read its log, then `--seeds 8 --repeat 5` runs
that house five times and shows how often the fault comes. One failed run
does not say whether it is the house or chance.

To compare two versions of the code, run both on the same seeds and compare
seed by seed: houses differ more than versions do. Runs of one house differ
too (the timing between the simulator and ROS changes from run to run):
of 4 runs of house 10 the Lite3 fell in 1.

What the first runs showed (2026-11-30, houses 1 to 10): the Lite3 passed 9
of 10 and the T1 9 of 10. The failures were a fall where a route went up
the corridor's steps (both robots, house 10; the Lite3 in house 8 too) and
the Lite3 touching a door's jamb or a bed's corner in a turn. Both are
faults of the robots that the fixed house shows seldom or not at all; the
robots' pages have the runs.

## Reading a failed run

A failure is a finding about one robot type in one house, not yet a fault of
the generator. Read the run's log (`log` in the run's record)
before running it again, as [docs/TESTING.md](../../docs/TESTING.md#failures-that-do-not-happen-every-time)
asks, and draw the house (`--seed N --png`).

| `failed` says | Look at |
|---|---|
| `lite3 fell at t=…`, `t1 fell at t=…` | Where (`body at` in that line, against `terrain.rect` of `--full`): in the corridor it is the steps, a known fault of both robots ([docs/QUADRUPED.md](../../docs/QUADRUPED.md), [docs/HUMANOID.md](../../docs/HUMANOID.md)); `--no-terrain` tells the steps and the rest of the house apart |
| `… : the robot collided with an obstacle` | The simulator's `Contact at t=…` line gives the place; `--full` says which piece stands there. Compare with the known contacts in [docs/QUADRUPED.md](../../docs/QUADRUPED.md) |
| `… : map does not cover the place` | `coverage` and the drawing: a part the lidar cannot see (behind tall furniture in a corner, the inside of the corridor when the robot did not go through it) |
| `exploration reported: ['[frontier] TIMEOUT: …']` | The explorer's line: a frontier given up, or the way home not finished, and where |
| `… : did not come back to the start` | `home_m`, and the end of the log |
| `Timed out after … waiting for FINISH state` | Whether the robot stands, turns or walks at the end of the log |

Record the result on the page of the robot it concerns
([docs/QUADRUPED.md](../../docs/QUADRUPED.md), [docs/HUMANOID.md](../../docs/HUMANOID.md)),
with the seeds, so that the run can be repeated.

If the check of step 1 passed and the robot still cannot get somewhere, the
check is too weak for that robot: that is a generator bug. Add the seed to
`tests/test_rooms.py` with the fix.

## Changing the generator

[DESIGN.md](DESIGN.md) says how a house is built and why. The rules to keep:

- One seed, one house. All random numbers come from the plan's own
  generator, and one more or one fewer draw changes the houses of all
  seeds. When houses change, say so in the pull request: results recorded
  by seed stop being repeatable.
- `rooms.py` imports numpy and `house.py` only. No ROS, no MuJoCo
  (`mujoco_sim/` stays free of ROS imports; the tests may use MuJoCo).
- The check works on the geoms, not on the plan: whatever a new piece of
  furniture is made of, the check sees it.
- A gap is closed or at least `min_gap` wide. A piece that leaves a
  narrower gap is the kind of place a planner jams in.
- Steps stay at 7 cm unless a robot's page says it climbs more.
- `--world house` and its XML do not change (the smoke tests depend on it).

A new kind of furniture is one line in `FURNITURE` and a branch in
`_item_geoms`; a new kind of room is an entry in `KINDS`, `_FIRST` and
`_REST`. Then steps 2 and 4.

## Limits

- Rectangular plots, walls along the axes, one floor.
- Steps 3 and 4 are for the default 11 x 11 m: the launch files' exploration
  area and the test's coverage area are that size. Another `--rooms-size`
  needs `exploration_width` and `exploration_height` to match, and has no
  coverage check.
- With the start in the middle, a plot with both sides under about 8.2 m
  stays one room.
- Furniture is boxes, cylinders and tables on legs. Doors are openings: no
  door leaves, no thresholds.
- The house carries no ground-truth map on the wire; `--full` prints it.
- The check is about width, not about a robot's planner or its gait: it
  says a disc of the robot's clearance fits everywhere, not that the robot
  gets there.
- The corridor is open at both ends and nothing tells a planner which way
  is up. A route may go up the steps, which the T1 cannot do. For a
  measurement that is not about the steps, use `--no-terrain`.
- No map is saved. When the coverage is low the record does not say where
  the unknown floor is.
