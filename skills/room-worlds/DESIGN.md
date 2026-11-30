# Room worlds: design

How `mujoco_sim/star_nav_mujoco/rooms.py` builds a house, and why it is
built that way. [SKILL.md](SKILL.md) says how to use it.

## From five steps to one pipeline

The first plan had five steps. Each is still there; what changed is in the
last column.

| Step | First plan | What is built | Why |
|---|---|---|---|
| 1. Layout | Split a rectangle into 2 to 4 rooms, put doors in the walls | Binary splits, a door in every split wall, a second one in half of the walls of 6 m or more | A door per split makes every room reachable by construction, before any check. No wall ends in a doorway; none passes within 1 m of the start |
| 2. Furniture | Place the existing kinds at random with varied sizes | 12 kinds, chosen by the kind of room. A piece stands flush against a wall or at least `min_gap` (1.1 m) from it and from every other piece | Random placement leaves gaps a little narrower than the robot: the place where a local planner jams or scrapes. With the rule a gap is closed or wide, never in between |
| 3. Terrain | An optional corridor with a ramp, a platform and steps | One corridor per house, in either direction along either axis, 2 or 3 risers of 7 cm, the ramp at 12°. It never spans the room: there is a way round | 7 cm is what the Lite3's policy climbs (measured, `house.py`). The way round keeps the house explorable by a robot that cannot climb |
| 4. Check | Flood fill on an inflated occupancy grid | The grid is made from the geoms, not from the plan; a disc of the robot's clearance must reach every free cell, every room and every door, with the corridor closed. A house that fails loses its last pieces until it passes | Checking the geoms catches mistakes in the plan-to-geom code too. Removing pieces keeps the layout, so a repair changes little |
| 5. Entry point | `--world rooms --seed N` | The same, plus a command line without the simulator: print, draw, check a range of seeds | Generating and checking 1,000 houses takes 13 s without MuJoCo or ROS |

## Data flow

```
Config ──generate──▶ Plan ──geoms(wall_height)──▶ geoms ──house.to_xml──▶ MJCF
(seed, size, …)      (rooms, walls, doors,        (boxes, cylinders;        (into the
                      items, terrain)              walk/… for terrain)       scene)
                         │                              │
                         └── describe(): JSON           └── occupancy → inflate → reachable = check
```

- `Config` is frozen. The same `Config` gives the same `Plan`: the random
  generator is `numpy.random.default_rng((seed, attempt))`.
- `Plan` is data: rectangles in metres. `describe(full=True)` is the ground
  truth of the house.
- Geoms use the tuple format and the MJCF writer of `house.py`, so the two
  worlds look alike to the sensors and to the contact rules (`walk/…` geoms
  may be stepped on).
- The robot changes one thing: the height of the walls (Lite3 1.0 m, T1
  1.6 m, as in the fixed house). Footprints are the same, so a seed names
  one house for every robot.

## Order of placement

1. Rooms and doors. The largest room is the living room; the others draw
   their kind.
2. Keep-clear zones: 1 m round the start, a strip on both sides of every
   door.
3. The terrain corridor, in the largest room it fits, with clear floor
   before and beyond it.
4. Furniture, room by room: the room's first pieces (a sofa, a bed, …), then
   draws from the room's list until the count is `clutter × floor / 4 m²`.
   A free-standing piece that finds no place after 8 tries goes against a
   wall instead.
5. The check, and the repair if it fails.

## Where the numbers come from

| Number | Value | From |
|---|---|---|
| `clearance` | 0.45 m | What the frontier explorer keeps clear with the T1 (`obstacles_inflation` 0.35 + 0.1); the Lite3 keeps 0.4 |
| `min_gap` | 1.1 m | More than 2 × `clearance` + 3 grid cells, so the check passes every gap the rule allows |
| Door width | 1.2 to 2.0 m | As above; the fixed house's opening is 2.1 m |
| Riser | 0.07 m | The Lite3 climbs 7 cm, 8 cm sometimes, not 10 cm (`house.py`) |
| Ramp | 12° | The fixed house's ramp is 11.9° |
| Grid | 0.05 m | Half the frontier map's cell |
| Check height | 1.2 m | The T1; a table the Lite3 walks under counts as an obstacle |
| Plot | 11 × 11 m | The fixed house: the launch files' exploration area and the test's coverage area fit |

## What a run measures

`scripts/explore.py` runs `frontier_smoke.test` once per house and keeps the
test's checks (no frontier given up, back at the start, no contact, 95 % of
the floor known). One thing differs from the fixed house, and it comes from
a measurement:

- **The coverage leaves out the furniture's footprints.** The test counts
  the known cells of the floor inside the walls. No lidar sees into a bed
  or a sofa, so their cells stay unknown. In the fixed house the solid
  pieces take 2 % of the floor (the test reads 98.6 %). In generated houses
  the furniture takes 5 to 11 % (mean 8 %, seeds 1 to 200; up to 15 % with
  `--clutter 1`), and it changes from house to house:
  in house 10 the Lite3 mapped all of the open floor and the corridor, and
  the 3.8 m² it did not know all lay under furniture, 2.8 m² of them under
  the bed. The plan knows the footprints, so the script passes them to the
  test (`not_counted`) and the 95 % stay 95 % of what can be seen. The
  test's steps pass no footprints: on the fixed house nothing changes.
- **The corridor is counted.** Its inside can be seen only from its ends or
  from the platform, and it is about 7 % of the floor. Two runs of house 10
  ended with 3.5 m² of floor outside the furniture unknown (96.6 % by this
  count; 93.8 % in a run that still counted the furniture). Where it lay
  was not recorded; the corridor is the likely place. If so it is a result
  about the explorer, which ends when no frontier is left, not about the
  house.

A record carries the house's size (rooms, pieces, steps) next to the run's
numbers, so that results can be sorted by what the house has in it.

## What holds each promise

| Promise | Test in `mujoco_sim/tests/test_rooms.py` |
|---|---|
| One seed, one house, for every robot | `test_a_seed_always_gives_the_same_house`, `test_only_the_walls_differ_between_robots` |
| Every house passes its check | `test_every_house_passes_the_check` (seeds 1 to 60) |
| Doors are wide; no wall ends in one | `test_doors_are_wide_and_no_wall_ends_in_one` |
| A gap is closed or wide | `test_furniture_keeps_the_gap_rule` |
| The check can fail | `test_the_check_finds_a_closed_door_and_a_closed_corner` |
| The corridor is a ramp, a platform and steps | `test_the_corridor_is_a_ramp_a_platform_and_steps_in_all_four_directions` (rays in the compiled scene) |
| The grid is what MuJoCo sees | `test_the_grid_is_made_from_the_geoms` (rays against the grid) |
| The simulator takes it | `test_simulator_builds_a_generated_house` |

## Not done

- **Waypoint missions.** The lawnmower mission's rows cross walls. A mission
  for a generated house would be made from the plan (a point per room).
- **Ground truth on the wire.** The plan is printed and logged, not sent to
  the bridge, so there is no map-accuracy check (the fixed house has none
  either: finding 5 in [docs/SIM_ARCHITECTURE.md](../../docs/SIM_ARCHITECTURE.md)).
- **A corridor with one way through.** Both ends are open, and in house 10
  both robots were led up the steps (the T1 cannot climb them; the fixed
  house's mission goes down them).
- **The explorer's map with the record.** A run with low coverage does not
  say where the unknown floor is.
- **Other shapes.** L-shaped plots, slanted walls, a second floor.
- **Door leaves, thresholds, carpets, glass.**
- **Photorealistic scenes** (Infinigen, ProcTHOR). The planners here read
  lidar geometry; boxes are enough for them, and a generated house costs
  13 ms instead of minutes.
- **The evaluation layer** (item 8 of the plan in
  [docs/SIM_ARCHITECTURE.md](../../docs/SIM_ARCHITECTURE.md)).
  `scripts/explore.py` is its first piece: a world, a seed, a result record.
  Paired comparison of two versions and perturbations are not written.
