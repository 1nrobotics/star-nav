# Bar relay: four robots hand a bar on, with geometry

An experiment, not part of the navigation stack: nothing in Star Nav imports it.
Two YAM arms, a Unitree G1 and a Unitree AS2 pass a bar from hand to hand in
MuJoCo. The robots, their controllers and the relay are those of
[lightmanip-deploy](https://github.com/lightorigins/lightmanip-deploy)
(Apache-2.0), where a cloud API moves the hand that takes the bar. Here
`relay_geometry.py` computes that motion instead; no API is called and no key
is needed. It is a first step to robots that walk somewhere and then use their
hands ([issue #58](https://github.com/1nrobotics/star-nav/issues/58)).

**It uses the simulator's truth**: the bar's pose (with a random error added in
each try) and which bodies touch the bar. It shows what the motion can do and
nothing about seeing.

## Run it

Needs `git-lfs`, [`uv`](https://docs.astral.sh/uv/) and `ffmpeg`. From the root of this repository:

```bash
export RELAY="$PWD/mujoco_sim/experiments/bar_relay"
git lfs install
git clone https://github.com/lightorigins/lightmanip-deploy ~/lightmanip-deploy
cd ~/lightmanip-deploy && git checkout 181cea9 && git lfs pull
export MUJOCO_GL=egl   # without a screen; osmesa if there is no EGL

uv run python "$RELAY/relay_geometry.py" --layouts 0-19 --error 10 --out runs/10.jsonl --keep runs/rec
uv run python "$RELAY/relay_video.py" runs/rec/0_10.npz runs/relay.mp4
uv run --with scipy python "$RELAY/relay_check.py" runs/rec/0_10.npz --every 3   # about 5 minutes for a recording
uv run python "$RELAY/drive_base.py" as2
uv run python "$RELAY/stand_off.py" as2 --offset 0 -0.5 30
```

It has its own environment: lightmanip-deploy pins MuJoCo 3.11.0, and
`mujoco_sim` uses 4.0.1.

| File | What it does |
|---|---|
| `relay_geometry.py` | The relay; one JSON line for each layout with every try's measurements |
| `relay_check.py` | How deep the robots' meshes go into the bar, the bench and each other |
| `relay_video.py` | A video of a recording |
| `drive_base.py` | Whether the G1's and the AS2's controllers can be driven as a base |
| `stand_off.py` | How far from its place the G1 or the AS2 may stand |

## How the hand takes the bar

It keeps the direction in which it waits, turns its jaw square to the bar, comes
in a straight line from 80 mm away, and closes 35 mm from the bar's free end.
The giver lets go when both fingers of the taker touch the bar.

The G1's and the AS2's hands do not settle on a goal, since they follow the
whole body. The AS2's stopped 8 to 14 mm beside it, gripped the bar too near its
end, and dropped it in 8 of 12 layouts. So a walking robot measures how far its
hand is from the goal, aims past the goal by as much, and comes again, twice at
most. A gap over 20 mm is left alone: that hand is pressed against something.

## Results

Layouts 0 to 19, 2026-12-29; the tuning used layouts from 100 on. A cell is
successful tries of all tries.

| Error of the bar's place (each axis, 1 sigma) | Arrived | Median time | Bench to left | Left to right | Right to G1 | G1 to AS2 |
|---|---|---|---|---|---|---|
| 0 mm | 20 of 20 | 37 s | 20/20 | 20/20 | 20/20 | 20/20 |
| 10 mm | 20 of 20 | 37 s | 20/20 | 20/20 | 20/21 | 20/20 |
| 20 mm | 20 of 20 | 52.5 s | 21/25 | 18/25 | 21/32 | 14/21 |

A bar that falls on the bench is taken from there again (also 9/10 by the right
arm and 7/9 by the AS2 at 20 mm), so the relay arrives more often than its tries
succeed. Of the failed tries, about half slipped out of a closed hand and half
missed the bar with one or both fingers.

### Robots go through each other

Only the fingertips and a few other shapes collide in this simulation, so a try
can succeed that a real robot could not do. `relay_check.py` on every third
frame (10 a second) of the 60 recordings; the true maximum may be a little more:

- **The two YAM grippers overlap in the hand-over**: 5.3 to 6.8 mm in all 20
  runs without an error, up to 11.7 mm in 12 of 20 at 10 mm and in 9 of 20 at
  20 mm. They would touch on real arms.
- **The G1's hand and the right arm's wrist camera**: 21.5 mm in one run
  (layout 3, 10 mm), in a second try with the bar held differently. The approach
  does not look where the giver's hand is.
- **The G1's palm in the bar**: up to 19.6 mm, in three runs.
- 4 of the 60 runs have an overlap of more than 10 mm.
- Legs and trunk against the bench: up to 6.5 mm. Hands against it: under 1 mm.

### The walking robots as a base

- **They can be driven.** With the hands' path moved as a velocity would carry
  it, both walked 3 to 4 m at 0.3, 0.5 and 0.8 m/s without a fall, the hand
  behind its path by 5 to 9 mm (G1) and 16 to 44 mm (AS2) in the median. Turning
  on the spot does not follow: asked for 157 degrees, the G1's pelvis turned 78
  and the AS2's trunk 101. One run of each.
- **They need no precise place to stand.** They step to where the hand has to
  be: the AS2 took the bar standing up to 1 m farther away or turned by 30
  degrees, the G1 up to 0.5 m or 30 degrees; 24 of 24 runs (12 offsets, 2
  layouts each), all at the first try. The hand's goal was exact in the world's frame; on a real robot the
  error of the localization adds to it.
- **MuJoCo 4.0.1 runs the relay too** (4 of 4 layouts) with one change in
  lightmanip-deploy: the `data` of `add_equality` in `robots/g1/__init__.py` needs
  12 values there, not 11.
