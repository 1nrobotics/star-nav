# Star Nav

**Open-source autonomous navigation for quadrupeds, humanoids and drones.**

[![Star Nav in 71 seconds: one system, three kinds of robot](site/assets/star-nav-promo-en.jpg)](https://1nrobotics.github.io/star-nav/)

*Watch the 71-second video on the [project page](https://1nrobotics.github.io/star-nav/). Everything in it is simulation.*

## What it does

- **One system, three robots.** The same missions run a DeepRobotics Lite3
  quadruped, a Booster T1 humanoid and a quadrotor.
- **Waypoint missions.** Give it a route and the robot reaches every point
  in turn: under tables, up a ramp, down steps, around obstacles.
- **Autonomous exploration.** No waypoints at all: the robot maps an unknown
  place by itself and returns to where it started.
- **Simulation first.** Every robot runs in MuJoCo physics simulation, and
  every mission is an automated test. The Lite3 completed 65 of 65 house
  missions without touching an obstacle.
- **Command it from a browser.** Start a mission, pick waypoints on the
  map, watch the robot and its camera live, or drive it by hand; a walking
  robot turns but will not walk into an obstacle.
- **Try it in your browser.** Each robot's page has a live simulation,
  nothing to install.
- **Built for coding agents.** The repository is laid out for AI coding
  agents to work in ([AGENTS.md](AGENTS.md), task guides in
  [skills/](skills/README.md)), and one guide improves the planner round by
  round.

## Quick start

Ubuntu 20.04 with ROS. Build the workspace and run a robot in a few commands:
[Getting Started](docs/GETTING_STARTED.md). Or try a robot in your browser
first, on the [quadruped page](https://1nrobotics.github.io/star-nav/quadruped.html#live).

## Status

- Verified in simulation for all three robots. The quadrotor also has a
  hardware branch (`hardware/vk180`); the walking robots are simulation only
  so far.
- Mixed licences inherited from upstream components, including GPLv3 parts:
  see [Licensing Notes](docs/LICENSES.md) before you reuse code.

## Learn more

- [Getting Started](docs/GETTING_STARTED.md): build, run each robot, tests, repository layout
- Robots: [quadruped](docs/QUADRUPED.md), [humanoid](docs/HUMANOID.md), [quadrotor](docs/QUADROTOR.md)
- [Simulation Guide](docs/SIMULATION.md) · [Testing](docs/TESTING.md) · [Hardware Guide](docs/HARDWARE.md)
- [Contributing](CONTRIBUTING.md) · [Citing Star Nav](CITATION.cff) · [Security](SECURITY.md)
