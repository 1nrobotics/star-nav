"""What a robot is asked to do.

A planner sends a position setpoint or a velocity. Every robot takes these
two and nothing else. A robot's controller says which of them it follows
(``Controller.accepts`` in ``robots/``); the simulator refuses the other.

A robot with hands (``Robot.hands``) also takes goals for them, from whoever
does the work with them.
"""

from __future__ import annotations

import dataclasses

import numpy as np


@dataclasses.dataclass
class Setpoint:
  """Where to be now (world frame), as a trajectory server publishes it."""

  pos: np.ndarray
  vel: np.ndarray = dataclasses.field(default_factory=lambda: np.zeros(3))
  acc: np.ndarray = dataclasses.field(default_factory=lambda: np.zeros(3))
  yaw: float = 0.0
  yaw_rate: float = 0.0

  @classmethod
  def hover(cls, pos, yaw: float = 0.0) -> 'Setpoint':
    """Stay at ``pos``."""
    return cls(pos=np.asarray(pos, dtype=float).copy(), yaw=yaw)


@dataclasses.dataclass
class Velocity:
  """A body-frame velocity, from a planner that steers the robot itself."""

  twist: np.ndarray  # forward (m/s), sideways (m/s), turn rate (rad/s)


@dataclasses.dataclass
class Hands:
  """Where the fingertips are to be, and how long they take to get there.

  In the world's frame a hand goes to its place and stays there; the robot
  does not walk. With both hands named the body follows them as it must; with
  one the feet stay, and the other hand stays where it is. In the body's frame (on the floor under the body,
  along its heading) the robot carries its hands and walks as it is told; a
  hand that is not named goes back to where it is carried in walking, so a
  goal without poses ends the work.
  """

  poses: dict[str, np.ndarray]  # hand -> 4 x 4: x along the fingers, z up
  seconds: float
  in_world: bool = True
