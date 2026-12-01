"""What the robots' learned policies share: small networks run in NumPy.

The T1's policy is a few dense layers, so it needs no inference library
(``mlp``); the Lite3's runs in onnxruntime (robots/lite3.py).
"""

from __future__ import annotations

import mujoco
import numpy as np

_DOWN = np.array([0.0, 0.0, -1.0])


def projected_gravity(quat: np.ndarray) -> np.ndarray:
  """Direction of gravity in the frame of a body with world ``quat``."""
  out = np.empty(3)
  mujoco.mju_rotVecQuat(
      out, _DOWN, np.array([quat[0], -quat[1], -quat[2], -quat[3]]))
  return out


def elu(x: np.ndarray) -> np.ndarray:
  return np.where(x > 0, x, np.expm1(np.minimum(x, 0)))


def mlp(layers: list[tuple[np.ndarray, np.ndarray]], x: np.ndarray) -> np.ndarray:
  """Dense layers (weight, bias) with ELU between them."""
  for i, (w, b) in enumerate(layers):
    x = w @ x + b
    if i < len(layers) - 1:
      x = elu(x)
  return x
