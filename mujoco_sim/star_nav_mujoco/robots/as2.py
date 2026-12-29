"""Unitree AS2 quadruped with an AgileX PiPER arm, moved by one policy.

The robot model and the policy come from Light Origins' lightmanip-deploy
and are downloaded on first use (``star-nav-mujoco --fetch as2``); they are
not part of this repository. The policy and the MJCF are Apache-2.0, the
meshes BSD-3-Clause (Unitree) and MIT (AgileX).

The policy is a whole-body controller: it does not follow a velocity but the
path of the hand over the next 0.4 s, and walks, crouches and leans as far as
the hand needs it. ``Carrot`` makes a base of it: a point on the floor moves
at the commanded velocity and carries the hand along, always at the same
place in front of the body, and the body follows the hand. The observation
is that of ``lightmanip/robots/as2/controller.py``.
"""

from __future__ import annotations

import collections
import functools
import math
import pathlib

import mujoco
import numpy as np

from star_nav_mujoco import assets
from star_nav_mujoco import robots
from star_nav_mujoco import scene
from star_nav_mujoco import tracking
from star_nav_mujoco.assets import MissingAssets

# Pinned upstream revision.
REPO = 'lightorigins/lightmanip-deploy'
COMMIT = '181cea99c23423859fe285442d1ee3e73e0ed516'
MODEL_DIR = 'lightmanip/robots/as2/model'
MODEL_XML = 'as2_piper.xml'
MODEL_SHA256 = '1d3fe7c6f48d8135a3edfead4a39ac742f1bf450456e52ae2fed2eca2ba062e3'
LEGS = ('FL', 'FR', 'RL', 'RR')
MESHES = ('base_link.stl', 'FL_foot.stl', 'FR_foot.stl',
          *(f'{leg}_{part}.stl' for leg in LEGS
            for part in ('hip', 'thigh', 'calf')),
          'piper_base_link.stl', *(f'piper_link{i}.stl' for i in range(1, 7)),
          'flange.stl', 'gripper_base.stl', 'finger.stl')
POLICY_FILE = 'as2_policy.onnx'  # in Git LFS upstream
POLICY_SHA256 = '178c0afe0cf14528d18f0d922db21fccd5d977bb620d0aeb9fcbcc087273fd8e'
LICENSES = ('LICENSE.unitree', 'LICENSE.agilex')

PREFIX = 'as2/'
TRUNK = PREFIX + 'base_link'
CAMERA = PREFIX + 'depth'
HAND = PREFIX + 'tcp_link'  # what the policy moves
STAND_HEIGHT = 0.34  # trunk height when standing (m)
START_HEIGHT = 0.34
TIMESTEP = 0.001  # physics, as upstream
DECIMATION = 20  # policy at 50 Hz

# Joint order of the policy, the pose its scaled actions are added to, and
# the motors' gains and limits (upstream's as2.json).
JOINTS = (*(f'{leg}_{part}_joint' for leg in LEGS
            for part in ('hip', 'thigh', 'calf')),
          *(f'piper_joint{i}' for i in range(1, 7)))
GRIPPER = 'single_gripper'
DEFAULT_POSE = np.array([0.0, 0.8, -1.55] * 4 +
                        [0.0, 1.0472, -1.0472, 0.0, 0.7854, 0.0])
ACTION_SCALE = np.array([0.1461363, 0.1461363, 0.1499820] * 4 +
                        [0.25, 0.5, 0.5, 0.25, 0.25, 0.25])
KP = np.array([102.643886, 102.643886, 150.017987] * 4 + [30.0] * 3 + [15.0] * 3)
KD = np.array([6.534513, 6.534513, 9.550442] * 4 + [2.0] * 3 + [1.0] * 3)
TORQUE_LIMIT = np.array([60.0, 60.0, 90.0] * 4 + [20.0, 20.0, 15.0, 7.0, 5.0, 5.0])

# The policy's input.
AHEAD = 0.05 * np.arange(1, 9)  # when it looks up the hand's path (s from now)
ANCHOR = 25  # policy steps for which the path is given from one measured hand
HISTORY = 50  # policy steps it remembers

# Where the hand is carried: from the point on the floor under the trunk (m),
# and how far it points down (rad).
CARRY = (0.35, 0.0, 0.57)
CARRY_PITCH = math.radians(60)
FOOT_RADIUS = 0.028  # m

CAMERA_POS = (0.33, 0.0, 0.02)
LIDAR_MOUNT = (-0.05, 0.0, 0.22)
# Standing, with the lidar and the arm: length, width, height above the ground
# (m). Walking it is longer: the hand goes up to 0.8 m ahead of the trunk.
SIZE = (0.82, 0.40, 0.90)
# Collision geoms of the legs, named so by attach: touching the ground with
# these is walking, not a collision.
SUPPORT_GEOMS = ('_foot_support', '_calf_support')
HOUSE_WALL_HEIGHT = 1.0


def asset_dir() -> pathlib.Path:
  return assets.directory('as2')


def check_assets(root: pathlib.Path | None = None) -> pathlib.Path:
  root = root or asset_dir()
  missing = [p for p in (root / MODEL_XML, root / POLICY_FILE) if not p.exists()]
  if missing:
    raise MissingAssets(
        f'AS2 files not found in {root}. Download them once with '
        '"star-nav-mujoco --fetch as2" (see mujoco_sim/README.md).')
  try:
    import onnxruntime  # noqa: F401  pylint: disable=g-import-not-at-top,unused-import
  except ImportError as e:
    raise MissingAssets(
        'onnxruntime is not installed; run ./scripts/setup_mujoco_env.sh '
        '--as2 (see mujoco_sim/README.md).') from e
  return root


def fetch(root: pathlib.Path | None = None, log=print) -> pathlib.Path:
  """Downloads the pinned model, meshes and policy into ``root``."""
  root = root or asset_dir()
  raw = f'{assets.github(REPO, COMMIT)}/{MODEL_DIR}'
  log(f'Downloading the AS2 model ({REPO}@{COMMIT[:7]}) to {root}')
  for name in MESHES:
    assets.download(f'{raw}/meshes/{name}', root / 'meshes' / name)
  for name in LICENSES:
    assets.download(f'{raw}/{name}', root / name)
  log(f'Downloading {POLICY_FILE} (25 MB)')
  # A raw link to a file in Git LFS gives its pointer; this gives the file.
  assets.download(f'https://media.githubusercontent.com/media/{REPO}/{COMMIT}/'
                  f'{MODEL_DIR}/{POLICY_FILE}', root / POLICY_FILE, POLICY_SHA256)
  assets.download(f'{raw}/{MODEL_XML}', root / MODEL_XML, MODEL_SHA256)
  (root / 'SOURCE.md').write_text(
      'Downloaded by star_nav_mujoco.robots.as2.fetch; not redistributed.\n\n'
      f'From https://github.com/{REPO}/tree/{COMMIT}/{MODEL_DIR}:\n\n'
      f'- {MODEL_XML}, {POLICY_FILE}: Apache-2.0, Light Origins\n'
      '- meshes/ of the AS2 (base_link and the legs): BSD-3-Clause, Unitree '
      '(LICENSE.unitree)\n'
      '- meshes/ of the arm and the gripper: MIT, AgileX (LICENSE.agilex)\n')
  log(f'AS2: model, {len(MESHES)} meshes and the policy are in {root}')
  return root


def attach(spec: mujoco.MjSpec, start: tuple[float, float], root: pathlib.Path,
           lidar: bool = False) -> None:
  """Adds the AS2, standing at ``start`` (x, y), to ``spec``.

  Its collision geoms move to ``scene.ROBOT_GROUP`` and its meshes to
  ``scene.MARKER_GROUP``, so the onboard sensors do not see the robot. The
  motors keep upstream's form, position actuators: MuJoCo then integrates
  their damping implicitly, which the light joints of the wrist need.
  """
  child = mujoco.MjSpec.from_file(str(root / MODEL_XML))
  trunk = child.body('base_link')
  trunk.add_camera(name='depth', pos=CAMERA_POS, xyaxes=[0, -1, 0, 0, 0, 1],
                   fovy=scene.CAM_FOVY,
                   resolution=[scene.CAM_WIDTH, scene.CAM_HEIGHT])
  for geom in child.geoms:
    if geom.conaffinity or geom.contype:
      geom.group = scene.ROBOT_GROUP
    else:
      geom.group = scene.MARKER_GROUP
  for leg in LEGS:
    for part in ('foot', 'calf'):
      solid = [g for g in child.body(f'{leg}_{part}').geoms
               if g.contype or g.conaffinity]
      for i, geom in enumerate(solid):
        geom.name = f'{leg}_{i}_{part}_support'
  for name, kp, kd, limit in zip(JOINTS, KP, KD, TORQUE_LIMIT, strict=True):
    motor = child.actuator(name)
    motor.gainprm[0] = kp
    motor.biasprm[1:3] = [-kp, -kd]
    motor.forcelimited = True
    motor.forcerange = [-limit, limit]
  if lidar:
    trunk.add_geom(name='lidar', type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                   pos=LIDAR_MOUNT[:2] + (LIDAR_MOUNT[2] - 0.03,),
                   size=[0.035, 0.02, 0], rgba=[0.2, 0.25, 0.3, 1],
                   contype=0, conaffinity=0, group=scene.MARKER_GROUP)
  # Upstream's contacts.
  spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
  spec.option.impratio = 10
  frame = spec.worldbody.add_frame(pos=[start[0], start[1], 0.0])
  frame.attach_body(trunk, PREFIX, '')


class Carrot:
  """A point on the floor that moves at the commanded velocity.

  The body trails it, and trails more the harder a command is to follow; a
  hand carried exactly above the point would be reached with the arm alone.
  So the hand is put farther ahead by the error, times ``PULL`` in place
  and ``LEAD`` in heading. The point waits for a body that falls behind
  more than ``LEASH``.
  """

  PULL = 2.0
  LEAD = 2.0
  LEASH = 0.15  # m
  LEASH_YAW = 0.8  # rad
  SPEED_UP = (1.0, 1.0, 2.0)  # m/s^2, m/s^2, rad/s^2
  RISE_TIME = 0.3  # s, over which the ground's height is averaged

  def __init__(self, base, ground: float):
    self.x, self.y, self.yaw = base
    self.ground = ground
    self._twist = np.zeros(3)

  def step(self, twist, base, ground: float, dt: float) -> None:
    """Moves on by ``dt``; ``base`` is the body's x, y and heading."""
    most = np.array(self.SPEED_UP) * dt
    self._twist = self._twist + np.clip(twist - self._twist, -most, most)
    here = self._pose(dt)
    away = np.array(here[:2]) - base[:2]
    away *= min(1.0, self.LEASH / max(float(np.hypot(*away)), 1e-9))
    turn = math.remainder(here[2] - base[2], 2.0 * math.pi)
    turn = min(max(turn, -self.LEASH_YAW), self.LEASH_YAW)
    self.x, self.y = base[0] + away[0], base[1] + away[1]
    self.yaw = base[2] + turn
    self._error = (*away, turn)
    self.ground += (ground - self.ground) * dt / self.RISE_TIME

  def _pose(self, t: float):
    fwd, side, turn = self._twist
    mid = self.yaw + 0.5 * turn * t
    c, s = math.cos(mid), math.sin(mid)
    return (self.x + (c * fwd - s * side) * t,
            self.y + (s * fwd + c * side) * t, self.yaw + turn * t)

  def frame(self, t: float) -> np.ndarray:
    """The level frame (4 x 4) that carries the hand, ``t`` seconds on."""
    x, y, yaw = self._pose(t)
    x += self.PULL * self._error[0]
    y += self.PULL * self._error[1]
    yaw += self.LEAD * self._error[2]
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, self.ground],
                     [0, 0, 0, 1.0]])


class Locomotion:
  """Implements ``robots.Locomotion`` with the whole-body policy."""

  def __init__(self, model: mujoco.MjModel, data: mujoco.MjData,
               root: pathlib.Path | None = None):
    import onnxruntime  # pylint: disable=g-import-not-at-top

    opts = onnxruntime.SessionOptions()
    opts.intra_op_num_threads = 1
    self._policy = onnxruntime.InferenceSession(
        str((root or asset_dir()) / POLICY_FILE), opts,
        providers=['CPUExecutionProvider'])
    self.data = data
    self._motors = np.array([model.actuator(PREFIX + j).id for j in JOINTS])
    self._gripper = model.actuator(PREFIX + GRIPPER).id
    jids = model.actuator_trnid[self._motors, 0]
    self._qpos, self._qvel = model.jnt_qposadr[jids], model.jnt_dofadr[jids]
    self._trunk, self._hand = model.body(TRUNK).id, model.body(HAND).id
    self._feet = [model.body(f'{PREFIX}{leg}_foot').id for leg in LEGS]
    c, s = math.cos(CARRY_PITCH), math.sin(CARRY_PITCH)
    self.carry = np.array([[c, 0, s, CARRY[0]], [0, 1, 0, CARRY[1]],
                           [-s, 0, c, CARRY[2]], [0, 0, 0, 1]])
    tip = np.eye(4)  # CARRY is the place between the fingertips
    tip[:3, 3] = model.site(PREFIX + 'single_tcp').pos
    self._tool = np.linalg.inv(tip)
    self.twist = np.zeros(3, np.float32)
    self.reset()

  def reset(self) -> None:
    self.data.qpos[self._qpos] = DEFAULT_POSE
    self.data.ctrl[self._motors] = DEFAULT_POSE
    self.data.ctrl[self._gripper] = 0.0
    self._target = DEFAULT_POSE
    self._last = np.zeros(len(JOINTS))
    self._steps = 0
    self._history = None
    self._carrot = None

  @property
  def policy_due(self) -> bool:
    return self._steps % DECIMATION == 0

  def base(self):
    """The trunk's place on the floor and its heading."""
    rot = self.data.xmat[self._trunk]
    return (*self.data.qpos[:2], math.atan2(rot[3], rot[0]))

  def ground(self) -> float:
    """The height of what it stands on, from its feet: the lower half of
    them, as the others may be in the air."""
    feet = np.sort(self.data.xpos[self._feet, 2])
    return float(feet[:2].mean()) - FOOT_RADIUS

  def _path(self) -> np.ndarray:
    """The hand's poses at ``AHEAD``."""
    base = self.base()
    ground = self.ground()
    if self._carrot is None:
      self._carrot = Carrot(base, ground)
    self._carrot.step(self.twist, base, ground, DECIMATION * TIMESTEP)
    return np.array([self._carrot.frame(t) for t in AHEAD]) @ self.carry

  def observation(self) -> np.ndarray:
    d = self.data
    tick = self._steps // DECIMATION
    if tick % ANCHOR == 0:
      hand = np.eye(4)
      hand[:3, :3] = d.xmat[self._hand].reshape(3, 3)
      hand[:3, 3] = d.xpos[self._hand]
      self._anchor = np.linalg.inv(hand)
    goals = self._anchor @ self._path() @ self._tool
    frame = (d.qpos[self._qpos] - DEFAULT_POSE, 0.05 * d.qvel[self._qvel],
             np.clip(self._last, -20, 20), 0.25 * d.qvel[3:6],
             -d.xmat[self._trunk][6:])
    if self._history is None:
      self._history = [collections.deque([t] * HISTORY, HISTORY) for t in frame]
    for past, term in zip(self._history, frame, strict=True):
      past.append(term)
    return np.concatenate(
        [10 * goals[:, :3, 3], 1.5 * goals[:, :2, :3], np.ones(len(goals)),
         tick % ANCHOR * DECIMATION * TIMESTEP, *self._history], axis=None)

  def before_step(self) -> None:
    """Call before every mj_step; the motors follow the policy one step late,
    as upstream."""
    if self.policy_due:
      self.data.ctrl[self._motors] = self._target
      if self._steps == 0:
        mujoco.mj_kinematics(self.data.model, self.data)
      obs = self.observation()[None].astype(np.float32)
      self._last = np.clip(self._policy.run(None, {'obs': obs})[0][0], -100, 100)
      self._target = DEFAULT_POSE + ACTION_SCALE * self._last
    self._steps += 1


class As2(robots.GroundRobot):
  name = 'as2'
  title = 'AS2'
  type = 'legged'
  # Not the middle of the house, a passage of 1.1 m: too narrow for a turn.
  start = (0.0, 4.0, STAND_HEIGHT)
  body = TRUNK
  camera = CAMERA
  timestep = TIMESTEP
  size = SIZE
  stand_height = STAND_HEIGHT
  start_height = START_HEIGHT
  support_geoms = SUPPORT_GEOMS
  lidar_mount = LIDAR_MOUNT
  lidar_vfov = (-30.0, 52.0)
  # Slower than the other robots: at 0.8 m/s it fell in some of the runs.
  tracker = staticmethod(
      functools.partial(tracking.Holonomic, max_speed=0.6))
  house_wall_height = HOUSE_WALL_HEIGHT
  check_assets = staticmethod(check_assets)
  fetch = staticmethod(fetch)
  attach = staticmethod(attach)
  locomotion = Locomotion


ROBOT = As2()
