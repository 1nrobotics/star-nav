"""Unitree G1 humanoid with two Dex1-1 grippers, moved by one policy.

The robot model and the policy come from Light Origins' lightmanip-deploy
and are downloaded on first use (``star-nav-mujoco --fetch g1``); they are
not part of this repository. The policy is Apache-2.0, Unitree's model and
meshes are BSD-3-Clause.

The policy is a whole-body controller: it takes the path of both palms, one
second back and one ahead, and steps, bends and kneels as far as they need
it. ``Locomotion`` gives it one of two paths: the palms carried along by a
point that moves at the commanded velocity (``carrot.Carrot``), or, for work
with the hands, a path in the world (``reach``). The model and the
observation are those of ``lightmanip/robots/g1``.
"""

from __future__ import annotations

import collections
import functools
import json
import math
import pathlib

import mujoco
import numpy as np

from star_nav_mujoco import assets
from star_nav_mujoco import carrot
from star_nav_mujoco import commands
from star_nav_mujoco import robots
from star_nav_mujoco import scene
from star_nav_mujoco import tracking
from star_nav_mujoco.assets import MissingAssets

# Pinned upstream revision.
REPO = 'lightorigins/lightmanip-deploy'
COMMIT = '181cea99c23423859fe285442d1ee3e73e0ed516'
MODEL_DIR = 'lightmanip/robots/g1/model'
BODY_XML = 'unitree/g1_29dof_rev_1_0.xml'
GRIPPER_XML = 'unitree/dex1.xml'
GAINS_FILE = 'g1.json'  # gains, standing pose and dimensions
POLICY_FILE = 'g1_whole_body.onnx'  # in Git LFS upstream
SHA256 = {
    GAINS_FILE: '5f3ba86cc1f74c68e59e3dba9ade9062688b34df8155abfa9b9670a6478f60d9',
    BODY_XML: '165fa7a5275745e45fa25e1bc78010c1055d81bb81c013b3c7bc8b9347a3b9c3',
    GRIPPER_XML: '60459b7666d46220f2085720fe176dd6b858392a851b9661ccae1a5f539cc84c',
    POLICY_FILE: 'c9c88350fbfa0dc89e0621d9df9e9c72c99fe19cabc216a58b282784b14ee97d',
}
SIDES = ('left', 'right')
MESHES = ('Dex1_base_link', 'Dex1_finger_link_1', 'Dex1_finger_link_2',
          'head_link', 'logo_link', 'pelvis', 'pelvis_contour_link',
          'torso_link_rev_1_0', 'waist_roll_link_rev_1_0',
          'waist_yaw_link_rev_1_0',
          *(f'{side}_{part}_link' for side in SIDES for part in (
              'ankle_pitch', 'ankle_roll', 'elbow', 'hip_pitch', 'hip_roll',
              'hip_yaw', 'knee', 'shoulder_pitch', 'shoulder_roll',
              'shoulder_yaw', 'wrist_pitch', 'wrist_roll', 'wrist_yaw')))

PREFIX = 'g1/'
TRUNK = PREFIX + 'pelvis'
CAMERA = PREFIX + 'depth'
STAND_HEIGHT = 0.757  # pelvis height when standing (m)
START_HEIGHT = 0.7574
TIMESTEP = 0.001  # physics, as upstream
DECIMATION = 20  # policy at 50 Hz
DELAY = 10  # physics steps from the policy to the motors
LEG, ARM = (88, 139, 88, 139, 50, 50), (25, 25, 25, 25, 25, 5, 5)
TORQUE_LIMIT = (*LEG, *LEG, 88, 50, 50, *ARM, *ARM)  # N m
CLOSED, OPEN = -0.02, 0.0245  # finger joints, shut and wide open (m)
FINGER_SPEED = 0.065  # m/s
PADS_APART = 0.0458  # m between the pads with both finger joints at 0
GRIP_FORCE = 40.0  # N, the gripper's motor

# When the policy looks up the palms' path (s from now), and how far back
# (policy steps ago).
AHEAD = np.r_[0, 0.02 * np.arange(1, 22, 2), 0.1 * np.arange(1, 11)]
PAST = np.arange(50, -1, -5)
ACTIVE, TRIPPED = 0, 2  # the policy's modes

# Where the right palm is carried: from the point on the floor under the
# pelvis (m), and its attitude (w, x, y, z); the left one in its mirror image.
# Beside the body, upstream's place to rest: with the hands in front, 0.3 m
# ahead, the fingers touch the walls when it turns in a passage of 1.1 m.
CARRY = (0.160, -0.254, 0.650), (0.8026, -0.0850, 0.5845, -0.0810)
SETTLE = 2.0  # s from the standing pose to there

CAMERA_POS = (0.0576, 0.0175, 0.4299)  # of the RealSense, in the torso
LIDAR_MOUNT = (0.0, 0.0, 0.60)  # on the head, in the pelvis's frame
# Standing with its hands beside it, and the lidar: length, width, height
# above the ground (m)
SIZE = (0.29, 0.63, 1.37)
SUPPORT_GEOMS = ('_sole',)


def asset_dir() -> pathlib.Path:
  return assets.directory('g1')


def check_assets(root: pathlib.Path | None = None) -> pathlib.Path:
  root = root or asset_dir()
  missing = [p for p in SHA256 if not (root / p).exists()]
  if missing:
    raise MissingAssets(
        f'G1 files not found in {root}. Download them once with '
        '"star-nav-mujoco --fetch g1" (see mujoco_sim/README.md).')
  try:
    import onnxruntime  # noqa: F401  pylint: disable=g-import-not-at-top,unused-import
  except ImportError as e:
    raise MissingAssets(
        'onnxruntime is not installed; run ./scripts/setup_mujoco_env.sh '
        '--g1 (see mujoco_sim/README.md).') from e
  return root


def fetch(root: pathlib.Path | None = None, log=print) -> pathlib.Path:
  """Downloads the pinned model, meshes and policy into ``root``."""
  root = root or asset_dir()
  raw = f'{assets.github(REPO, COMMIT)}/{MODEL_DIR}'
  log(f'Downloading the G1 model ({REPO}@{COMMIT[:7]}) to {root}')
  for name in MESHES:
    path = f'unitree/meshes/{name}.STL'
    assets.download(f'{raw}/{path}', root / path)
  assets.download(f'{raw}/unitree/LICENSE', root / 'unitree/LICENSE')
  for path in (GAINS_FILE, BODY_XML, GRIPPER_XML):
    assets.download(f'{raw}/{path}', root / path, SHA256[path])
  log(f'Downloading {POLICY_FILE} (36 MB)')
  # A raw link to a file in Git LFS gives its pointer; this gives the file.
  assets.download(f'https://media.githubusercontent.com/media/{REPO}/{COMMIT}/'
                  f'{MODEL_DIR}/{POLICY_FILE}', root / POLICY_FILE,
                  SHA256[POLICY_FILE])
  (root / 'SOURCE.md').write_text(
      'Downloaded by star_nav_mujoco.robots.g1.fetch; not redistributed.\n\n'
      f'From https://github.com/{REPO}/tree/{COMMIT}/{MODEL_DIR}:\n\n'
      f'- {POLICY_FILE}, {GAINS_FILE}: Apache-2.0, Light Origins\n'
      '- unitree/: BSD-3-Clause, Unitree (unitree/LICENSE)\n')
  log(f'G1: model, {len(MESHES)} meshes and the policy are in {root}')
  return root


@functools.lru_cache
def _gains(root: pathlib.Path) -> dict:
  return json.loads((root / GAINS_FILE).read_text())


def _gripper(child: mujoco.MjSpec, side: str, root: pathlib.Path) -> None:
  """The Dex1-1 in place of the rubber hand, with pads that grip."""
  i = SIDES.index(side)
  body = _gains(root)
  wrist = child.body(f'{side}_wrist_yaw_link')
  for geom in list(wrist.geoms):
    if geom.meshname == f'{side}_rubber_hand':
      child.delete(geom)
  child.delete(child.mesh(f'{side}_rubber_hand'))
  wrist.mass, wrist.ipos = 0.0885, [0.022, 0.0005, 0.0005]
  wrist.iquat, wrist.inertia = [1, 0, 0, 0], [4.93e-5, 5.97e-5, 3.93e-5]
  dex1 = mujoco.MjSpec.from_file(str(root / GRIPPER_XML))
  wrist.add_frame(pos=[0.0415, 0, 0]).attach_body(dex1.body('base'), f'{side}_', '')
  tip = np.add(body['palm_in_wrist'][i], body['tcp_in_palm'][i])
  wrist.add_site(name=f'{side}_tcp', pos=tip, rgba=[0, 0, 0, 0])
  for finger, y in (1, -0.0249), (2, 0.0249):
    name = f'{side}_finger_{finger}'
    child.body(name).add_geom(
        name=f'{name}_pad', type=mujoco.mjtGeom.mjGEOM_BOX,
        size=[0.03, 0.002, 0.012], pos=[0.1117, y, 0], rgba=[0, 0, 0, 0],
        friction=[1.2, 0.03, 0.001], condim=6, mass=0.001)
    child.joint(name).armature = 0.1
  # One motor moves both fingers.
  child.add_equality(type=mujoco.mjtEq.mjEQ_JOINT, name1=f'{side}_finger_2',
                     name2=f'{side}_finger_1', objtype=mujoco.mjtObj.mjOBJ_JOINT,
                     data=[0, 1] + [0] * 10)


def _motor(child, name, joint, kp, kd, limit) -> None:
  motor = child.add_actuator(name=name, target=joint,
                             trntype=mujoco.mjtTrn.mjTRN_JOINT)
  motor.set_to_position(kp=kp, kv=kd)
  motor.forcelimited, motor.forcerange = True, [-limit, limit]


def attach(spec: mujoco.MjSpec, start: tuple[float, float], root: pathlib.Path,
           lidar: bool = False) -> None:
  """Adds the G1 with its grippers, standing at ``start`` (x, y), to ``spec``.

  Its collision geoms move to ``scene.ROBOT_GROUP`` and its meshes to
  ``scene.MARKER_GROUP``, so the onboard sensors do not see the robot. The
  motors are position actuators, as upstream: MuJoCo integrates their damping
  implicitly.
  """
  child = mujoco.MjSpec.from_file(str(root / BODY_XML))
  for item in [*child.lights, *child.textures, *child.materials,
               *child.actuators, child.geom('floor')]:
    child.delete(item)
  for side in SIDES:
    _gripper(child, side, root)
    solid = [g for g in child.body(f'{side}_ankle_roll_link').geoms
             if g.type == mujoco.mjtGeom.mjGEOM_SPHERE]
    for i, geom in enumerate(solid):
      geom.name = f'{side}_{i}_sole'
  for name, rgba in (('g1_dark', [0.09, 0.09, 0.10, 1]),
                     ('g1_silver', [0.72, 0.73, 0.75, 1])):
    child.add_material(name=name, rgba=rgba, specular=0.5, shininess=0.6)
  for geom in child.geoms:
    if geom.contype or geom.conaffinity:
      geom.group = scene.ROBOT_GROUP
    else:
      geom.group = scene.MARKER_GROUP
      geom.material = 'g1_dark' if geom.rgba[0] < 0.5 else 'g1_silver'
      geom.rgba = [0.5, 0.5, 0.5, 1]  # MuJoCo's default: the material's colour
  body = _gains(root)
  for name, kp, kd, limit in zip(body['joints'], body['kp'], body['kd'],
                                 TORQUE_LIMIT, strict=True):
    joint = child.joint(name)
    joint.armature = kp / (20 * math.pi)**2  # the motor's inertia
    joint.damping, joint.frictionloss = [0.1, 0, 0], 0.05
    _motor(child, name, name, kp, kd, limit)
  for side in SIDES:
    _motor(child, f'{side}_gripper', f'{side}_finger_1', 2000, 100, GRIP_FORCE)
  pelvis, torso = child.body('pelvis'), child.body('torso_link')
  torso.add_camera(name='depth', pos=CAMERA_POS, xyaxes=[0, -1, 0, 0, 0, 1],
                   fovy=scene.CAM_FOVY,
                   resolution=[scene.CAM_WIDTH, scene.CAM_HEIGHT])
  if lidar:
    pelvis.add_geom(name='lidar', type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                    pos=LIDAR_MOUNT[:2] + (LIDAR_MOUNT[2] - 0.03,),
                    size=[0.035, 0.02, 0], rgba=[0.2, 0.25, 0.3, 1], mass=0,
                    contype=0, conaffinity=0, group=scene.MARKER_GROUP)
  pelvis.pos = [0, 0, START_HEIGHT]
  # Upstream's contacts.
  spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
  spec.option.impratio = 10
  spec.option.noslip_iterations = 2
  frame = spec.worldbody.add_frame(pos=[start[0], start[1], 0.0])
  frame.attach_body(pelvis, PREFIX, '')


def pose(rotation, position) -> np.ndarray:
  out = np.eye(4)
  out[:3, :3], out[:3, 3] = rotation, position
  return out


def carried() -> np.ndarray:
  """Both palms as they are carried, from the point on the floor."""
  (x, y, z), quat = CARRY
  right = np.empty(9)
  mujoco.mju_quat2Mat(right, np.array(quat) / np.linalg.norm(quat))
  mirror = np.diag([1.0, -1.0, 1.0])
  right = right.reshape(3, 3)
  return np.stack([pose(mirror @ right @ mirror, [x, -y, z]),
                   pose(right, [x, y, z])])


def ease(t):
  """0 to 1, starting and ending at rest."""
  t = np.clip(t, 0.0, 1.0)
  return t**3 * (10 - 15 * t + 6 * t**2)


def blend(a: np.ndarray, b: np.ndarray, share: float) -> np.ndarray:
  """Poses (..., 4, 4) a ``share`` of the way from ``a`` to ``b``."""
  out = (1 - share) * a + share * b
  x = out[..., :3, 0] / np.linalg.norm(out[..., :3, 0], axis=-1, keepdims=True)
  y = out[..., :3, 1] - x * np.sum(x * out[..., :3, 1], axis=-1, keepdims=True)
  y /= np.linalg.norm(y, axis=-1, keepdims=True)
  out[..., :3, :3] = np.stack([x, y, np.cross(x, y)], axis=-1)
  return out


class Glide:
  """Both palms from one place to another, starting and ending at rest."""

  def __init__(self, now: float, start: np.ndarray, goal: np.ndarray,
               seconds: float):
    self.now, self.start, self.goal, self.seconds = now, start, goal, seconds

  def at(self, t: float) -> np.ndarray:
    return blend(self.start, self.goal, ease((t - self.now) / self.seconds))

  @property
  def end(self) -> float:
    return self.now + self.seconds


class Carrot(carrot.Carrot):
  # The palms keep to their path within 2 cm without a pull. With 1.0 the
  # robot rocks back and forth by 15 cm when it is to stop at a place.
  PULL = 0.0
  LEAD = 2.0
  # With 0.15 it can stand 12 cm beside a place for good: the arms reach.
  LEASH = 0.20


class Locomotion:
  """Implements ``robots.Locomotion`` with the whole-body policy.

  ``palms`` is where the palms go, a ``Glide``: from the point that
  ``twist`` moves, or, after ``reach``, in the world.
  """

  def __init__(self, model: mujoco.MjModel, data: mujoco.MjData,
               root: pathlib.Path | None = None):
    import onnxruntime  # pylint: disable=g-import-not-at-top

    root = root or asset_dir()
    body = _gains(root)
    opts = onnxruntime.SessionOptions()
    opts.intra_op_num_threads = 1
    self._policy = onnxruntime.InferenceSession(
        str(root / POLICY_FILE), opts, providers=['CPUExecutionProvider'])
    self.data = data
    self._stand = np.array(body['stand'])
    self._scale = np.array(body['action_scale'])
    self._sole = body['ankle_height']  # of the ankle above the ground
    self._motors = np.array([model.actuator(PREFIX + j).id for j in body['joints']])
    self._grippers = [model.actuator(f'{PREFIX}{s}_gripper').id for s in SIDES]
    jids = model.actuator_trnid[self._motors, 0]
    self._qpos, self._qvel = model.jnt_qposadr[jids], model.jnt_dofadr[jids]
    self._fingers = [model.joint(f'{PREFIX}{s}_finger_{f}').qposadr[0]
                     for s in SIDES for f in (1, 2)]
    self._trunk = model.body(TRUNK).id
    self._wrists = [model.body(f'{PREFIX}{s}_wrist_yaw_link').id for s in SIDES]
    self._ankles = [model.body(f'{PREFIX}{s}_ankle_roll_link').id for s in SIDES]
    self._palm = np.array(body['palm_in_wrist'])
    self.tip = np.tile(np.eye(4), (2, 1, 1))  # between the fingertips, from the palm
    self.tip[:, :3, 3] = body['tcp_in_palm']
    self.twist = np.zeros(3, np.float32)
    self.reset()

  def reset(self) -> None:
    self.data.qpos[self._qpos] = self._stand
    self.data.ctrl[self._motors] = self._stand
    self.data.qpos[self._fingers] = OPEN
    self._opening = np.full(2, OPEN)
    self.data.ctrl[self._grippers] = OPEN
    self._target = self._stand
    self._last = np.zeros(29, np.float32)
    self._state = np.zeros((1, 89))
    self._frames = collections.deque(maxlen=10)
    self._past = collections.deque(maxlen=51)
    self._last_ankles = None
    self._active = False
    self.tripped = False  # the policy gave up following: it only stands
    self._steps = 0
    self._carrot = None
    self.in_world = False
    self.glide = None

  # -- hands -------------------------------------------------------------------

  def grip(self, hand: int, opening: float) -> None:
    """Moves a gripper's pads to ``opening`` m from each other."""
    self._opening[hand] = min(max((opening - PADS_APART) / 2, CLOSED), OPEN)

  def openings(self) -> np.ndarray:
    fingers = self.data.qpos[self._fingers].reshape(2, 2)
    return PADS_APART + fingers.sum(axis=1)

  def tips(self) -> np.ndarray:
    return self.palms() @ self.tip

  def move_hands(self, goal: commands.Hands) -> None:
    palms = self.aims() if goal.in_world else carried()
    for hand, tip in goal.poses.items():
      i = SIDES.index(hand)
      palms[i] = tip @ np.linalg.inv(self.tip[i])
    if goal.in_world:
      self.reach(palms, goal.seconds)
    else:
      self.carry(goal.seconds, palms)

  def palms(self) -> np.ndarray:
    """Where both palms are (2 x 4 x 4)."""
    d = self.data
    out = []
    for body, offset in zip(self._wrists, self._palm):
      rot = d.xmat[body].reshape(3, 3)
      out.append(pose(rot, d.xpos[body] + rot @ offset))
    return np.stack(out)

  def aims(self) -> np.ndarray:
    """Where both palms are told to be now."""
    return self._path(np.zeros(1))[0]

  @property
  def time(self) -> float:
    return self._steps * TIMESTEP

  @property
  def gliding(self) -> bool:
    return self.time < self.glide.end

  def reach(self, palms: np.ndarray, seconds: float) -> None:
    """Moves the palms to poses in the world; the body follows as it must."""
    self.glide = Glide(self.time, self.aims(), palms, seconds)
    self.in_world = True

  def carry(self, seconds: float, palms: np.ndarray | None = None) -> None:
    """Back to the carried place (or ``palms``, from the point on the floor
    under the body), from where ``twist`` moves the robot again."""
    aims = self.aims()
    self._carrot = Carrot(self.base(), self.ground())
    here = np.linalg.inv(self._carrot.frame(0.0))
    self.glide = Glide(self.time, here @ aims,
                       carried() if palms is None else palms, seconds)
    self.in_world = False

  # -- walking -----------------------------------------------------------------

  @property
  def policy_due(self) -> bool:
    return self._steps % DECIMATION == 0

  def base(self):
    """The pelvis's place on the floor and its heading."""
    rot = self.data.xmat[self._trunk]
    return (*self.data.qpos[:2], math.atan2(rot[3], rot[0]))

  def ground(self) -> float:
    """The height of what it stands on, from its lower foot."""
    return float(min(self.data.xpos[self._ankles, 2])) - self._sole

  def _path(self, times) -> np.ndarray:
    """The palms' poses ``times`` seconds from now (n x 2 x 4 x 4)."""
    goals = np.stack([self.glide.at(self.time + t) for t in times])
    if self.in_world:
      return goals
    frames = np.stack([self._carrot.frame(t) for t in times])
    return frames[:, None] @ goals

  def _observe(self):
    """The policy's inputs; ``carrot`` has moved on before."""
    d = self.data
    x, y, yaw = self.base()
    c, s = math.cos(yaw), math.sin(yaw)
    heading = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    tilt = heading.T @ d.xmat[self._trunk].reshape(3, 3)
    position, gyro = d.qpos[:3].copy(), d.qvel[3:6].copy()
    q, dq = d.qpos[self._qpos], d.qvel[self._qvel]
    plan, palms = self._path(AHEAD), self.palms()
    self._past.append(plan[0])

    goals = np.zeros((11, 28), np.float32)  # the first four columns stay zero
    for h in range(2):
      aim = plan[1:12, h]
      goals[:, 4 + 3 * h:7 + 3 * h] = (aim[:, :3, 3] - palms[h, :3, 3]) @ heading
      goals[:, 10 + 6 * h:16 + 6 * h] = (
          palms[h, :3, :3].T @ aim[:, :3, :2]).reshape(11, 6)
    frame = np.r_[q, dq, gyro, -tilt[2], self._last].astype(np.float32)
    while len(self._frames) < 9:
      self._frames.append(frame)
    self._frames.append(frame)
    terms = np.split(np.stack(self._frames), [29, 58, 61, 64], axis=1)
    obs = np.concatenate([goals.ravel(), *(term.ravel() for term in terms)])

    past = np.stack([self._past[max(len(self._past) - 1 - ago, 0)] for ago in PAST])
    knots = np.concatenate([past, plan[12:]])
    axes = heading.T @ knots[..., :3, :2]
    knots = np.concatenate([(knots[..., :3, 3] - position) @ heading,
                            axes[..., 0], axes[..., 1]], axis=-1)
    ankles = ((d.xpos[self._ankles] - position) @ heading).ravel()
    speed = (np.zeros(6) if self._last_ankles is None else
             (ankles - self._last_ankles) / (DECIMATION * TIMESTEP))
    self._last_ankles = ankles
    height = self._sole - min(ankles[2], ankles[5])
    targets = np.concatenate([
        knots.ravel(), np.ones(10), [height, 0, 0, 0], tilt @ gyro, -tilt[2],
        q, dq, ankles, speed, np.ones(2)])
    return {'obs': obs[None], 'targets': targets[None].astype(np.float32),
            'pelvis_pose': np.array([[x, y, yaw]]),
            'world_wz': np.array([[(tilt @ gyro)[2]]])}

  def _decide(self) -> None:
    """Runs the policy: the joints' next targets."""
    if self._steps == 0:
      mujoco.mj_kinematics(self.data.model, self.data)
      self._carrot = Carrot(self.base(), self.ground())
      here = np.linalg.inv(self._carrot.frame(0.0))
      self.glide = Glide(0.0, here @ self.palms(), carried(), SETTLE)
    if not self.in_world:
      self._carrot.step(self.twist, self.base(), self.ground(),
                        DECIMATION * TIMESTEP)
    inputs = self._observe()
    mode = TRIPPED if self.tripped else ACTIVE
    actions, self._state, error = self._policy.run(
        ['actions', 'state_out', 'error'],
        {**inputs, 'state_in': self._state, 'mode': np.array([[mode]])})
    if error[0, 0] > 1:
      raise RuntimeError("the G1's policy rejected its inputs")
    self.tripped |= bool(error[0, 0])
    self._last = actions[0]
    self._target = self._scale * self._last

  def before_step(self) -> None:
    """Call before every mj_step."""
    phase = self._steps % DECIMATION
    if phase == 0:
      self._decide()
    if phase == DELAY:
      self.data.ctrl[self._motors] = self._target
    now, most = self.data.ctrl[self._grippers], FINGER_SPEED * TIMESTEP
    self.data.ctrl[self._grippers] = now + np.clip(self._opening - now, -most, most)
    self._steps += 1


class G1(robots.GroundRobot):
  name = 'g1'
  title = 'G1'
  type = 'legged'
  body = TRUNK
  camera = CAMERA
  hands = SIDES
  fingers = ('_finger_1', '_finger_2')
  timestep = TIMESTEP
  size = SIZE
  stand_height = STAND_HEIGHT
  start_height = START_HEIGHT
  support_geoms = SUPPORT_GEOMS
  lidar_mount = LIDAR_MOUNT
  lidar_vfov = (-50.0, 30.0)
  house_wall_height = 1.6
  tracker = staticmethod(
      functools.partial(tracking.Holonomic, max_speed=0.6))
  check_assets = staticmethod(check_assets)
  fetch = staticmethod(fetch)
  attach = staticmethod(attach)
  locomotion = Locomotion


ROBOT = G1()
