"""ZeroMQ wire protocol between the simulator and the ROS bridge.

Every message is two frames: a topic name and a little-endian binary payload.
The C++ bridge (mujoco_bridge/src/protocol.h) mirrors these layouts; keep both
files in sync and bump VERSION on any change.

Simulator -> bridge (simulator binds a PUB socket, default tcp://*:5555):

  b"state"  STATE   time, position, orientation (w, x, y, z), world linear
                    velocity, body angular velocity, contact count
  b"depth"  DEPTH   time, camera optical-frame pose in world (x right,
                    y down, z forward), intrinsics, then uint16 depth in mm
                    (row-major, 0 = no return)
  b"lidar"  LIDAR   time, sensor pose in world (x forward, z up), point
                    count, then float32 x, y, z per return in the sensor frame
  b"world"  WORLD   obstacle count, then one OBSTACLE record per obstacle
  b"image"  IMAGE   time, then uint8 red, green, blue per pixel (row-major,
                    top row first): the colour image of the depth camera's
                    view (--camera-rate; off by default)
  b"hands"  HANDS   time, hand count, then one HAND record per hand: where
                    its fingertips are in the world and how far its fingers
                    are apart (a robot with hands)
  b"object" OBJECT  time, name, pose in the world: the bottle and the tables
                    of --task, one message each

Bridge -> simulator (simulator binds a SUB socket, default tcp://*:5556):

  b"cmd"    CMD     time, position, velocity, acceleration, yaw, yaw rate
  b"vel"    VEL     time, body-frame velocity: forward, sideways, turn rate
                    (ground robots; a planner that steers the robot itself)
  b"draw"   DRAW    layer (overlay.py: plan, route, waypoints, ...), point count,
                    then float32 x, y, z per point in the world frame: a path
                    of the planner's to show in the viewer and the recording
  b"reach"  REACH   frame (0 world, 1 body), hand count, time, seconds to get
                    there, then one HAND record per hand (its opening is not
                    used): commands.Hands
  b"grip"   GRIP    time, hand count, then per hand a HAND record of which
                    only the name and the opening are used
"""

from __future__ import annotations

import dataclasses
import struct

import numpy as np

from star_nav_mujoco import world

VERSION = 5

TOPIC_STATE = b'state'
TOPIC_DEPTH = b'depth'
TOPIC_LIDAR = b'lidar'
TOPIC_WORLD = b'world'
TOPIC_IMAGE = b'image'
TOPIC_CMD = b'cmd'
TOPIC_VEL = b'vel'
TOPIC_DRAW = b'draw'
TOPIC_HANDS = b'hands'
TOPIC_OBJECT = b'object'
TOPIC_REACH = b'reach'
TOPIC_GRIP = b'grip'

# u16 version, u16 pad, f64 t, 3 f64 pos, 4 f64 quat, 3 f64 vel, 3 f64 omega,
# u32 contacts, u32 pad
STATE = struct.Struct('<HHd3d4d3d3dII')
# u16 version, u16 width, u16 height, u16 pad, f64 t, 3 f64 pos, 4 f64 quat,
# 4 f32 fx fy cx cy
DEPTH = struct.Struct('<HHHHd3d4d4f')
# u16 version, u16 beams, u32 count, f64 t, 3 f64 pos, 4 f64 quat
LIDAR = struct.Struct('<HHId3d4d')
# u16 version, u16 pad, u32 count
WORLD = struct.Struct('<HHI')
# u16 version, u16 width, u16 height, u16 pad, f64 t
IMAGE = struct.Struct('<HHHHd')
# u8 kind, 3 pad, 6 f32 x y z a b yaw
OBSTACLE = struct.Struct('<B3x6f')
# u16 version, u16 pad, u32 pad, f64 t, 3 f64 pos, 3 f64 vel, 3 f64 acc,
# f64 yaw, f64 yaw_rate
CMD = struct.Struct('<HHId3d3d3ddd')
# u16 version, u16 pad, u32 pad, f64 t, f64 forward, f64 sideways, f64 turn
VEL = struct.Struct('<HHId3d')
# u16 version, u16 layer, u32 count
DRAW = struct.Struct('<HHI')
# u16 version, u16 pad, u32 count, f64 t
HANDS = struct.Struct('<HHId')
GRIP = HANDS
# 16 chars name (zeros at the end), 3 f64 pos, 4 f64 quat, f64 opening
HAND = struct.Struct('<16s3d4dd')
# u16 version, u16 pad, u32 pad, f64 t, 16 chars name, 3 f64 pos, 4 f64 quat
OBJECT = struct.Struct('<HHId16s3d4d')
# u16 version, u16 frame, u32 count, f64 t, f64 seconds
REACH = struct.Struct('<HHIdd')


class ProtocolError(ValueError):
  pass


def _check(version: int) -> None:
  if version != VERSION:
    raise ProtocolError(f'protocol version {version}, expected {VERSION}')


@dataclasses.dataclass
class State:
  t: float
  pos: np.ndarray
  quat: np.ndarray  # w, x, y, z
  vel: np.ndarray
  omega: np.ndarray
  contacts: int = 0


def pack_state(s: State) -> bytes:
  return STATE.pack(VERSION, 0, s.t, *s.pos, *s.quat, *s.vel, *s.omega,
                    s.contacts, 0)


def unpack_state(buf: bytes) -> State:
  v = STATE.unpack(buf)
  _check(v[0])
  return State(v[2], np.array(v[3:6]), np.array(v[6:10]), np.array(v[10:13]),
               np.array(v[13:16]), v[16])


@dataclasses.dataclass
class Depth:
  t: float
  pos: np.ndarray
  quat: np.ndarray  # w, x, y, z of the optical frame
  intrinsics: tuple[float, float, float, float]  # fx, fy, cx, cy
  image_mm: np.ndarray  # (height, width) uint16


def pack_depth(d: Depth) -> bytes:
  h, w = d.image_mm.shape
  head = DEPTH.pack(VERSION, w, h, 0, d.t, *d.pos, *d.quat, *d.intrinsics)
  return head + np.ascontiguousarray(d.image_mm, dtype='<u2').tobytes()


def unpack_depth(buf: bytes) -> Depth:
  v = DEPTH.unpack_from(buf)
  _check(v[0])
  w, h = v[1], v[2]
  img = np.frombuffer(buf, dtype='<u2', count=w * h, offset=DEPTH.size)
  return Depth(v[4], np.array(v[5:8]), np.array(v[8:12]), tuple(v[12:16]),
               img.reshape(h, w))


@dataclasses.dataclass
class Image:
  t: float
  rgb: np.ndarray  # (height, width, 3) uint8


def pack_image(img: Image) -> bytes:
  h, w, _ = img.rgb.shape
  head = IMAGE.pack(VERSION, w, h, 0, img.t)
  return head + np.ascontiguousarray(img.rgb, dtype=np.uint8).tobytes()


def unpack_image(buf: bytes) -> Image:
  v = IMAGE.unpack_from(buf)
  _check(v[0])
  w, h = v[1], v[2]
  if len(buf) != IMAGE.size + 3 * w * h:
    raise ProtocolError('image size mismatch')
  rgb = np.frombuffer(buf, dtype=np.uint8, count=3 * w * h, offset=IMAGE.size)
  return Image(v[4], rgb.reshape(h, w, 3))


def pack_lidar(scan, beams: int) -> bytes:
  pts = np.ascontiguousarray(scan.points, dtype='<f4')
  head = LIDAR.pack(VERSION, beams, len(pts), scan.t, *scan.pos, *scan.quat)
  return head + pts.tobytes()


def unpack_lidar(buf: bytes):
  """Returns (t, pos, quat, beams, points (n, 3) float32)."""
  v = LIDAR.unpack_from(buf)
  _check(v[0])
  n = v[2]
  if len(buf) != LIDAR.size + 12 * n:
    raise ProtocolError('lidar size mismatch')
  pts = np.frombuffer(buf, dtype='<f4', count=3 * n, offset=LIDAR.size)
  return v[3], np.array(v[4:7]), np.array(v[7:11]), v[1], pts.reshape(n, 3)


def pack_world(obstacles: list[world.Obstacle]) -> bytes:
  parts = [WORLD.pack(VERSION, 0, len(obstacles))]
  parts += [OBSTACLE.pack(o.kind, o.x, o.y, o.z, o.a, o.b, o.yaw)
            for o in obstacles]
  return b''.join(parts)


def unpack_world(buf: bytes) -> list[world.Obstacle]:
  version, _, n = WORLD.unpack_from(buf)
  _check(version)
  return [world.Obstacle(*OBSTACLE.unpack_from(buf, WORLD.size + i * OBSTACLE.size))
          for i in range(n)]


def pack_cmd(t: float, pos, vel, acc, yaw: float, yaw_rate: float) -> bytes:
  return CMD.pack(VERSION, 0, 0, t, *pos, *vel, *acc, yaw, yaw_rate)


def unpack_cmd(buf: bytes):
  """Returns (t, pos, vel, acc, yaw, yaw_rate)."""
  v = CMD.unpack(buf)
  _check(v[0])
  return (v[3], np.array(v[4:7]), np.array(v[7:10]), np.array(v[10:13]),
          v[13], v[14])


def pack_vel(t: float, forward: float, sideways: float, turn: float) -> bytes:
  return VEL.pack(VERSION, 0, 0, t, forward, sideways, turn)


def unpack_vel(buf: bytes):
  """Returns (t, (forward, sideways, turn rate))."""
  v = VEL.unpack(buf)
  _check(v[0])
  return v[3], np.array(v[4:7])


def pack_draw(layer: int, points) -> bytes:
  pts = np.ascontiguousarray(points, dtype='<f4').reshape(-1, 3)
  return DRAW.pack(VERSION, layer, len(pts)) + pts.tobytes()


def unpack_draw(buf: bytes):
  """Returns (layer, points (n, 3) float32)."""
  version, layer, n = DRAW.unpack_from(buf)
  _check(version)
  if len(buf) != DRAW.size + 12 * n:
    raise ProtocolError('draw size mismatch')
  pts = np.frombuffer(buf, dtype='<f4', count=3 * n, offset=DRAW.size)
  return layer, pts.reshape(n, 3)


@dataclasses.dataclass
class Hand:
  name: str
  pos: np.ndarray = dataclasses.field(default_factory=lambda: np.zeros(3))
  quat: np.ndarray = dataclasses.field(
      default_factory=lambda: np.array([1.0, 0, 0, 0]))  # w, x, y, z
  opening: float = 0.0  # m


def _name(raw: bytes) -> str:
  return raw.rstrip(b'\0').decode()


def _pack_hands(head: bytes, hands: list[Hand]) -> bytes:
  return head + b''.join(HAND.pack(h.name.encode(), *h.pos, *h.quat, h.opening)
                         for h in hands)


def _unpack_hands(buf: bytes, offset: int, count: int) -> list[Hand]:
  if len(buf) != offset + count * HAND.size:
    raise ProtocolError('hands size mismatch')
  return [Hand(_name(v[0]), np.array(v[1:4]), np.array(v[4:8]), v[8])
          for v in HAND.iter_unpack(buf[offset:])]


def pack_hands(t: float, hands: list[Hand]) -> bytes:
  """The state of the hands, and with GRIP's topic their openings to be."""
  return _pack_hands(HANDS.pack(VERSION, 0, len(hands), t), hands)


def unpack_hands(buf: bytes) -> tuple[float, list[Hand]]:
  version, _, count, t = HANDS.unpack_from(buf)
  _check(version)
  return t, _unpack_hands(buf, HANDS.size, count)


def pack_reach(t: float, in_world: bool, seconds: float,
               hands: list[Hand]) -> bytes:
  return _pack_hands(
      REACH.pack(VERSION, 0 if in_world else 1, len(hands), t, seconds), hands)


def unpack_reach(buf: bytes) -> tuple[bool, float, list[Hand]]:
  """Returns (in the world's frame, seconds, hands)."""
  version, frame, count, _, seconds = REACH.unpack_from(buf)
  _check(version)
  return frame == 0, seconds, _unpack_hands(buf, REACH.size, count)


def pack_object(t: float, name: str, pos, quat) -> bytes:
  return OBJECT.pack(VERSION, 0, 0, t, name.encode(), *pos, *quat)


def unpack_object(buf: bytes):
  """Returns (t, name, pos, quat)."""
  v = OBJECT.unpack(buf)
  _check(v[0])
  return v[3], _name(v[4]), np.array(v[5:8]), np.array(v[8:12])
