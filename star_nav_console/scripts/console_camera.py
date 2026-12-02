"""The robot's camera for the console: the last image, as JPEG (no ROS).

The gateway puts every image of the camera's topic here (sensor_msgs/Image:
its encoding, size, row length and bytes); whoever streams them takes the
latest. An image is encoded once, when it is first asked for, so the
images nobody watches cost nothing.
"""

import threading

import numpy as np

# sensor_msgs/Image encodings that are read, and how many bytes a pixel has
CHANNELS = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}


def to_rgb(encoding, width, height, step, data):
    """An image's pixels as (height, width, 3) uint8, red, green, blue."""
    if encoding not in CHANNELS:
        raise ValueError("the console shows no %r images" % encoding)
    n = CHANNELS[encoding]
    if width <= 0 or height <= 0 or step < width * n or len(data) < step * height:
        raise ValueError("an image of %d x %d with rows of %d bytes in %d bytes"
                         % (width, height, step, len(data)))
    rows = np.frombuffer(data, np.uint8, count=step * height).reshape(height, step)
    pixels = rows[:, :width * n].reshape(height, width, n)
    if encoding == "mono8":
        return np.repeat(pixels, 3, axis=2)
    if encoding.startswith("bgr"):
        return pixels[:, :, 2::-1]
    return pixels[:, :, :3]


def encode_jpeg(rgb, quality=80):
    """JPEG bytes of (height, width, 3) red, green, blue."""
    import cv2  # python3-opencv

    ok, out = cv2.imencode(".jpg", np.ascontiguousarray(rgb[:, :, ::-1]),
                           [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise ValueError("JPEG encoding failed")
    return out.tobytes()


class Camera:
    """The last image of the robot's camera. ``wall`` is this computer's
    clock, for whether the camera still sends."""

    def __init__(self, wall, quality=80, fresh=1.0):
        self.wall = wall
        self.quality = quality
        self.fresh_time = fresh  # s: images older than this mean no camera
        self.lock = threading.Lock()
        self.raw = None  # stamp, encoding, width, height, step, data
        self.raw_wall = None
        self.seq = 0  # images put so far
        self.encoded = None  # (seq, the Image's fields) of the last one asked for
        self.problem = None  # why the last image could not be shown

    def put(self, stamp, encoding, width, height, step, data):
        with self.lock:
            self.raw = (stamp, encoding, width, height, step, data)
            self.raw_wall = self.wall()
            self.seq += 1

    def fresh(self):
        with self.lock:
            return self.raw_wall is not None and self.wall() - self.raw_wall < self.fresh_time

    def latest(self):
        """(seq, the fields of console.proto's Image) of the last image, or
        None while there is none or it cannot be shown."""
        with self.lock:
            if self.raw is None:
                return None
            if self.encoded is not None and self.encoded[0] == self.seq:
                return self.encoded
            seq, (stamp, encoding, width, height, step, data) = self.seq, self.raw
        try:
            jpeg = encode_jpeg(to_rgb(encoding, width, height, step, data), self.quality)
        except ValueError as e:
            self.problem = str(e)
            return None
        self.problem = None
        encoded = (seq, {"stamp": stamp, "width": width, "height": height,
                         "format": "image/jpeg", "data": jpeg})
        with self.lock:
            if self.encoded is None or self.encoded[0] < seq:
                self.encoded = encoded
        return encoded
