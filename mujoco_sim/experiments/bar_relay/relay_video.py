"""A video of one recording of relay_geometry.py, from a fixed camera that sees all four robots.

MUJOCO_GL=egl uv run python .../relay_video.py runs/rec/0_0.npz runs/relay_geometry.mp4
"""

import argparse
import re
import subprocess

import mujoco
import numpy as np

import lightmanip.simulation.relay as relay


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("recording", help="<layout>_<error>.npz, from relay_geometry.py --keep")
  parser.add_argument("video", help="an .mp4 file")
  parser.add_argument("--size", default="960x720")
  parser.add_argument("--frames", help="also write these frame numbers as PNG next to the video, e.g. 0,300,900")
  view = "0.3,0.12,0.75,2.8,195,-20"
  parser.add_argument("--camera", default=view, help="look at x,y,z, distance, azimuth, elevation")
  args = parser.parse_args()
  seed = int(re.search(r"(\d+)_[\d.]+\.npz$", args.recording).group(1))
  run = relay.Relay(seed, realtime=False)
  model = run.world.model
  run.world.close()
  recording = np.load(args.recording)
  width, height = map(int, args.size.split("x"))
  renderer, data = mujoco.Renderer(model, height, width), mujoco.MjData(model)
  *at, distance, azimuth, elevation = map(float, args.camera.split(","))
  camera = mujoco.MjvCamera()
  camera.type, camera.lookat[:], camera.distance = mujoco.mjtCamera.mjCAMERA_FREE, at, distance
  camera.azimuth, camera.elevation = azimuth, elevation
  stills = set(map(int, args.frames.split(","))) if args.frames else set()
  encoder = subprocess.Popen(
    [
      "ffmpeg",
      "-y",
      "-loglevel",
      "error",
      "-f",
      "rawvideo",
      "-pix_fmt",
      "rgb24",
      "-s",
      f"{width}x{height}",
      "-r",
      "30",
      "-i",
      "-",
      "-c:v",
      "libx264",
      "-pix_fmt",
      "yuv420p",
      "-crf",
      "20",
      args.video,
    ],
    stdin=subprocess.PIPE,
  )
  for number, qpos in enumerate(recording["qpos"]):
    data.qpos[:] = qpos
    mujoco.mj_forward(model, data)
    renderer.update_scene(data, camera)
    picture = renderer.render()
    encoder.stdin.write(picture.tobytes())
    if number in stills:
      from PIL import Image

      Image.fromarray(picture).save(re.sub(r"\.mp4$", f"_{number}.png", args.video))
  encoder.stdin.close()
  encoder.wait()
  renderer.close()
  print(f"{len(recording['qpos'])} frames, {len(recording['qpos']) / 30:.1f} s")


if __name__ == "__main__":
  main()
