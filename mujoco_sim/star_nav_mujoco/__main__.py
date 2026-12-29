"""Command-line entry point: ``python -m star_nav_mujoco``."""

from __future__ import annotations

import argparse
import json
import logging
import os
import signal
import subprocess
import sys


def _select_gl() -> None:
  """Picks a headless OpenGL backend unless MUJOCO_GL is already set."""
  if os.environ.get('MUJOCO_GL'):
    return
  if sys.platform == 'darwin':
    return  # CGL works headless on macOS
  # PyOpenGL fixes its platform on first import, so probe EGL in a child.
  probe = ('import mujoco; m = mujoco.MjModel.from_xml_string("<mujoco/>"); '
           'mujoco.Renderer(m, 8, 8).close()')
  env = dict(os.environ, MUJOCO_GL='egl', PYOPENGL_PLATFORM='egl')
  ok = subprocess.run([sys.executable, '-c', probe], env=env, check=False,
                      stdout=subprocess.DEVNULL,
                      stderr=subprocess.DEVNULL).returncode == 0
  os.environ['MUJOCO_GL'] = 'egl' if ok else 'osmesa'


def main(argv: list[str] | None = None) -> int:
  # MuJoCo reads MUJOCO_GL when it is imported: nothing here may import it
  # before _select_gl().
  from star_nav_mujoco import assets  # pylint: disable=g-import-not-at-top
  from star_nav_mujoco import lidar_models  # pylint: disable=g-import-not-at-top
  from star_nav_mujoco import robots  # pylint: disable=g-import-not-at-top
  from star_nav_mujoco import rooms  # pylint: disable=g-import-not-at-top

  # What --fetch can download: robots and lidar models.
  fetchable = {n: robots.get for n in robots.names()}
  fetchable.update({n: lidar_models.get for n in lidar_models.names()
                    if lidar_models.get(n).fetch is not None})

  ap = argparse.ArgumentParser(
      prog='star_nav_mujoco',
      description='MuJoCo simulator for Star Nav (' +
      ', '.join(robots.names()) + '). Talks to the ROS bridge (mujoco_bridge) '
      'over ZeroMQ and serves a web viewer.')
  ap.add_argument('--robot', choices=robots.names(), default=robots.DEFAULT)
  ap.add_argument('--fetch', choices=tuple(fetchable), metavar='NAME',
                  help="download a robot's model and policy, or a lidar "
                  "model's beam table (" + ', '.join(fetchable) +
                  '), then exit')
  ap.add_argument('--describe', choices=robots.names(), metavar='ROBOT',
                  help="print a robot's description file "
                  '(star_nav_bringup/config/robots/), then exit')
  ap.add_argument('--world', choices=('forest', 'house', 'rooms'), default=None,
                  help='forest (random pillars and rings), house (rooms, a '
                  'ramp and stairs; house.py) or rooms (a house generated '
                  'from --seed; rooms.py). Default: forest (quadrotor), '
                  'house (ground robots)')
  ap.add_argument('--seed', type=int, default=1,
                  help='of the forest or of the generated house')
  rooms.add_arguments(ap.add_argument_group(
      'generated house (--world rooms)',
      'python -m star_nav_mujoco.rooms prints and draws the same house'))
  ap.add_argument('--task', choices=('fetch',), default=None,
                  help='fetch: two tables and a bottle in the house, at '
                  'places chosen by --seed, for a robot with hands (g1)')
  ap.add_argument('--map-size', type=float, nargs=2, default=(50.0, 50.0),
                  metavar=('X', 'Y'))
  ap.add_argument('--pillars', type=int, default=100)
  ap.add_argument('--rings', type=int, default=None,
                  help='default: 50 (quadrotor), 0 (ground robots)')
  ap.add_argument('--start', type=float, nargs=3, default=None,
                  metavar=('X', 'Y', 'Z'), help='default: 0 0 1 (quadrotor); '
                  'ground robots ignore Z')
  ap.add_argument('--bind', default='127.0.0.1',
                  help='address for the ZeroMQ sockets (use 0.0.0.0 to '
                  'accept a bridge on another host)')
  ap.add_argument('--state-port', type=int, default=5555)
  ap.add_argument('--cmd-port', type=int, default=5556)
  ap.add_argument('--sensor', choices=('depth', 'lidar', 'both'),
                  default='depth', help='onboard sensor(s) to simulate')
  ap.add_argument('--depth-rate', type=float, default=30.0)
  ap.add_argument('--camera-rate', type=float, default=0.0, metavar='HZ',
                  help='colour images of the depth camera\'s view a second, '
                  'for an operator (0: none)')
  ap.add_argument('--camera-size', type=int, nargs=2, default=(320, 240),
                  metavar=('WIDTH', 'HEIGHT'), help='of the colour image')
  lid = ap.add_argument_group('lidar (with --sensor lidar or both)')
  lid.add_argument('--lidar-model',
                   choices=lidar_models.names(), default=lidar_models.DEFAULT,
                   help='the sensor to imitate. ' + '; '.join(
                       f'{n}: {lidar_models.get(n).title}'
                       for n in lidar_models.names()))
  lid.add_argument('--lidar-pitch', type=float, default=None,
                   help='tilt the sensor nose-down by this angle (deg). '
                   "Default: the robot's for this model")
  lid.add_argument('--lidar-range', type=float, default=None,
                   help="maximum range (m). Default: the model's (" +
                   ', '.join(f'{n}: {lidar_models.get(n).range_max:g}'
                             for n in lidar_models.names()) + ')')
  lid.add_argument('--lidar-rate', type=float, default=10.0)
  lid.add_argument('--lidar-noise', type=float, default=0.0,
                   help='range noise standard deviation (m)')
  uni = ap.add_argument_group('the uniform lidar model')
  uni.add_argument('--lidar-beams', type=int, default=32)
  uni.add_argument('--lidar-columns', type=int, default=1024,
                   help='azimuth samples per revolution')
  uni.add_argument('--lidar-vfov', type=float, nargs=2, default=None,
                   metavar=('LOW', 'HIGH'), help='beam elevations (deg). '
                   "Default: the robot's (quadrotor: -22.5 22.5)")
  ap.add_argument('--realtime-factor', type=float, default=1.0)
  ap.add_argument('--near', type=float, default=0.0, metavar='M',
                  help='log how close the robot passes by each obstacle, '
                  'when nearer than this (m). Default: contacts only')
  ap.add_argument('--no-viewer', action='store_true',
                  help='do not start the web viewer')
  ap.add_argument('--viewer-port', type=int, default=8080)
  ap.add_argument('--duration', type=float, default=0.0,
                  help='stop after this many simulated seconds')
  ap.add_argument('--record', default='', metavar='FILE',
                  help='record a video that follows the robot (needs ffmpeg)')
  args = ap.parse_args(argv)
  if args.describe:
    sys.stdout.write(robots.description(args.describe))
    return 0

  logging.basicConfig(level=logging.INFO,
                      format='[%(asctime)s] [mujoco_sim] %(message)s',
                      datefmt='%H:%M:%S')
  logging.getLogger('OpenGL').setLevel(logging.WARNING)
  if args.fetch:
    fetch = fetchable[args.fetch](args.fetch).fetch
    if fetch is None:
      logging.info('%s: nothing to download', args.fetch)
    else:
      fetch(log=logging.info)
    return 0
  _select_gl()
  robot = robots.get(args.robot)
  for key in ('world', 'rings', 'start', 'lidar_vfov'):
    if getattr(args, key) is None:
      setattr(args, key, getattr(robot, key))
  if args.task and (args.world != 'house' or not robot.fingers):
    ap.error('--task needs --world house and a robot with hands')

  from star_nav_mujoco import lidar  # pylint: disable=g-import-not-at-top
  from star_nav_mujoco import sim  # pylint: disable=g-import-not-at-top
  from star_nav_mujoco import tabletop  # pylint: disable=g-import-not-at-top
  from star_nav_mujoco import world  # pylint: disable=g-import-not-at-top

  cfg = sim.SimConfig(
      world=world.WorldConfig(size_x=args.map_size[0], size_y=args.map_size[1],
                              seed=args.seed, pillar_num=args.pillars,
                              ring_num=args.rings),
      start=tuple(args.start), robot=args.robot, house=args.world == 'house',
      rooms=rooms.config(args, args.seed) if args.world == 'rooms' else None,
      task=tabletop.in_house(args.seed) if args.task else None,
      draw=not args.no_viewer or bool(args.record), near=args.near,
      camera_size=tuple(args.camera_size))
  if args.sensor != 'depth':
    cfg.lidar = lidar.LidarConfig(
        model=args.lidar_model, pitch=args.lidar_pitch,
        beams=args.lidar_beams, vfov=tuple(args.lidar_vfov),
        columns=args.lidar_columns, rate=args.lidar_rate,
        range_max=args.lidar_range, noise=args.lidar_noise)
  rc = sim.RunConfig(bind=args.bind, state_port=args.state_port,
                     cmd_port=args.cmd_port, depth_rate=args.depth_rate,
                     camera_rate=args.camera_rate,
                     realtime_factor=args.realtime_factor,
                     viewer=not args.no_viewer, viewer_port=args.viewer_port,
                     duration=args.duration, record=args.record)
  try:
    simulator = sim.Simulator(cfg, render_depth=args.sensor != 'lidar')
  except assets.MissingAssets as e:
    logging.error('%s', e)
    return 1
  logging.info('%s in a world of %d obstacles (seed %d), sensor %s, GL '
               'backend %s, MuJoCo %s', args.robot, len(simulator.obstacles),
               args.seed, args.sensor, os.environ['MUJOCO_GL'],
               __import__('mujoco').__version__)
  if simulator.plan is not None:
    logging.info('generated house: %s', json.dumps(simulator.plan.describe()))
  if args.near > 0:
    logging.info('obstacles: %s', json.dumps(simulator.obstacle_footprints(),
                                             separators=(',', ':')))
  if simulator.lidar is not None:
    lc = simulator.cfg.lidar
    logging.info('lidar: %s, %d points per scan at %g Hz, range %g to %g m, '
                 'pitch %g deg', simulator.lidar.sensor.title,
                 len(simulator.lidar.directions), lc.rate, lc.range_min,
                 lc.range_max, lc.pitch)
  # roslaunch stops nodes with SIGINT, then SIGTERM; both should let the
  # recording finish cleanly.
  signal.signal(signal.SIGTERM, signal.default_int_handler)
  try:
    sim.run(simulator, rc)
  except KeyboardInterrupt:
    pass
  finally:
    simulator.close()
  return 0


if __name__ == '__main__':
  sys.exit(main())
