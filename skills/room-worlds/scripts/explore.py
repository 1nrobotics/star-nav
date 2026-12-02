#!/usr/bin/env python3
"""Frontier exploration in generated houses, one seed after another.

    skills/room-worlds/scripts/explore.py --seeds 1-10
    skills/room-worlds/scripts/explore.py --seeds 3,7 --robot t1 --clutter 0.8

Each seed is one run of frontier_smoke.test in the house of that seed
(world:=rooms): a walking robot (legged: Lite3 or T1, the CMU planner) maps
the house without waypoints, comes back and must touch nothing. The checks
are the test's own (docs/TESTING.md), with one difference: the coverage
leaves out the footprints of the furniture, which the house's plan gives.
No lidar sees into a bed or a sofa, and how much of the floor they take
differs from house to house.

Prints one line of JSON when all runs are done: how many passed, which runs
failed and how, and every run's numbers. A line for each finished run goes to
stderr. Exit code 0: all passed; 1: a run failed; 2: nothing could run.

This measures; it is not one of the steps of scripts/run_local_tests.sh.
Needs what that script's legged steps need: ROS Noetic and the workspace
built (both are sourced here), no conda environment,
scripts/setup_mujoco_env.sh with the robot, and scripts/fetch_cmu_paths.sh.
"""

import argparse
import glob
import json
import os
import re
import shutil
import signal
import subprocess
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
WS = os.path.dirname(REPO)  # the catkin workspace this repository is the src/ of
RESULT = re.compile(
    r"\[frontier_smoke\] frontiers=(?P<frontiers>\d+) coverage=(?P<coverage>[\d.]+) "
    r"free=(?P<free_m2>[\d.]+)m2 time=(?P<time_s>\d+)s track=(?P<track_m>[\d.]+)m "
    r"home=(?P<home_m>[\d.]+)m problems=(?P<problems>\d+) contacts=(?P<contacts>\S+)")
FALL = re.compile(r"[a-z0-9]+ fell at t=[0-9.]+")
REPORTED = re.compile(r"(exploration reported: .*)")
# rostest's summary: the line under the failed test's name.
FAILURE = re.compile(r"\]\[(?:FAILURE|ERROR)\]-+\n(.*)")


def seeds(text):
    out = []
    for part in text.split(","):
        a, _, b = part.partition("-")
        out += range(int(a), int(b or a) + 1)
    return out


def ros_env():
    """The environment of a shell that sourced ROS and this workspace."""
    setups = [p for p in ("/opt/ros/noetic/setup.bash", os.path.join(WS, "devel", "setup.bash"))
              if os.path.isfile(p)]
    cmd = "".join("source '%s' && " % p for p in setups) + "env -0"
    out = subprocess.check_output(["bash", "-c", cmd]).decode(errors="replace")
    return dict(item.split("=", 1) for item in out.split("\0") if "=" in item)


def house(seed, args):
    """The plan of the house, from the generator."""
    out = subprocess.run([os.path.join(os.path.dirname(os.path.abspath(__file__)), "generate.sh"),
                          "--seed", str(seed), "--full"] + args.sim_args.split(),
                         stdout=subprocess.PIPE, universal_newlines=True)
    plan = json.loads(out.stdout)
    if "error" in plan:
        raise RuntimeError(plan["error"])
    return plan


def ready(robot, env):
    """Why nothing can run, or None."""
    quiet = {"env": env, "stdout": subprocess.DEVNULL, "stderr": subprocess.DEVNULL}
    if shutil.which("rostest", path=env.get("PATH")) is None:
        return "ROS Noetic not found (/opt/ros/noetic)"
    if subprocess.call(["python3", "-c", "import rospkg"], **quiet) != 0:
        return "python3 (%s) cannot import rospkg: leave the conda or virtual environment" % (
            shutil.which("python3", path=env.get("PATH")))
    if subprocess.call(["rospack", "find", "star_nav_bringup"], **quiet) != 0:
        return "star_nav_bringup is not built: catkin_make in %s" % WS
    cache = os.path.expanduser("~/.cache/star_nav")
    if not os.path.isdir(os.path.join(cache, robot)):
        return "%s is not downloaded: ./scripts/setup_mujoco_env.sh --%s" % (robot, robot)
    paths = os.environ.get("STAR_NAV_CMU_PATHS_DIR", os.path.join(cache, "cmu_paths"))
    if not os.path.isfile(os.path.join(paths, "correspondences.txt")):
        return "the CMU planner's paths are not downloaded: ./scripts/fetch_cmu_paths.sh"
    return None


def read(path):
    with open(path, errors="replace") as f:
        return f.read()


def run(seed, turn, args, logs, env):
    name = "%s.%d" % (args.robot, seed) + (".%d" % turn if args.repeat > 1 else "")
    plan = house(seed, args)
    furniture = [round(v, 2) for item in plan["items"] for v in item["rect"]]
    log = os.path.join(logs, name + ".log")
    ros_logs = os.path.join(logs, name + ".ros")
    shutil.rmtree(ros_logs, ignore_errors=True)
    cmd = ["rostest", "star_nav_bringup", "frontier_smoke.test", "world:=rooms",
           "seed:=%d" % seed, "robot:=%s" % args.robot,
           "not_counted:=%s" % json.dumps(furniture, separators=(",", ":"))]
    if args.sim_args:
        cmd.append("sim_args:=" + args.sim_args)
    with open(log, "w") as f:
        # In its own process group: rostest ends by itself (the test's time
        # limit); if it does not, the simulator and the nodes go with it.
        proc = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT,
                                env=dict(env, ROS_LOG_DIR=ros_logs), start_new_session=True)
        try:
            code = proc.wait(timeout=1500)
        except subprocess.TimeoutExpired:
            code = -1
        except KeyboardInterrupt:
            stop(proc)
            raise
        if code == -1:
            stop(proc)
    out = {"seed": seed, "run": turn, "passed": code == 0, "house": size(plan)}
    out.update(result(ros_logs))
    if code != 0:
        out["why"] = why(read(log), code)
        out["log"] = log
    return out


def size(plan):
    """What a house has, for a run's record."""
    return {"rooms": len(plan["rooms"]), "furniture": len(plan["items"]),
            "steps": plan["terrain"]["risers"] if plan["terrain"] else 0}


def result(ros_logs):
    """The test's line of numbers; it is in the test's own log, not in
    rostest's output."""
    for path in sorted(glob.glob(os.path.join(ros_logs, "**", "*.log"), recursive=True)):
        match = RESULT.search(read(path))
        if match:
            return {key: float(value) if "." in value else int(value) if value.isdigit() else value
                    for key, value in match.groupdict().items()}
    return {}


def why(text, code):
    """Why a run failed, from rostest's output and its exit code (-1: it did
    not end). The explorer's own lines say more than the list comparison
    above them."""
    fall, failure = FALL.search(text), REPORTED.search(text) or FAILURE.search(text)
    last = [line for line in text.splitlines() if line.strip()][-1:]
    return (fall.group(0) if fall else failure.group(1).strip() if failure
            else "rostest did not end" if code == -1 else "".join(last))[:300]


def stop(proc):
    for sig in (signal.SIGINT, signal.SIGKILL):
        try:
            os.killpg(proc.pid, sig)
            proc.wait(timeout=20)
            return
        except (ProcessLookupError, subprocess.TimeoutExpired):
            pass


def spread(runs, key):
    values = [r[key] for r in runs if isinstance(r.get(key), (int, float))]
    if not values:
        return None
    return {"min": min(values), "mean": round(sum(values) / len(values), 3), "max": max(values)}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--seeds", type=seeds, default=seeds("1-5"), metavar="A-B",
                    help="houses to run: 1-10, or 3,7,9 (default: 1-5)")
    ap.add_argument("--robot", choices=("lite3", "t1"), default="lite3")
    ap.add_argument("--repeat", type=int, default=1, metavar="N",
                    help="run every house N times: how often a fault shows")
    ap.add_argument("--clutter", type=float, help="furniture, 0 to 1 (default: the generator's, 0.5)")
    ap.add_argument("--no-terrain", action="store_true", help="houses without the ramp and the steps")
    ap.add_argument("--logs", default=os.path.join(
        os.environ.get("STAR_NAV_TEST_LOG_DIR", "/tmp/star_nav_tests"), "rooms"),
        help="where each run's log goes (default: %(default)s)")
    args = ap.parse_args()
    args.sim_args = " ".join(
        (["--clutter", str(args.clutter)] if args.clutter is not None else []) +
        (["--no-terrain"] if args.no_terrain else []))

    env = ros_env()
    try:
        why = ready(args.robot, env) or house(args.seeds[0], args) and None
    except (OSError, ValueError, RuntimeError) as e:
        why = "the generator did not run: %s" % e
    if why:
        print(json.dumps({"error": why}))
        return 2
    os.makedirs(args.logs, exist_ok=True)
    runs = []
    for seed in args.seeds:
        for turn in range(1, args.repeat + 1):
            runs.append(run(seed, turn, args, args.logs, env))
            print(json.dumps(runs[-1]), file=sys.stderr, flush=True)
    failed = [r for r in runs if not r["passed"]]
    print(json.dumps({
        "world": "rooms", "robot": args.robot, "sim_args": args.sim_args,
        "runs": len(runs), "passed": len(runs) - len(failed),
        "failed": [{"seed": r["seed"], "run": r["run"], "why": r["why"]} for r in failed],
        "coverage": spread(runs, "coverage"), "time_s": spread(runs, "time_s"),
        "track_m": spread(runs, "track_m"),
        "contacts": sum(1 for r in runs if r.get("contacts") not in (0, None)),
        "logs": args.logs, "each": runs,
    }))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
