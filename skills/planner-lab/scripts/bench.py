#!/usr/bin/env python3
"""Runs variants of the planning stack over the same worlds and measures each run.

    skills/planner-lab/scripts/bench.py --name base --seeds 1-10 --no-terrain
    skills/planner-lab/scripts/bench.py --name scale --seeds 1-10 --no-terrain --jobs 4 \\
        --variant base='{}' --variant scale='{localPlanner: {minPathScale: 0.8}}'

A run is one rostest of a `legged` robot (Lite3 or T1, the CMU planner):
frontier exploration in the generated house of a seed (--world rooms, the
default) or in the fixed house (--world house), or the waypoint mission in
the fixed house (--test mission). A variant is a set of ROS parameters put
on top of the launch files' own (STAR_NAV_PARAMS of
exploration_ground.launch), so the code is the same for all of them and the
default behaviour is the variant '{}'. Variants take turns, world by world:
what changes with the time of day changes for all of them.

Every run is measured, also one in which nothing went wrong: the simulator
logs how near the robot came to each obstacle (--near), and a recorder
writes what the planner was told and what it told the robot (a trace). The
numbers of a run are one line in <out>/runs.jsonl; its files are in
<out>/<variant>/<world>.<seed>.<run>/. A bench that was stopped goes on
where it was when it is started again with the same --name.

Prints one line of JSON at the end: the numbers by variant. compare.py reads
the same folder and puts the variants side by side, world by world.
Exit code 0: all runs were made; 2: nothing could run.

--jobs N runs N simulators side by side, each on its own ports. Check once
on a machine that N at a time gives the same numbers as one at a time
(SKILL.md, "Before a round").

--ros2 makes each run under ROS 2 Humble (ros2_test.sh: the simulator here,
the nodes and the test in the container of scripts/ros2/run.sh, built
before), from the same test file. A bench is under one ROS: give the one
under the other its own --name.
"""

import argparse
import concurrent.futures
import json
import os
import queue
import shutil
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "room-worlds", "scripts"))
import explore  # noqa: E402  (the room-worlds skill: its houses and its checks)
import lab  # noqa: E402

CLOSE = 0.10  # a pass nearer than this counts as close (m)
TESTS = {"frontier": "frontier_smoke.test", "mission": "{robot}_smoke.test"}


def variant(text):
    name, _, value = text.partition("=")
    if value.startswith("@"):
        value = lab.read(value[1:])
    try:
        params = json.loads(value or "{}")
    except ValueError:
        import yaml  # with ROS; JSON needs nothing
        params = yaml.safe_load(value)
    if not name.isidentifier() or not isinstance(params, dict):
        raise argparse.ArgumentTypeError("NAME='{node: {parameter: value}}', not %r" % text)
    return name, params


def merged(a, b):
    out = dict(a)
    for key, value in b.items():
        out[key] = merged(out[key], value) if isinstance(out.get(key), dict) else value
    return out


def command(args, seed, slot, folder):
    """The rostest command of a run and what it adds to the environment."""
    sim_args = ["--near", str(args.near)] + args.sim_args.split()
    params = {}
    if slot:
        ports = 5555 + 10 * slot, 5556 + 10 * slot
        sim_args += ["--state-port", str(ports[0]), "--cmd-port", str(ports[1])]
        params = {"mujoco_bridge": {"state_address": "tcp://127.0.0.1:%d" % ports[0],
                                    "cmd_address": "tcp://127.0.0.1:%d" % ports[1]}}
    start = ([os.path.join(HERE, "ros2_test.sh"), folder, str(slot)] if args.ros2
             else ["rostest", "star_nav_bringup"])
    cmd = start + [TESTS[args.test].format(robot=args.robot),
                   "world:=" + args.world, "sim_args:=" + " ".join(sim_args)]
    plan = None
    if args.test == "frontier":
        cmd.append("robot:=" + args.robot)
    if args.world == "rooms":
        plan = explore.house(seed, args)
        furniture = [round(v, 2) for item in plan["items"] for v in item["rect"]]
        cmd += ["seed:=%d" % seed,
                "not_counted:=" + json.dumps(furniture, separators=(",", ":"))]
    env = {"ROS_LOG_DIR": os.path.join(folder, "ros"),
           "ROS_TEST_RESULTS_DIR": os.path.join(folder, "results"),
           "STAR_NAV_TRACE": os.path.join(folder, "trace.jsonl")}
    return cmd, env, params, plan


def ros2_ready(robot):
    """Why nothing can run under ROS 2, or None."""
    cache = os.path.expanduser("~/.cache/star_nav")
    ws = os.environ.get("STAR_NAV_ROS2_WS", os.path.join(
        cache, "ros2_" + os.environ.get("STAR_NAV_ROS_DISTRO", "humble")))
    if shutil.which("docker") is None:
        return "docker not found: the runs under ROS 2 are in a container (docs/ROS2.md)"
    if not os.path.isdir(os.path.join(ws, "install", "star_nav_bringup")):
        return ("star_nav_bringup is not built under ROS 2: scripts/ros2/run.sh build "
                "--packages-up-to star_nav_bringup")
    if not os.path.isdir(os.path.join(cache, robot)):
        return "%s is not downloaded: ./scripts/setup_mujoco_env.sh --%s" % (robot, robot)
    return None


def run(args, name, params, seed, turn, slot):
    folder = os.path.join(args.out, name, "%s.%d.%d" % (args.world, seed, turn))
    shutil.rmtree(folder, ignore_errors=True)
    os.makedirs(folder)
    cmd, env, ports, plan = command(args, seed, slot, folder)
    env["STAR_NAV_PARAMS"] = json.dumps(merged(params, ports))
    log = os.path.join(folder, "run.log")
    started = time.time()
    with open(log, "w") as f:
        proc = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT,
                                env=dict(args.env, **env), start_new_session=True)
        args.running.add(proc)
        try:
            code = proc.wait(timeout=1500)
        except subprocess.TimeoutExpired:
            code = -1
            explore.stop(proc)
        args.running.discard(proc)
    out = {"variant": name, "world": args.world, "seed": seed, "run": turn, "robot": args.robot,
           "test": args.test, "ros": 2 if args.ros2 else 1, "passed": code == 0, "slot": slot,
           "wall_s": round(time.time() - started)}
    if plan:
        out["house"] = explore.size(plan)
    text = lab.read(log)
    # Under ROS 2 the test's line of numbers is in the run's own log
    out.update(explore.result(folder if args.ros2 else os.path.join(folder, "ros")))
    sim, trace = lab.parse_log(text), lab.Trace(env["STAR_NAV_TRACE"])
    passes = lab.with_context(sim["passes"], trace)
    out["touched"] = bool(sim["contacts"]) or out.get("contacts") not in (0, None)
    out["fell"] = sim["fell"] is not None
    # Its body on something: it went down. The simulator's fall is a height above the
    # floor, and does not show a robot that lies on a platform.
    out["down"] = any(c["part"] in ("TORSO", "base_link", "pelvis", "torso_link") for c in sim["contacts"])
    out["near_min"] = passes[0]["d"] if passes else None
    out["close"] = sum(p["d"] < CLOSE for p in passes)
    turns = [p["d"] for p in passes if lab.phase(p) == "turn"]
    out["close_turn"] = sum(d < CLOSE for d in turns)
    out["near_turn"] = min(turns + [args.near])
    out["near_limit"] = args.near
    if trace:
        turns = trace.turns()
        out["turns"] = len(turns)
        out["turn_s"] = round(sum(t["t1"] - t["t0"] for t in turns), 1)
        out["goals"] = len(trace.goals)
        out.setdefault("track_m", round(trace.track(), 1))
        out.setdefault("time_s", round(trace.times[-1] - trace.times[0]))
    if code != 0:
        out["why"] = explore.why(text, code)
    out["near"] = passes
    out["contacts_at"] = sim["contacts"][:5]
    out["folder"] = folder
    return out


def spread(runs, key, digits=3):
    values = [r[key] for r in runs if isinstance(r.get(key), (int, float))
              and not isinstance(r.get(key), bool)]
    if not values:
        return None
    return {"min": min(values), "median": round(lab.quantile(values, 0.5), digits),
            "mean": round(sum(values) / len(values), digits), "max": max(values)}


def summary(runs):
    return {
        "runs": len(runs), "passed": sum(r["passed"] for r in runs),
        "touched": sum(r["touched"] for r in runs), "fell": sum(r["fell"] for r in runs),
        "down": sum(bool(r.get("down")) for r in runs),
        "near_min": spread(runs, "near_min"), "close": spread(runs, "close"),
        "near_turn": spread(runs, "near_turn"), "close_turn": spread(runs, "close_turn"),
        "turns": spread(runs, "turns"),
        "coverage": spread(runs, "coverage"), "time_s": spread(runs, "time_s"),
        "track_m": spread(runs, "track_m"), "wall_s": spread(runs, "wall_s"),
        "failed": [{"seed": r["seed"], "run": r["run"], "why": r.get("why", "")}
                   for r in runs if not r["passed"]]}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--name", required=True, help="of this bench: its folder under --logs")
    ap.add_argument("--variant", type=variant, action="append", metavar="NAME=YAML",
                    help="ROS parameters by node, as YAML or JSON, or @FILE; '{}' is the "
                    "code as it is. Several: they take turns. Default: base='{}'")
    ap.add_argument("--test", choices=sorted(TESTS), default="frontier",
                    help="frontier exploration (default) or the waypoint mission")
    ap.add_argument("--world", choices=("rooms", "house"),
                    help="generated houses (default for frontier) or the fixed house")
    ap.add_argument("--seeds", type=explore.seeds, default=explore.seeds("1-5"), metavar="A-B",
                    help="generated houses to run: 1-10, or 3,7,9 (default: 1-5)")
    ap.add_argument("--robot", choices=("lite3", "t1", "as2", "g1"), default="lite3")
    ap.add_argument("--repeat", type=int, default=1, metavar="N", help="runs of each world")
    ap.add_argument("--ros2", action="store_true",
                    help="under ROS 2 Humble, in the container of scripts/ros2/run.sh")
    ap.add_argument("--jobs", type=int, default=1, metavar="N", help="runs side by side")
    ap.add_argument("--drop", type=int, default=0, metavar="N",
                    help="stop running a variant once N more of its runs than of the first "
                    "variant's failed, touched or fell (default: never)")
    ap.add_argument("--near", type=float, default=0.3, metavar="M",
                    help="log the passes nearer than this (default: %(default)s m)")
    ap.add_argument("--clutter", type=float, help="furniture of a generated house, 0 to 1")
    ap.add_argument("--no-terrain", action="store_true",
                    help="generated houses without the ramp and the steps")
    ap.add_argument("--logs", default=os.path.join(
        os.environ.get("STAR_NAV_TEST_LOG_DIR", "/tmp/star_nav_tests"), "lab"),
        help="where the benches go (default: %(default)s)")
    args = ap.parse_args()
    args.world = args.world or ("rooms" if args.test == "frontier" else "house")
    if args.test == "mission" and args.world == "rooms":
        ap.error("the waypoint mission does not run in generated houses (its rows cross walls)")
    if args.world == "house":
        args.seeds = [0]
    args.sim_args = " ".join(
        (["--clutter", str(args.clutter)] if args.clutter is not None else []) +
        (["--no-terrain"] if args.no_terrain else []))
    variants = args.variant or [("base", {})]
    args.out = os.path.join(args.logs, args.name)
    args.env = explore.ros_env()
    args.running = set()
    try:
        why = (ros2_ready(args.robot) if args.ros2 else explore.ready(args.robot, args.env)) or (
            args.world == "rooms" and explore.house(args.seeds[0], args) and None)
    except (OSError, ValueError, RuntimeError) as e:
        why = "the generator did not run: %s" % e
    if why:
        print(json.dumps({"error": why}))
        return 2
    os.makedirs(args.out, exist_ok=True)
    record = os.path.join(args.out, "runs.jsonl")
    runs = lab.runs_of(record) if os.path.isfile(record) else []
    done = {(r["variant"], r["world"], r["seed"], r["run"]) for r in runs}
    with open(os.path.join(args.out, "bench.json"), "w") as f:
        json.dump({"argv": sys.argv[1:], "variants": dict(variants), "sim_args": args.sim_args,
                   "near": args.near, "robot": args.robot, "test": args.test,
                   "ros": 2 if args.ros2 else 1}, f, indent=1)

    # Turn by turn and world by world, the variants one after the other, and
    # first each in its turn: no variant always runs first.
    todo = []
    for turn in range(1, args.repeat + 1):
        for i, seed in enumerate(args.seeds):
            shift = (turn + i) % len(variants)
            for name, params in variants[shift:] + variants[:shift]:
                if (name, args.world, seed, turn) not in done:
                    todo.append((name, params, seed, turn))
    slots = queue.Queue()
    for slot in range(args.jobs):
        slots.put(slot)
    lock = threading.Lock()
    dropped = {}

    def bad(name):
        return sum(not r["passed"] or r["touched"] or r["fell"] for r in runs
                   if r["variant"] == name)

    def one(job):
        with lock:
            if args.drop and job[0] not in dropped and \
                    bad(job[0]) - bad(variants[0][0]) >= args.drop:
                dropped[job[0]] = sum(r["variant"] == job[0] for r in runs)
                print(json.dumps({"dropped": job[0], "after_runs": dropped[job[0]]}),
                      file=sys.stderr, flush=True)
            if job[0] in dropped:
                return
        slot = slots.get()
        try:
            out = run(args, job[0], job[1], job[2], job[3], slot)
        finally:
            slots.put(slot)
        with lock:
            runs.append(out)
            with open(record, "a") as f:
                f.write(json.dumps(out) + "\n")
            brief = {k: v for k, v in out.items() if k not in ("near", "contacts_at", "house")}
            print(json.dumps(brief), file=sys.stderr, flush=True)

    try:
        with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
            list(pool.map(one, todo))
    except KeyboardInterrupt:
        for proc in list(args.running):
            explore.stop(proc)
        raise
    print(json.dumps({
        "name": args.name, "test": args.test, "world": args.world, "robot": args.robot,
        "ros": 2 if args.ros2 else 1,
        "sim_args": args.sim_args, "out": args.out, "dropped": dropped,
        "variants": {name: summary([r for r in runs if r["variant"] == name])
                     for name, _ in variants}}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
