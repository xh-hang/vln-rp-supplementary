#!/usr/bin/env python3
"""Run one Stage A episode in Gazebo/Nav2 and write metrics."""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import shlex
import signal
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from navcore.graph import GlobalGraph  # noqa: E402
from navcore.metrics import (  # noqa: E402
    final_distance,
    max_speed,
    path_length,
    success_flags,
)
from navcore.models import Pose2D  # noqa: E402


STALE_PATTERNS = (
    # package node executables (planner_node, status_node, ...)
    "go2_llm_nav/lib",
    "planner_node",
    "status_node",
    "safety_guard",
    "instruction_node",
    "tf_map_odom",
    "static_map_publisher",
    "gt_odom",
    # nav2 / robot_state_publisher / spawn / ros2 launch
    "opt/ros/humble",
    "gzserver",
    "gzclient",
    "ros2 launch",
    "activate_nav",
    # X server left over from a killed launch (stale :99 -> XIO crash)
    "Xvfb",
    "xvfb-run",
)


def kill_stale_nodes() -> None:
    """Kill nodes left over from previous launches.

    The package executables live under install/go2_llm_nav/lib, not under
    /opt/ros/humble, so a plain ROS cleanup misses them. Twenty stale
    planner_node processes were once competing on /camera, /instruction and
    /navigate_to_pose at the same time; every launch must start from zero.
    """
    for pattern in STALE_PATTERNS:
        subprocess.run(
            ["pkill", "-9", "-f", pattern],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    for n in range(99, 110):
        for path in (f"/tmp/.X{n}-lock", f"/tmp/.X11-unix/X{n}"):
            try:
                os.remove(path)
            except OSError:
                pass
    time.sleep(1.0)


def read_metrics(run_dir: str):
    path = os.path.join(run_dir, "metrics.json")
    if os.path.exists(path):
        with open(path) as f:
            return json.load(f), "status_node"
    return None, None


def compute_from_files(run_dir: str, goal: list[float], elapsed: float):
    samples: list[tuple[float, Pose2D]] = []
    odom = os.path.join(run_dir, "odom.csv")
    if os.path.exists(odom):
        with open(odom) as f:
            next(f, None)
            for line in f:
                parts = line.strip().split(",")
                if len(parts) == 4:
                    t, x, y, yaw = map(float, parts)
                    samples.append((t, Pose2D(x, y, yaw)))
    poses = [p for _, p in samples]
    dist = final_distance(poses[-1], tuple(goal)) if poses else None
    outcome = "timeout"
    meta_path = os.path.join(run_dir, "run_meta.json")
    if os.path.exists(meta_path):
        try:
            with open(meta_path) as f:
                meta = json.load(f)
            outcome = meta.get("config", {}).get("outcome", outcome)
        except Exception:
            pass
    stopped = outcome == "success_stop"
    flags = (
        success_flags(dist, stopped)
        if dist is not None
        else {"r2r_success": False, "strict_success": False}
    )
    decisions = 0
    dec_path = os.path.join(run_dir, "decisions.jsonl")
    if os.path.exists(dec_path):
        with open(dec_path) as f:
            decisions = sum(1 for _ in f)
    return {
        "outcome": outcome,
        "stopped": stopped,
        "final_dist_m": dist,
        "r2r_success": flags["r2r_success"],
        "strict_success": flags["strict_success"],
        "path_length_m": path_length(poses) if poses else None,
        "max_speed_mps": max_speed(samples) if samples else None,
        "wall_s": round(elapsed, 2),
        "decisions": decisions,
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--episode-id", type=int, required=True)
    ap.add_argument("--run-id", default=None)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--max-decisions", type=int, default=20)
    ap.add_argument("--timeout", type=float, default=900.0)
    ap.add_argument(
        "--goal-hint",
        action="store_true",
        help="give the evaluation goal region to the policy (Stage A aid)",
    )
    ap.add_argument("--instruction", default=None)
    ap.add_argument("--spawn-node", type=int, default=None)
    ap.add_argument("--domain-id", type=int, default=77)
    ap.add_argument("--gazebo-master-uri", default=None)
    ap.add_argument(
        "--repo", default=os.path.expanduser("~/workspace/matterport3D2world")
    )
    ap.add_argument(
        "--episodes", default=None
    )
    ap.add_argument("--graph-json", default=None)
    ap.add_argument("--occupancy-pgm", default=None)
    ap.add_argument("--occupancy-yaml", default=None)
    ap.add_argument("--gazebo-models", default=None)
    ap.add_argument("--api-key", default=None)
    args = ap.parse_args()
    kill_stale_nodes()

    run_id = args.run_id or time.strftime("%Y%m%d_%H%M%S")
    episodes_path = args.episodes or os.path.join(
        args.repo, "out", "episodes", "8194nk5LbLH.jsonl"
    )
    base_exp = os.path.join(
        args.repo, "out", "experiments", "global_node_deepseek_stage0"
    )
    graph_json = args.graph_json or os.path.join(base_exp, "global_nodes.json")
    pgm = args.occupancy_pgm or os.path.join(base_exp, "maps", "occupancy.pgm")
    yml = args.occupancy_yaml or os.path.join(base_exp, "maps", "occupancy.yaml")
    gazebo_models = args.gazebo_models or os.path.join(
        args.repo, "out", "models"
    )

    with open(episodes_path) as f:
        episodes = [json.loads(line) for line in f]
    ep = next(e for e in episodes if e["episode_id"] == args.episode_id)
    instruction = (args.instruction or ep["instruction"]).strip()
    sx, sy, sz, syaw = [float(v) for v in ep["start_xyz_yaw"]]
    goal = [float(v) for v in ep["goals_xyz"][0]]
    goal_radius = float(ep["goal_radii"][0])

    graph = GlobalGraph.load(graph_json, pgm, yml)
    spawn_node = args.spawn_node
    if spawn_node is None:
        spawn_node = graph.nearest_node(Pose2D(sx, sy, syaw), max_dist=1.5)
    node_xyz = graph.node_xyz(spawn_node)
    spawn_x, spawn_y, spawn_z = node_xyz

    run_dir = os.path.join(
        args.out_dir, "stage_a", "runs", str(args.episode_id), run_id
    )
    os.makedirs(run_dir, exist_ok=True)
    goal_json = os.path.join(run_dir, "goal.json")
    with open(goal_json, "w") as f:
        json.dump(
            {
                "episode_id": args.episode_id,
                "goal_xyz": goal,
                "goal_radius": goal_radius,
            },
            f,
        )

    key = args.api_key or os.environ.get("OPENAI_API_KEY", "")
    if not key:
        secret = os.path.expanduser("~/.config/go2_llm_nav/deepseek.env")
        if os.path.exists(secret):
            with open(secret) as f:
                for line in f:
                    if line.startswith("OPENAI_API_KEY="):
                        key = line.split("=", 1)[1].strip()
    for pattern in ("/dev/shm/fastrtps_*", "/dev/shm/sem.fastrtps_*"):
        for path in glob.glob(pattern):
            try:
                os.remove(path)
            except OSError:
                pass
    env = dict(os.environ)
    env.update(
        {
            "ROS_DOMAIN_ID": str(args.domain_id),
            "ROS_LOCALHOST_ONLY": "1",
            # FastDDS shared-memory ports leak across killed launches on this
            # host; UDP-only avoids "Failed init_port fastrtps_port..." and
            # the resulting silent loss of odom/camera/TF to the planner.
            "FASTDDS_BUILTIN_TRANSPORTS": "UDPv4",
            "LIBGL_ALWAYS_SOFTWARE": "1",
            "GALLIUM_DRIVER": "llvmpipe",
            "GAZEBO_MODEL_PATH": gazebo_models,
            "GAZEBO_MODEL_DATABASE_URI": "",
            "NAVCORE_ROOT": args.repo,
        }
    )
    if key:
        env["OPENAI_API_KEY"] = key
    if args.gazebo_master_uri:
        env["GAZEBO_MASTER_URI"] = args.gazebo_master_uri

    ws = os.path.join(args.repo, "ros2_ws")
    launch_args = [
        "use_nav2:=true",
        "gazebo_verbose:=false",
        "model_name:=probe",
        f"spawn_x:={spawn_x:.4f}",
        f"spawn_y:={spawn_y:.4f}",
        f"spawn_z:={spawn_z:.4f}",
        f"spawn_yaw:={syaw:.4f}",
        f"graph_json:={shlex.quote(graph_json)}",
        f"occupancy_pgm:={shlex.quote(pgm)}",
        f"occupancy_yaml:={shlex.quote(yml)}",
        f"instruction:={shlex.quote(instruction)}",
        f"run_dir:={shlex.quote(run_dir)}",
        f"goal_json:={shlex.quote(goal_json)}",
        f"max_decisions:={args.max_decisions}",
        "use_goal_hint:=true" if args.goal_hint else "use_goal_hint:=false",
    ]
    shell = (
        "source /opt/ros/humble/setup.bash && "
        f"source {shlex.quote(os.path.join(ws, 'install', 'setup.bash'))} && "
        "exec xvfb-run -a -s '-screen 0 1280x1024x24 -noreset' "
        "ros2 launch go2_llm_nav nav_demo.launch.py " + " ".join(launch_args)
    )
    log_path = os.path.join(run_dir, "launch.log")
    t0 = time.time()
    with open(log_path, "w") as log:
        proc = subprocess.Popen(
            ["bash", "-lc", shell],
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        metrics = None
        activator = None
        while time.time() - t0 < args.timeout:
            if activator is None and time.time() - t0 > 20.0:
                activate_shell = (
                    "source /opt/ros/humble/setup.bash && "
                    f"source {shlex.quote(os.path.join(ws, 'install', 'setup.bash'))} && "
                    f"python3 {shlex.quote(os.path.join(args.repo, 'scripts', 'activate_nav.py'))}"
                )
                activator = subprocess.Popen(
                    ["bash", "-lc", activate_shell],
                    env=env,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                )
            metrics, _ = read_metrics(run_dir)
            if metrics is not None:
                break
            if proc.poll() is not None:
                break
            time.sleep(2.0)
        if activator is not None and activator.poll() is None:
            try:
                os.killpg(os.getpgid(activator.pid), signal.SIGKILL)
            except Exception:
                pass
        elapsed = time.time() - t0
        if proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                proc.wait(timeout=20)
            except Exception:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    pass
        rc = proc.poll()

    if metrics is None:
        metrics = compute_from_files(run_dir, goal, elapsed)
        with open(os.path.join(run_dir, "metrics.json"), "w") as f:
            json.dump(metrics, f, indent=2)
        source = "runner"
    else:
        source = "status_node"
    runner = {
        "episode_id": args.episode_id,
        "run_id": run_id,
        "instruction": instruction,
        "spawn_node": spawn_node,
        "spawn_xyz": node_xyz,
        "goal_xyz": goal,
        "max_decisions": args.max_decisions,
        "timeout_s": args.timeout,
        "elapsed_s": round(elapsed, 2),
        "exit_code": rc,
        "metrics_source": source,
        "command": shell,
    }
    with open(os.path.join(run_dir, "runner.json"), "w") as f:
        json.dump(runner, f, indent=2)
    print(json.dumps({"run_dir": run_dir, "metrics": metrics}))
    return 0 if metrics else 1


if __name__ == "__main__":
    sys.exit(main())
