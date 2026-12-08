#!/usr/bin/env python3
"""Stage A route sweep: run, select, and repeat one successful instruction."""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from navcore.graph import GlobalGraph  # noqa: E402
from navcore.models import Pose2D  # noqa: E402
from navcore.routes import ROUTES  # noqa: E402


def load(path):
    with open(path) as f:
        return [json.loads(line) for line in f]


def candidate_table(episodes, graph):
    by_id = {e["episode_id"]: e for e in episodes}
    rows = []
    for route in ROUTES:
        ep = by_id[route["episode_ids"][0]]
        sx, sy, sz, syaw = [float(v) for v in ep["start_xyz_yaw"]]
        gx, gy, gz = [float(v) for v in ep["goals_xyz"][0]]
        sn = graph.nearest_node(Pose2D(sx, sy, syaw))
        gn = graph.nearest_node(Pose2D(gx, gy, 0.0))
        length = graph.a_star_length(sn, gn)
        snap_start = math.hypot(
            graph.node_xyz(sn)[0] - sx, graph.node_xyz(sn)[1] - sy
        )
        snap_goal = math.hypot(
            graph.node_xyz(gn)[0] - gx, graph.node_xyz(gn)[1] - gy
        )
        rows.append(
            {
                "route_id": route["route_id"],
                "episode_ids": route["episode_ids"],
                "instruction": ep["instruction"].strip(),
                "start_node": sn,
                "goal_node": gn,
                "start_snap_m": round(snap_start, 3),
                "goal_snap_m": round(snap_goal, 3),
                "astar_len_m": round(length, 3) if length else None,
                "connected": length is not None,
                "in_band": bool(length is not None and 3.0 <= length <= 12.0),
            }
        )
    return rows


def run_one(args, episode_id, run_id):
    cmd = [
        sys.executable,
        os.path.join(ROOT, "scripts", "run_stage_a.py"),
        "--episode-id",
        str(episode_id),
        "--run-id",
        run_id,
        "--out-dir",
        args.out_dir,
        "--max-decisions",
        str(args.max_decisions),
        "--timeout",
        str(args.timeout),
    ]
    started = time.time()
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=args.timeout + 120,
        )
        lines = [ln for ln in proc.stdout.strip().splitlines() if ln.strip()]
        data = json.loads(lines[-1]) if lines else {}
        metrics = data.get("metrics", {})
        run_dir = data.get("run_dir")
        rc = proc.returncode
        err = proc.stderr[-1000:]
    except Exception as exc:
        metrics = {}
        run_dir = None
        rc = -1
        err = str(exc)
    return {
        "episode_id": episode_id,
        "run_id": run_id,
        "run_dir": run_dir,
        "metrics": metrics,
        "strict": bool(metrics.get("strict_success")),
        "rc": rc,
        "elapsed_s": round(time.time() - started, 1),
        "error": err,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--out-dir",
        default=os.path.join(
            ROOT, "out", "experiments", "global_node_deepseek_stage0"
        ),
    )
    ap.add_argument(
        "--episodes",
        default=os.path.join(ROOT, "out", "episodes", "8194nk5LbLH.jsonl"),
    )
    ap.add_argument(
        "--graph-json",
        default=os.path.join(
            ROOT,
            "out",
            "experiments",
            "global_node_deepseek_stage0",
            "global_nodes.json",
        ),
    )
    ap.add_argument(
        "--occupancy-pgm",
        default=os.path.join(
            ROOT,
            "out",
            "experiments",
            "global_node_deepseek_stage0",
            "maps",
            "occupancy.pgm",
        ),
    )
    ap.add_argument(
        "--occupancy-yaml",
        default=os.path.join(
            ROOT,
            "out",
            "experiments",
            "global_node_deepseek_stage0",
            "maps",
            "occupancy.yaml",
        ),
    )
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--max-attempts-per-route", type=int, default=2)
    ap.add_argument("--runs", type=int, default=3)
    ap.add_argument("--max-decisions", type=int, default=10)
    ap.add_argument("--timeout", type=float, default=300.0)
    ap.add_argument("--prefix", default="sweep")
    args = ap.parse_args()

    episodes = load(args.episodes)
    graph = GlobalGraph.load(
        args.graph_json, args.occupancy_pgm, args.occupancy_yaml
    )
    table = candidate_table(episodes, graph)
    os.makedirs(os.path.join(args.out_dir, "stage_a"), exist_ok=True)
    with open(
        os.path.join(args.out_dir, "stage_a", "candidate_table.json"), "w"
    ) as f:
        json.dump(table, f, indent=2)
    print(json.dumps(table, indent=2))
    if args.dry_run:
        return 0

    candidates = sorted(
        [r for r in table if r["in_band"]],
        key=lambda r: r["astar_len_m"],
    )
    runs = []
    selected = None
    route_status = {}
    for row in candidates:
        rid = row["route_id"]
        route_status[rid] = "failed"
        for eid in row["episode_ids"][: args.max_attempts_per_route]:
            rid_run = f"{args.prefix}_r{rid}_e{eid}"
            first = run_one(args, eid, rid_run + "_1")
            runs.append(first)
            if first["strict"]:
                reps = [first]
                for k in range(2, args.runs + 1):
                    r = run_one(args, eid, f"{rid_run}_{k}")
                    runs.append(r)
                    reps.append(r)
                n_ok = sum(1 for r in reps if r["strict"])
                if n_ok >= 2:
                    selected = {
                        "route_id": rid,
                        "episode_id": eid,
                        "instruction": row["instruction"],
                        "runs": [r["run_dir"] for r in reps],
                        "strict_ok": n_ok,
                    }
                    route_status[rid] = "selected"
                    break
        if selected:
            break

    summary = {
        "candidate_table": table,
        "selected": selected,
        "route_status": route_status,
        "runs": runs,
        "params": {
            "max_attempts_per_route": args.max_attempts_per_route,
            "runs": args.runs,
            "max_decisions": args.max_decisions,
            "timeout_s": args.timeout,
        },
    }
    with open(
        os.path.join(args.out_dir, "stage_a", "stage_a_summary.json"), "w"
    ) as f:
        json.dump(summary, f, indent=2)
    lines = ["# Stage A sweep", ""]
    if selected:
        lines += [
            f"Selected route {selected['route_id']} episode "
            f"{selected['episode_id']} ({selected['strict_ok']}/"
            f"{args.runs} strict).",
            "",
            f"Instruction: {selected['instruction']}",
        ]
    else:
        lines.append("No route reached 2/3 strict success.")
    lines += ["", "| route | astar_m | in_band | status |", "|---|---|---|---|"]
    for row in table:
        lines.append(
            f"| {row['route_id']} | {row['astar_len_m']} | "
            f"{row['in_band']} | {route_status.get(row['route_id'], 'skipped')} |"
        )
    with open(os.path.join(args.out_dir, "stage_a", "report.md"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print(json.dumps({"selected": selected}, indent=2))
    return 0 if selected else 1


if __name__ == "__main__":
    sys.exit(main())
