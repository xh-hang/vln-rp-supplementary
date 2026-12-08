#!/usr/bin/env python3
"""Build the global node graph and Nav2 map for mp3d_8194nk5LbLH."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
from collections import deque

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from navcore.geometry import GridSpec, astar, path_length_cells  # noqa: E402
from navcore.graph_build import (  # noqa: E402
    build_edges,
    sample_nodes,
    segment_rooms,
    write_graph,
)
from navcore.occupancy import Occupancy, build_occupancy, floor_band  # noqa: E402


def load_occupancy(path: str) -> Occupancy:
    z = np.load(path)
    spec = GridSpec(
        (float(z["origin"][0]), float(z["origin"][1])),
        float(z["res"]),
        int(z["nx"]),
        int(z["ny"]),
    )
    return Occupancy(
        spec,
        float(z["floor_z"]),
        z["free"],
        z["floor"],
        z["clearance"],
    )


def make_spec(collision: str, res: float, margin: float) -> GridSpec:
    import open3d as o3d

    mesh = o3d.io.read_triangle_mesh(collision)
    minb = np.asarray(mesh.get_min_bound(), dtype=float)
    maxb = np.asarray(mesh.get_max_bound(), dtype=float)
    origin = (float(minb[0] - margin), float(minb[1] - margin))
    nx = int(np.ceil((maxb[0] - minb[0] + 2 * margin) / res))
    ny = int(np.ceil((maxb[1] - minb[1] + 2 * margin) / res))
    return GridSpec(origin, res, nx, ny)


def graph_components(nodes) -> list[int]:
    adj = {n.id: set(n.neighbors) for n in nodes}
    seen: set[int] = set()
    sizes: list[int] = []
    for start in adj:
        if start in seen:
            continue
        q = deque([start])
        seen.add(start)
        size = 0
        while q:
            cur = q.popleft()
            size += 1
            for nb in adj.get(cur, ()):
                if nb not in seen:
                    seen.add(nb)
                    q.append(nb)
        sizes.append(size)
    return sorted(sizes, reverse=True)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--episodes", required=True)
    ap.add_argument("--collision", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--res", type=float, default=0.05)
    ap.add_argument("--robot-radius", type=float, default=0.40)
    ap.add_argument("--spacing", type=float, default=1.35)
    ap.add_argument("--knn", type=int, default=8)
    ap.add_argument("--door-erode", type=float, default=0.45)
    ap.add_argument("--margin", type=float, default=0.5)
    ap.add_argument("--rebuild-occupancy", action="store_true")
    args = ap.parse_args()

    episodes = [json.loads(line) for line in open(args.episodes)]
    scan = episodes[0]["scan"]
    floor_z = floor_band(episodes)
    os.makedirs(args.out, exist_ok=True)

    npz = os.path.join(args.out, "occupancy.npz")
    if os.path.exists(npz) and not args.rebuild_occupancy:
        occ = load_occupancy(npz)
        print(json.dumps({"occupancy": "reused", "path": npz}), flush=True)
    else:
        spec = make_spec(args.collision, args.res, args.margin)
        occ = build_occupancy(
            args.collision,
            floor_z,
            spec,
            robot_radius=args.robot_radius,
        )
        np.savez(
            npz,
            origin=np.array(spec.origin),
            res=spec.res,
            nx=spec.nx,
            ny=spec.ny,
            floor_z=floor_z,
            free=occ.free,
            floor=occ.floor,
            clearance=occ.clearance,
        )

    maps = os.path.join(args.out, "maps")
    os.makedirs(maps, exist_ok=True)
    occ.write_pgm_yaml(
        os.path.join(maps, "occupancy.pgm"),
        os.path.join(maps, "occupancy.yaml"),
    )

    labels, rooms, portals = segment_rooms(occ, door_erode_m=args.door_erode)
    nodes = sample_nodes(occ, rooms, portals, spacing_m=args.spacing)
    edges = build_edges(occ, nodes, occ.spec, knn=args.knn)

    sha = hashlib.sha256(open(args.collision, "rb").read()).hexdigest()
    graph = {
        "scene": scan,
        "grid": {
            "origin": list(occ.spec.origin),
            "res": occ.spec.res,
            "nx": occ.spec.nx,
            "ny": occ.spec.ny,
        },
        "floors": [{"id": 0, "z": floor_z}],
        "rooms": rooms,
        "nodes": [
            {
                "id": n.id,
                "xyz": list(n.xyz),
                "floor": n.floor,
                "room": n.room,
                "clearance": n.clearance,
                "portal": n.portal,
                "neighbors": n.neighbors,
            }
            for n in nodes
        ],
        "edges": [
            {
                "a": e.a,
                "b": e.b,
                "length": e.length,
                "path": [list(p) for p in e.path],
            }
            for e in edges
        ],
        "meta": {
            "built_at": __import__("datetime").datetime.now().isoformat(timespec="seconds"),
            "collision_sha256": sha,
            "robot_radius": args.robot_radius,
            "spacing_m": args.spacing,
            "knn": args.knn,
            "door_erode_m": args.door_erode,
            "episode_count": len(episodes),
        },
        "nav2_map": {
            "pgm": "maps/occupancy.pgm",
            "yaml": "maps/occupancy.yaml",
            "resolution": occ.spec.res,
            "origin": [occ.spec.origin[0], occ.spec.origin[1], 0.0],
        },
    }
    write_graph(graph, os.path.join(args.out, "global_nodes.json"))

    by_id = {n.id: n for n in nodes}
    checks = []
    for ep in episodes:
        zs = [p[2] for p in ep["reference_path_xyz"]]
        if max(zs) - min(zs) >= 0.4:
            continue
        sx, sy = float(ep["start_xyz_yaw"][0]), float(ep["start_xyz_yaw"][1])
        gx, gy, _ = ep["goals_xyz"][0]
        sn = min(nodes, key=lambda n: math.hypot(n.xyz[0] - sx, n.xyz[1] - sy))
        gn = min(nodes, key=lambda n: math.hypot(n.xyz[0] - gx, n.xyz[1] - gy))
        start_snap = math.hypot(sn.xyz[0] - sx, sn.xyz[1] - sy)
        goal_snap = math.hypot(gn.xyz[0] - gx, gn.xyz[1] - gy)
        p = astar(
            occ.free,
            occ.spec.world_to_cell(sn.xyz[0], sn.xyz[1]),
            occ.spec.world_to_cell(gn.xyz[0], gn.xyz[1]),
        )
        checks.append(
            {
                "episode_id": ep["episode_id"],
                "trajectory_id": ep.get("trajectory_id"),
                "start_snap_m": round(start_snap, 3),
                "goal_snap_m": round(goal_snap, 3),
                "snap_ok": bool(start_snap <= 0.6 and goal_snap <= 0.6),
                "connected": p is not None,
                "astar_len_m": round(path_length_cells(p, occ.spec), 3) if p else None,
            }
        )

    comps = graph_components(nodes)
    summary = {
        "nodes": len(nodes),
        "edges": len(edges),
        "rooms": len(rooms),
        "portals": len(portals),
        "node_components": comps[:10],
        "largest_node_component_frac": comps[0] / len(nodes) if nodes else 0.0,
        "flat_total": len(checks),
        "flat_connected": sum(1 for c in checks if c["connected"]),
        "flat_snap_ok": sum(1 for c in checks if c["snap_ok"]),
    }
    with open(os.path.join(args.out, "graph_check.json"), "w") as f:
        json.dump({"summary": summary, "episodes": checks}, f, indent=2)
    print(json.dumps(summary), flush=True)


if __name__ == "__main__":
    main()
