#!/usr/bin/env python3
"""Build the 0.05 m occupancy grid and Nav2 PGM/YAML for one scene."""

from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from navcore.geometry import GridSpec  # noqa: E402
from navcore.occupancy import build_occupancy, floor_band  # noqa: E402


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--collision", required=True)
    ap.add_argument("--episodes", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--res", type=float, default=0.05)
    ap.add_argument("--robot-radius", type=float, default=0.40)
    ap.add_argument("--headroom", type=float, default=0.30)
    ap.add_argument("--margin", type=float, default=0.5)
    args = ap.parse_args()

    import open3d as o3d

    episodes = [json.loads(line) for line in open(args.episodes)]
    floor_z = floor_band(episodes)
    mesh = o3d.io.read_triangle_mesh(args.collision)
    minb = np.asarray(mesh.get_min_bound(), dtype=float)
    maxb = np.asarray(mesh.get_max_bound(), dtype=float)
    origin = (float(minb[0] - args.margin), float(minb[1] - args.margin))
    nx = int(np.ceil((maxb[0] - minb[0] + 2 * args.margin) / args.res))
    ny = int(np.ceil((maxb[1] - minb[1] + 2 * args.margin) / args.res))
    spec = GridSpec(origin, args.res, nx, ny)
    print(
        json.dumps(
            {
                "scene_bounds": [minb.tolist(), maxb.tolist()],
                "floor_z": floor_z,
                "grid": {"origin": origin, "res": args.res, "nx": nx, "ny": ny},
            }
        ),
        flush=True,
    )

    occ = build_occupancy(
        args.collision,
        floor_z,
        spec,
        robot_radius=args.robot_radius,
        headroom_m=args.headroom,
    )
    os.makedirs(args.out, exist_ok=True)
    maps = os.path.join(args.out, "maps")
    os.makedirs(maps, exist_ok=True)
    np.savez(
        os.path.join(args.out, "occupancy.npz"),
        origin=np.array(spec.origin),
        res=spec.res,
        nx=nx,
        ny=ny,
        floor_z=floor_z,
        free=occ.free,
        floor=occ.floor,
        clearance=occ.clearance,
    )
    occ.write_pgm_yaml(
        os.path.join(maps, "occupancy.pgm"),
        os.path.join(maps, "occupancy.yaml"),
    )
    c = occ.clearance[occ.floor]
    stats = {
        "free_frac": float(occ.free.mean()),
        "floor_frac": float(occ.floor.mean()),
        "clearance_p05": float(np.percentile(c, 5)) if c.size else None,
        "clearance_p50": float(np.percentile(c, 50)) if c.size else None,
        "pgm": os.path.join(maps, "occupancy.pgm"),
        "yaml": os.path.join(maps, "occupancy.yaml"),
    }
    print(json.dumps(stats), flush=True)


if __name__ == "__main__":
    main()
