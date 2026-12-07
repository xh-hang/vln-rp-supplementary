#!/usr/bin/env python3
"""Bake multiple OBJ/MTL textures into one atlas and one material.

Gazebo/OGRE misrenders this MP3D OBJ when the model uses 34 different
materials/textures across visuals (geometry is fine, textures smear). A single
atlas material renders coherently. Chunks from split_visual_obj.py each use one
material; this tool packs their textures into a grid, remaps each chunk's OBJ
texture coordinates into the atlas, and writes one material.

Usage:
  bake_atlas.py <split_model_dir> <out_model_dir> [--tile 512]
"""
import argparse
import math
import os
import re
import shutil

import numpy as np
from PIL import Image

USEMTL = re.compile(r"^usemtl\s+(\S+)")


def parse_mtl(path):
    mats = {}
    cur = None
    for line in open(path):
        s = line.strip()
        if s.startswith("newmtl "):
            cur = s.split(None, 1)[1]
            mats[cur] = None
        elif s.startswith("map_Kd ") and cur:
            mats[cur] = s.split(None, 1)[1]
    return mats


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("out")
    ap.add_argument("--tile", type=int, default=512)
    args = ap.parse_args()

    src_mesh = os.path.join(args.src, "meshes")
    out_mesh = os.path.join(args.out, "meshes")
    os.makedirs(out_mesh, exist_ok=True)
    mats = parse_mtl(os.path.join(src_mesh, "visual.mtl"))
    names = sorted(mats)
    n = len(names)
    cols = math.ceil(math.sqrt(n))
    rows = math.ceil(n / cols)
    T = args.tile
    W, H = cols * T, rows * T
    atlas = Image.new("RGB", (W, H), (255, 255, 255))
    tile_of = {}
    for i, name in enumerate(names):
        col, row = i % cols, i // cols
        tile_of[name] = (col, row)
        tex = mats[name]
        if not tex:
            continue
        im = Image.open(os.path.join(src_mesh, tex)).convert("RGB").resize((T, T), Image.LANCZOS)
        atlas.paste(im, (col * T, row * T))
    atlas.save(os.path.join(out_mesh, "atlas.png"))
    with open(os.path.join(out_mesh, "visual.mtl"), "w") as f:
        f.write("newmtl mat_atlas\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nd 1\nillum 1\nmap_Kd atlas.png\n")

    def remap_uv(u, v, col, row):
        # OBJ v=0 is the bottom of the texture; atlas is packed top-down.
        return ((col * T + u * T) / W,
                (H - (row + 1) * T + v * T) / H)

    count = 0
    for fn in sorted(os.listdir(src_mesh)):
        if not fn.endswith(".obj"):
            continue
        cur_mat = None
        out = []
        for line in open(os.path.join(src_mesh, fn)):
            s = line.strip()
            m = USEMTL.match(s)
            if m:
                cur_mat = m.group(1)
                continue
            if s.startswith("mtllib "):
                out.append("mtllib visual.mtl\n")
                continue
            if s.startswith("vt ") and cur_mat in tile_of:
                parts = line.split()
                u, v = float(parts[1]), float(parts[2])
                col, row = tile_of[cur_mat]
                u2, v2 = remap_uv(u, v, col, row)
                out.append(f"vt {u2:.6f} {v2:.6f}\n")
                continue
            out.append(line)
        # ensure one material at the top
        body = "".join(out)
        body = body.replace("mtllib visual.mtl\n", "mtllib visual.mtl\n", 1)
        if "usemtl mat_atlas" not in body:
            # insert after the object line
            lines = body.splitlines(True)
            for i, l in enumerate(lines):
                if l.startswith("o "):
                    lines.insert(i + 1, "usemtl mat_atlas\n")
                    break
            body = "".join(lines)
        open(os.path.join(out_mesh, fn), "w").write(body)
        count += 1
    # SDF/config copied, model name unchanged; URI prefix uses out dir basename
    shutil.copy2(os.path.join(args.src, "model.sdf"), os.path.join(args.out, "model.sdf"))
    shutil.copy2(os.path.join(args.src, "model.config"), os.path.join(args.out, "model.config"))
    print({"chunks": count, "atlas": (W, H), "tiles": n, "out": args.out})


if __name__ == "__main__":
    main()
