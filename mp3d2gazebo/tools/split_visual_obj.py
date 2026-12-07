#!/usr/bin/env python3
"""Split a Matterport OBJ into <65k-vertex chunk OBJs and emit a multi-visual SDF.

Gazebo/OGRE's OBJ path can misrender a single mesh with >65k vertices (index
overflow symptoms: triangles connecting distant vertices, smeared textures).
The MP3D OBJ is already organized into 34 primitives, each <28k vertices; this
tool writes one OBJ per primitive with local indices and one <visual> per mesh.

Usage:
  split_visual_obj.py <singlesided.obj> <out_model_dir> [--double-sided]
"""
import argparse
import os
import re

FACE = re.compile(r"^f\s+(.*)$")


def parse_face(toks):
    idx = []
    for t in toks:
        p = t.split("/")
        v = int(p[0])
        vt = int(p[1]) if len(p) > 1 and p[1] else 0
        vn = int(p[2]) if len(p) > 2 and p[2] else 0
        idx.append((v, vt, vn))
    return idx


def fmt(idx):
    out = []
    for v, vt, vn in idx:
        if vt and vn:
            out.append(f"{v}/{vt}/{vn}")
        elif vt:
            out.append(f"{v}/{vt}")
        elif vn:
            out.append(f"{v}//{vn}")
        else:
            out.append(str(v))
    return " ".join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("outdir")
    ap.add_argument("--double-sided", action="store_true")
    ap.add_argument("--max-vertices", type=int, default=60000)
    args = ap.parse_args()

    meshdir = os.path.join(args.outdir, "meshes")
    os.makedirs(meshdir, exist_ok=True)

    lines = open(args.src).read().splitlines()
    verts = [l for l in lines if l.startswith("v ")]
    vts = [l for l in lines if l.startswith("vt ")]
    vns = [l for l in lines if l.startswith("vn ")]

    # Walk objects, collecting faces and referenced original indices.
    objects = []
    cur = None
    cur_faces = []
    cur_usemtl = None
    cur_v, cur_vt, cur_vn = set(), set(), set()
    for line in lines:
        s = line.strip()
        if s.startswith("o "):
            if cur is not None:
                objects.append((cur, cur_usemtl, cur_faces, cur_v, cur_vt, cur_vn))
            cur = s[2:]
            cur_faces, cur_usemtl = [], None
            cur_v, cur_vt, cur_vn = set(), set(), set()
        elif s.startswith("usemtl "):
            cur_usemtl = s.split(None, 1)[1]
        elif s.startswith("f "):
            face = parse_face(s.split()[1:])
            cur_faces.append(face)
            for v, vt, vn in face:
                cur_v.add(v)
                if vt:
                    cur_vt.add(vt)
                if vn:
                    cur_vn.add(vn)
    if cur is not None:
        objects.append((cur, cur_usemtl, cur_faces, cur_v, cur_vt, cur_vn))

    chunks = []
    for oi, (name, usemtl, faces, vset, vtset, vnset) in enumerate(objects):
        if not faces:
            continue
        # If a primitive is too large, split its faces into vertex-bounded chunks.
        pieces = []
        piece_faces, piece_v = [], set()
        for face in faces:
            fv = {v for v, _, _ in face}
            if piece_faces and len(piece_v | fv) > args.max_vertices:
                pieces.append((piece_faces, piece_v))
                piece_faces, piece_v = [], set()
            piece_faces.append(face)
            piece_v |= fv
        if piece_faces:
            pieces.append((piece_faces, piece_v))

        for pi, (pfaces, pv) in enumerate(pieces):
            # local index maps for this piece
            vlist = sorted(pv)
            vtlist = sorted({vt for f in pfaces for _, vt, _ in f if vt})
            vnlist = sorted({vn for f in pfaces for _, _, vn in f if vn})
            vmap = {g: i + 1 for i, g in enumerate(vlist)}
            vtmap = {g: i + 1 for i, g in enumerate(vtlist)}
            vnmap = {g: i + 1 for i, g in enumerate(vnlist)}
            base = f"chunk{oi:02d}" + (f"_p{pi}" if len(pieces) > 1 else "")
            fn = base + ".obj"
            with open(os.path.join(meshdir, fn), "w") as fo:
                fo.write(f"# chunk of {os.path.basename(args.src)}\nmtllib visual.mtl\n")
                fo.write(f"o {base}\n")
                if usemtl:
                    fo.write(f"usemtl {usemtl}\n")
                for g in vlist:
                    fo.write(verts[g - 1] + "\n")
                for g in vtlist:
                    fo.write(vts[g - 1] + "\n")
                for g in vnlist:
                    fo.write(vns[g - 1] + "\n")
                local = [parse_face([fmt([(vmap[v], vtmap.get(vt, 0), vnmap.get(vn, 0))])
                                     for v, vt, vn in f]) for f in []]
                for face in pfaces:
                    toks = []
                    for v, vt, vn in face:
                        toks.append(fmt([(vmap[v], vtmap.get(vt, 0), vnmap.get(vn, 0))]))
                    fo.write("f " + " ".join(toks) + "\n")
                if args.double_sided:
                    base_vn = len(vnlist)
                    for face in pfaces:
                        toks = []
                        for v, vt, vn in reversed(face):
                            toks.append(fmt([(vmap[v], vtmap.get(vt, 0),
                                              (vnmap[vn] + base_vn) if vn else 0)]))
                        fo.write("f " + " ".join(toks) + "\n")
                    # negated normals appended after originals
                    # (written above already; append now for reversed faces)
                    # NOTE: files are written in one pass, so reversed normals
                    # must have been emitted before faces. Handled below via
                    # a second pass rewrite.
            chunks.append((base, fn, usemtl, pfaces, vlist, vtlist, vnlist, vmap, vtmap, vnmap))
            if args.double_sided:
                # rewrite with negated normals appended before faces
                with open(os.path.join(meshdir, fn), "w") as fo:
                    fo.write(f"# chunk of {os.path.basename(args.src)}\nmtllib visual.mtl\n")
                    fo.write(f"o {base}\n")
                    if usemtl:
                        fo.write(f"usemtl {usemtl}\n")
                    for g in vlist:
                        fo.write(verts[g - 1] + "\n")
                    for g in vtlist:
                        fo.write(vts[g - 1] + "\n")
                    for g in vnlist:
                        fo.write(vns[g - 1] + "\n")
                    for g in vnlist:
                        parts = vns[g - 1].split()
                        fo.write(f"vn {-float(parts[1]):.5f} {-float(parts[2]):.5f} {-float(parts[3]):.5f}\n")
                    for face in pfaces:
                        toks = [fmt([(vmap[v], vtmap.get(vt, 0), vnmap.get(vn, 0))]) for v, vt, vn in face]
                        fo.write("f " + " ".join(toks) + "\n")
                    base_vn = len(vnlist)
                    for face in pfaces:
                        toks = [fmt([(vmap[v], vtmap.get(vt, 0), (vnmap[vn] + base_vn) if vn else 0)])
                                for v, vt, vn in reversed(face)]
                        fo.write("f " + " ".join(toks) + "\n")

    # SDF with one visual per chunk
    sdf = ['<?xml version="1.0"?>', '<sdf version="1.6">',
           '  <model name="mp3d_split">', '    <static>true</static>',
           '    <link name="scene">']
    for base, fn, *_ in chunks:
        sdf += ['      <visual name="%s">' % base,
                '        <geometry><mesh><uri>model://mp3d_split/meshes/%s</uri></mesh></geometry>' % fn,
                '      </visual>']
    sdf += ['    </link>', '  </model>', '</sdf>']
    open(os.path.join(args.outdir, "model.sdf"), "w").write("\n".join(sdf) + "\n")
    open(os.path.join(args.outdir, "model.config"), "w").write(
        '<?xml version="1.0"?>\n<model><name>mp3d_split</name><version>1.0</version>'
        '<sdf version="1.6">model.sdf</sdf></model>\n')
    print({"chunks": len(chunks), "out": args.outdir, "max_vertices": max(len(c[4]) for c in chunks)})


if __name__ == "__main__":
    main()
