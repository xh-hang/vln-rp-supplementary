#!/usr/bin/env python3
"""Make an OBJ double-sided while preserving material groups.

Writes all vertices/texcoords/normals first (plus negated normals), then
replays the original line order; for each contiguous run of faces under the
same usemtl it emits the original faces followed by reversed faces using the
negated normals. This keeps every face's material/texture assignment intact.

Usage: doubleside_obj.py <visual.obj> <out.obj>
"""
import re, sys

FACE = re.compile(r'^f\s+(.*)$')

def parse_face(toks):
    idx = []
    for t in toks:
        parts = t.split('/')
        v = int(parts[0])
        vt = int(parts[1]) if len(parts) > 1 and parts[1] else 0
        vn = int(parts[2]) if len(parts) > 2 and parts[2] else 0
        idx.append((v, vt, vn))
    return idx

def fmt(idx):
    out = []
    for v, vt, vn in idx:
        if vt and vn: out.append(f'{v}/{vt}/{vn}')
        elif vt: out.append(f'{v}/{vt}')
        elif vn: out.append(f'{v}//{vn}')
        else: out.append(str(v))
    return ' '.join(out)

def main():
    src, dst = sys.argv[1], sys.argv[2]
    lines = open(src).read().splitlines()

    verts = [l for l in lines if l.startswith(('v ', 'vt ', 'vn '))]
    vn_lines = [l for l in verts if l.startswith('vn ')]
    nvn = len(vn_lines)
    # header lines that aren't material/object/face state
    header = [l for l in lines if l.startswith('mtllib')]

    # Walk the original, emitting state changes immediately followed by the
    # faces of that state (originals then reversed).
    body = []          # list of (markers, faces)
    cur_markers = []
    cur_faces = []
    for l in lines:
        s = l.strip()
        if not s or s.startswith('#'):
            continue
        if s.startswith(('o ', 'g ', 'usemtl ')):
            if cur_markers or cur_faces:
                body.append((cur_markers, cur_faces))
            cur_markers = [l]; cur_faces = []
        elif s.startswith('f '):
            cur_faces.append(parse_face(s.split()[1:]))
        elif s.startswith(('v ', 'vt ', 'vn ')):
            continue
        elif s.startswith('mtllib'):
            continue
    if cur_markers or cur_faces:
        body.append((cur_markers, cur_faces))

    n_orig = sum(len(f) for _, f in body)
    with open(dst, 'w') as f:
        f.write(f'# double-sided copy of {src}\n')
        for l in header:
            f.write(l + '\n')
        for l in verts:
            f.write(l + '\n')
        for l in vn_lines:
            p = l.split()
            f.write(f'vn {-float(p[1]):.5f} {-float(p[2]):.5f} {-float(p[3]):.5f}\n')
        for markers, faces in body:
            for m in markers:
                f.write(m + '\n')
            for idx in faces:
                f.write('f ' + fmt(idx) + '\n')
            for idx in faces:
                rev = list(reversed(idx))
                rev2 = [(v, vt, (vn + nvn if vn else 0)) for v, vt, vn in rev]
                f.write('f ' + fmt(rev2) + '\n')
    print({'src': src, 'dst': dst, 'orig_faces': n_orig, 'out_faces': 2*n_orig,
           'normals_added': nvn})

if __name__ == '__main__':
    main()
