#!/usr/bin/env python3
"""Extract visual OBJ + MTL + Basis textures from a Habitat MP3D GLB.

GLB geometry is stored Z-up in metres (Matterport frame). We write it
verbatim; only glTF UV origin (top-left) is flipped to OBJ/OGRE (bottom-left).

Outputs (in OUT_MESH_DIR):
  visual.obj, visual.mtl, tex_<idx>.png (after decode_basis.js), stats.json

Usage: extract_visual.py <scan.glb> <out_mesh_dir> [--tools-tmp DIR]
"""
import json, os, struct, sys, math

COMP = {5120:('b',1),5121:('B',1),5122:('h',2),5123:('H',2),5125:('I',4),5126:('f',4)}
NCOMP = {'SCALAR':1,'VEC2':2,'VEC3':3,'VEC4':4}

def read_glb(path):
    data = open(path,'rb').read()
    magic, ver, length = struct.unpack('<III', data[:12])
    if magic != 0x46546C67:
        raise ValueError('not a GLB')
    off = 12; js = None; bin_ = b''
    while off < length:
        clen, ctype = struct.unpack('<II', data[off:off+8])
        chunk = data[off+8:off+8+clen]
        if ctype == 0x4E4F534A: js = json.loads(chunk)
        elif ctype == 0x004E4942: bin_ = chunk
        off += 8 + clen
    return js, bin_

def accessor_array(js, bin_, idx):
    a = js['accessors'][idx]
    bv = js['bufferViews'][a['bufferView']]
    ctype = a['componentType']; typ = a['type']
    fmt, sz = COMP[ctype]; n = NCOMP[typ]
    count = a['count']
    base = bv.get('byteOffset',0) + a.get('byteOffset',0)
    stride = bv.get('byteStride', 0) or (sz*n)
    import array as ar
    out = []
    for i in range(count):
        o = base + i*stride
        vals = struct.unpack_from('<'+fmt*n, bin_, o)
        out.append(vals)
    return out

def image_bytes(js, bin_, img):
    bv = js['bufferViews'][img['bufferView']]
    o = bv.get('byteOffset',0)
    return bin_[o:o+bv['byteLength']]

def main():
    glb, outdir = sys.argv[1], sys.argv[2]
    os.makedirs(os.path.join(outdir), exist_ok=True)
    js, bin_ = read_glb(glb)
    images = js.get('images', [])
    textures = js.get('textures', [])
    materials = js.get('materials', [])

    # map texture index -> image index (support KHR_texture_basisu / GOOGLE_texture_basis)
    tex2img = {}
    for ti, t in enumerate(textures):
        src = t.get('source')
        for ext in ('KHR_texture_basisu','GOOGLE_texture_basis'):
            e = t.get('extensions',{}).get(ext)
            if e and 'source' in e: src = e['source']
        if src is None and 'extensions' in t:
            for e in t['extensions'].values():
                if isinstance(e, dict) and 'source' in e: src = e['source']
        tex2img[ti] = src

    # map material index -> image index via baseColorTexture
    mat_img = {}
    for mi, m in enumerate(materials):
        pbr = m.get('pbrMetallicRoughness', {})
        bt = pbr.get('baseColorTexture')
        if bt is not None:
            mat_img[mi] = tex2img.get(bt.get('index'))

    # extract images to raw files; png names for MTL
    os.makedirs(outdir, exist_ok=True)
    basis_manifest = []
    img_out = {}
    for ii, im in enumerate(images):
        raw = image_bytes(js, bin_, im)
        magic = raw[:4]
        if magic == b'sB\x13\x00':
            bn = f'tex_{ii:03d}.basis'
            open(os.path.join(outdir, bn),'wb').write(raw)
            png = f'tex_{ii:03d}.png'
            basis_manifest.append({'index': ii, 'basis': bn, 'png': png})
            img_out[ii] = png
        elif magic[:8] == b'\x89PNG\r\n\x1a\n':
            fn = f'tex_{ii:03d}.png'; open(os.path.join(outdir, fn),'wb').write(raw)
            img_out[ii] = fn
        elif magic[:2] == b'\xff\xd8':
            fn = f'tex_{ii:03d}.jpg'; open(os.path.join(outdir, fn),'wb').write(raw)
            img_out[ii] = fn
        else:
            print(f'WARN: image {ii} unknown magic {magic!r}', file=sys.stderr)
            img_out[ii] = None

    # MTL
    mtl = ['# generated from GLB']
    for mi, m in enumerate(materials):
        mtl.append(f'newmtl mat_{mi}')
        mtl.append('Ka 1.000 1.000 1.000')
        mtl.append('Kd 1.000 1.000 1.000')
        mtl.append('Ks 0.000 0.000 0.000')
        mtl.append('d 1.0')
        mtl.append('illum 1')
        ii = mat_img.get(mi)
        if ii is not None and img_out.get(ii):
            mtl.append(f'map_Kd {img_out[ii]}')
        mtl.append('')
    open(os.path.join(outdir,'visual.mtl'),'w').write('\n'.join(mtl))

    # OBJ
    vcount = 0; vtcount = 0; vncount = 0; fcount = 0
    bbox_min = [math.inf]*3; bbox_max = [-math.inf]*3
    tmp_obj = os.path.join(outdir,'visual.obj')
    with open(tmp_obj,'w') as fo:
        fo.write('# generated from GLB (Z-up, metres)\nmtllib visual.mtl\n')
        for mi_mesh, mesh in enumerate(js.get('meshes', [])):
            for pi, pr in enumerate(mesh.get('primitives', [])):
                attrs = pr.get('attributes', {})
                mode = pr.get('mode', 4)
                if mode != 4:  # only triangles supported
                    print(f'WARN: mesh {mi_mesh} prim {pi} mode {mode} skipped', file=sys.stderr)
                    continue
                pos = accessor_array(js, bin_, attrs['POSITION'])
                has_uv = 'TEXCOORD_0' in attrs
                has_n = 'NORMAL' in attrs
                uv = accessor_array(js, bin_, attrs['TEXCOORD_0']) if has_uv else None
                nrm = accessor_array(js, bin_, attrs['NORMAL']) if has_n else None
                idx = [v[0] for v in accessor_array(js, bin_, pr['indices'])] if 'indices' in pr else list(range(len(pos)))
                name = mesh.get('name', f'mesh{mi_mesh}') + f'_p{pi}'
                fo.write(f'o {name}\n')
                mat = pr.get('material')
                if mat is not None: fo.write(f'usemtl mat_{mat}\n')
                v_off = vcount; vt_off = vtcount; vn_off = vncount
                for x,y,z in pos:
                    fo.write(f'v {x:.5f} {y:.5f} {z:.5f}\n')
                    bbox_min[0]=min(bbox_min[0],x); bbox_min[1]=min(bbox_min[1],y); bbox_min[2]=min(bbox_min[2],z)
                    bbox_max[0]=max(bbox_max[0],x); bbox_max[1]=max(bbox_max[1],y); bbox_max[2]=max(bbox_max[2],z)
                vcount += len(pos)
                if uv:
                    for u,v in uv:
                        fo.write(f'vt {u:.6f} {1.0-v:.6f}\n')
                    vtcount += len(uv)
                if nrm:
                    for x,y,z in nrm:
                        fo.write(f'vn {x:.5f} {y:.5f} {z:.5f}\n')
                    vncount += len(nrm)
                for k in range(0, len(idx)-2, 3):
                    a,b,c = idx[k], idx[k+1], idx[k+2]
                    if has_uv and has_n:
                        fo.write(f'f {a+1+v_off}/{a+1+vt_off}/{a+1+vn_off} {b+1+v_off}/{b+1+vt_off}/{b+1+vn_off} {c+1+v_off}/{c+1+vt_off}/{c+1+vn_off}\n')
                    elif has_uv:
                        fo.write(f'f {a+1+v_off}/{a+1+vt_off} {b+1+v_off}/{b+1+vt_off} {c+1+v_off}/{c+1+vt_off}\n')
                    elif has_n:
                        fo.write(f'f {a+1+v_off}//{a+1+vn_off} {b+1+v_off}//{b+1+vn_off} {c+1+v_off}//{c+1+vn_off}\n')
                    else:
                        fo.write(f'f {a+1+v_off} {b+1+v_off} {c+1+v_off}\n')
                    fcount += 1

    stats = {
        'source_glb': glb,
        'vertices': vcount, 'triangles': fcount,
        'uvs': vtcount, 'normals': vncount,
        'meshes': len(js.get('meshes', [])),
        'materials': len(materials), 'images': len(images),
        'bbox_min': bbox_min, 'bbox_max': bbox_max,
        'extent': [bbox_max[i]-bbox_min[i] for i in range(3)],
        'image_kinds': {'basis': len(basis_manifest),
                        'other': len(images)-len(basis_manifest)},
    }
    json.dump(stats, open(os.path.join(outdir,'visual_stats.json'),'w'), indent=2)
    json.dump(basis_manifest, open(os.path.join(outdir,'basis_manifest.json'),'w'), indent=2)
    print(json.dumps(stats, indent=2))

if __name__ == '__main__':
    main()
