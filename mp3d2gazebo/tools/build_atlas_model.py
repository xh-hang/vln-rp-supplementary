#!/usr/bin/env python3
"""Build a single-atlas visual model for Gazebo from a Habitat MP3D GLB.

Why: Gazebo Classic renders multi-material OBJ meshes with severe texture
striping on this setup, while a single texture renders coherently. We bake all
per-material textures into one atlas, remap UVs into their tiles, and emit a
mesh with exactly one material/texture.

Usage:
  build_atlas_model.py <scan.glb> <texture_dir> <out_model_dir> \
      [--name mp3d_x_atlas] [--tile 1024] [--grid 6] [--double-sided] [--unlit] \
      [--collision path/to/collision.stl]

texture_dir must contain tex_<image_index>.png decoded from the GLB images.
"""
import argparse, json, math, os, struct, sys

import numpy as np
from PIL import Image

COMP = {5120:('b',1),5121:('B',1),5122:('h',2),5123:('H',2),5125:('I',4),5126:('f',4)}
NCOMP = {'SCALAR':1,'VEC2':2,'VEC3':3,'VEC4':4}

def read_glb(path):
    data = open(path,'rb').read()
    magic, ver, length = struct.unpack('<III', data[:12])
    if magic != 0x46546C67: raise ValueError('not a GLB')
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
    fmt, sz = COMP[a['componentType']]; n = NCOMP[a['type']]
    base = bv.get('byteOffset',0) + a.get('byteOffset',0)
    stride = bv.get('byteStride', 0) or (sz*n)
    out = np.ndarray((a['count'], n), dtype=np.dtype('<'+fmt), buffer=bin_,
                     offset=base, strides=(stride, sz))
    return out.copy()

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('glb'); ap.add_argument('tex_dir'); ap.add_argument('out_dir')
    ap.add_argument('--name', default=None)
    ap.add_argument('--tile', type=int, default=1024)
    ap.add_argument('--grid', type=int, default=6)
    ap.add_argument('--double-sided', action='store_true')
    ap.add_argument('--unlit', action='store_true')
    ap.add_argument('--collision', default=None)
    ap.add_argument('--no-vflip', action='store_true')
    a = ap.parse_args()
    name = a.name or ('mp3d_' + os.path.splitext(os.path.basename(a.glb))[0] + '_atlas')
    out_mesh = os.path.join(a.out_dir, 'meshes')
    os.makedirs(out_mesh, exist_ok=True)

    js, bin_ = read_glb(a.glb)
    tex2img = {}
    for ti, t in enumerate(js.get('textures', [])):
        src = t.get('source')
        for ext in ('KHR_texture_basisu','GOOGLE_texture_basis'):
            e = t.get('extensions',{}).get(ext)
            if e and 'source' in e: src = e['source']
        if src is None:
            for e in t.get('extensions',{}).values():
                if isinstance(e, dict) and 'source' in e: src = e['source']
        tex2img[ti] = src
    mat_img = {}
    for mi, m in enumerate(js.get('materials', [])):
        bt = m.get('pbrMetallicRoughness', {}).get('baseColorTexture')
        if bt is not None: mat_img[mi] = tex2img.get(bt.get('index'))
    # unique images, assign tiles
    used = []
    for pr_mesh in js.get('meshes', []):
        for pr in pr_mesh.get('primitives', []):
            ii = mat_img.get(pr.get('material'))
            if ii is not None and ii not in used: used.append(ii)
    if len(used) > a.grid*a.grid:
        raise SystemExit(f'{len(used)} images > {a.grid*a.grid} tiles')
    tile_of = {ii: (k % a.grid, k // a.grid) for k, ii in enumerate(used)}

    A = a.tile * a.grid
    atlas = Image.new('RGB', (A, A), (128,128,128))
    pad = max(1, a.tile // 256)
    for ii in used:
        p = os.path.join(a.tex_dir, f'tex_{ii:03d}.png')
        im = Image.open(p).convert('RGB').resize((a.tile, a.tile), Image.LANCZOS)
        col, row = tile_of[ii]
        atlas.paste(im, (col*a.tile, row*a.tile))
    atlas_path = os.path.join(out_mesh, 'atlas.png')
    atlas.save(atlas_path)
    print(json.dumps({'atlas': atlas_path, 'size': A, 'tile': a.tile,
                      'images': len(used), 'pad': pad}))

    def remap_uv(u_g, v_g, ii):
        col, row = tile_of[ii]
        u = (col*a.tile + pad + u_g*(a.tile - 2*pad)) / A
        y = row*a.tile + pad + v_g*(a.tile - 2*pad)
        v = (y / A) if a.no_vflip else (1.0 - y / A)
        return u, v

    # MTL: one material
    mtl = os.path.join(out_mesh, 'visual.mtl')
    with open(mtl, 'w') as f:
        f.write('newmtl atlas_mat\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nd 1.0\nillum 1\nmap_Kd atlas.png\n')

    obj = os.path.join(out_mesh, 'visual.obj')
    vcount = vtcount = vncount = fcount = 0
    with open(obj, 'w') as f:
        f.write('# single-atlas visual mesh\nmtllib visual.mtl\n')
        for pr_mesh in js.get('meshes', []):
            for pi, pr in enumerate(pr_mesh.get('primitives', [])):
                attrs = pr.get('attributes', {})
                if pr.get('mode', 4) != 4: continue
                ii = mat_img.get(pr.get('material'))
                pos = accessor_array(js, bin_, attrs['POSITION'])
                uv = accessor_array(js, bin_, attrs['TEXCOORD_0']) if 'TEXCOORD_0' in attrs else None
                nrm = accessor_array(js, bin_, attrs['NORMAL']) if 'NORMAL' in attrs else None
                idx = accessor_array(js, bin_, pr['indices']).ravel().astype(np.int64) if 'indices' in pr else np.arange(len(pos))
                f.write(f'o {pr_mesh.get("name", "mesh")}_p{pi}\nusemtl atlas_mat\n')
                v_off, vt_off, vn_off = vcount, vtcount, vncount
                for x,y,z in pos:  # GLB is Z-up already; write as is
                    f.write(f'v {x:.5f} {y:.5f} {z:.5f}\n')
                vcount += len(pos)
                if uv is not None:
                    for u_g, v_g in uv:
                        u, v = remap_uv(float(u_g), float(v_g), ii)
                        f.write(f'vt {u:.7f} {v:.7f}\n')
                    vtcount += len(uv)
                if nrm is not None:
                    for x,y,z in nrm:
                        f.write(f'vn {x:.5f} {y:.5f} {z:.5f}\n')
                    vncount += len(nrm)
                for k in range(0, len(idx)-2, 3):
                    a0,b0,c0 = int(idx[k]), int(idx[k+1]), int(idx[k+2])
                    if uv is not None and nrm is not None:
                        f.write(f'f {a0+1+v_off}/{a0+1+vt_off}/{a0+1+vn_off} {b0+1+v_off}/{b0+1+vt_off}/{b0+1+vn_off} {c0+1+v_off}/{c0+1+vt_off}/{c0+1+vn_off}\n')
                    elif uv is not None:
                        f.write(f'f {a0+1+v_off}/{a0+1+vt_off} {b0+1+v_off}/{b0+1+vt_off} {c0+1+v_off}/{c0+1+vt_off}\n')
                    else:
                        f.write(f'f {a0+1+v_off} {b0+1+v_off} {c0+1+v_off}\n')
                    fcount += 1
    # optional double-sided
    if a.double_sided:
        import subprocess
        ds = os.path.join(out_mesh, 'visual_ds.obj')
        subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'doubleside_obj.py'), obj, ds], check=True)
        os.replace(ds, obj)
        fcount *= 2
    # optional unlit OGRE material
    if a.unlit:
        with open(os.path.join(out_mesh, 'atlas.material'), 'w') as f:
            f.write('''material HSGM/UnlitAtlas
{
  technique
  {
    pass
    {
      lighting off
      texture_unit
      {
        texture atlas.png
        filtering anisotropic
        max_anisotropy 8
        tex_address_mode clamp
      }
    }
  }
}
''')
    # SDF / config
    mat_block = ''
    if a.unlit:
        mat_block = f'''\n        <material><script><uri>model://{name}/meshes/atlas.material</uri><name>HSGM/UnlitAtlas</name></script></material>'''
    coll = ''
    if a.collision and os.path.exists(a.collision):
        import shutil
        shutil.copy(a.collision, os.path.join(out_mesh, 'collision.stl'))
        coll = f'''\n      <collision name="collision"><geometry><mesh><uri>model://{name}/meshes/collision.stl</uri></mesh></geometry></collision>'''
    with open(os.path.join(a.out_dir, 'model.sdf'), 'w') as f:
        f.write(f'''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="scene">
      <pose>0 0 0 0 0 0</pose>
      <visual name="visual">
        <geometry><mesh><uri>model://{name}/meshes/visual.obj</uri></mesh></geometry>{mat_block}
      </visual>{coll}
    </link>
  </model>
</sdf>
''')
    with open(os.path.join(a.out_dir, 'model.config'), 'w') as f:
        f.write(f'''<?xml version="1.0"?>
<model><name>{name}</name><version>1.0</version><sdf version="1.6">model.sdf</sdf></model>
''')
    print(json.dumps({'name': name, 'visual_faces': fcount, 'vertices': vcount,
                      'double_sided': a.double_sided, 'unlit': a.unlit}))

if __name__ == '__main__':
    main()
