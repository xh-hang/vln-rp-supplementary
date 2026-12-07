#!/usr/bin/env python3
"""Static acceptance G1-G3 (+G4 if collision_stats.json exists).

Usage: validate_static.py <scan> <out_root>
"""
import json, os, sys, re, xml.etree.ElementTree as ET
import numpy as np
import open3d as o3d

def read_episodes(out_root, scan):
    p = os.path.join(out_root, 'episodes', f'{scan}.jsonl')
    return [json.loads(l) for l in open(p)]

def raycast_down(scene, x, y, z, up=1.0):
    ray = np.array([[x, y, z + up, 0, 0, -1]], dtype=np.float32)
    hit = scene.cast_rays(o3d.core.Tensor(ray))
    t = float(hit['t_hit'][0].numpy())
    return (z + up - t) if np.isfinite(t) else None

def main():
    scan, out_root = sys.argv[1], sys.argv[2]
    model_dir = os.path.join(out_root, 'models', f'mp3d_{scan}')
    mesh_dir = os.path.join(model_dir, 'meshes')
    report = {'scan': scan}

    # ---- G1 integrity
    mtl_path = os.path.join(mesh_dir, 'visual.mtl')
    mtl = open(mtl_path).read()
    refs = re.findall(r'^\s*map_\w+\s+(.+?)\s*$', mtl, re.M)
    missing = [r for r in refs if not os.path.exists(os.path.join(mesh_dir, r))]
    non_ascii = [p for p in os.listdir(mesh_dir) if not p.isascii()]
    sdf_ok = True; sdf_err = None
    try:
        ET.parse(os.path.join(model_dir, 'model.sdf'))
        ET.parse(os.path.join(out_root, 'worlds', f'mp3d_{scan}.world'))
    except Exception as e:
        sdf_ok = False; sdf_err = str(e)
    g1 = {
        'textures_referenced': len(refs),
        'textures_missing': missing,
        'non_ascii_files': non_ascii,
        'sdf_xml_parse_ok': sdf_ok,
        'sdf_xml_error': sdf_err,
        'pass': len(missing) == 0 and len(non_ascii) == 0 and sdf_ok,
    }
    report['G1'] = g1

    # ---- G2 mesh sanity
    cm = o3d.io.read_triangle_mesh(os.path.join(mesh_dir, 'collision.stl'))
    ntri = len(cm.triangles)
    v = np.asarray(cm.vertices)
    ext = (v.max(0) - v.min(0)) if len(v) else np.zeros(3)
    g2 = {
        'collision_triangles': ntri,
        'target': 100000,
        'bbox_extent': ext.tolist(),
        'scale_ok': bool(np.all(ext >= 3.0) and np.all(ext <= 200.0)),
        'faces_ok': bool(ntri <= 100000),
    }
    g2['pass'] = g2['scale_ok'] and g2['faces_ok']
    report['G2'] = g2

    # ---- G3 alignment
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(cm))
    eps = read_episodes(out_root, scan)
    errs = []; misses = 0
    for e in eps:
        x, y, z, yaw = e['start_xyz_yaw']
        zh = raycast_down(scene, x, y, z)
        if zh is None: misses += 1
        else: errs.append(zh - z)
    errs = np.array(errs)
    rate = (np.abs(errs) <= 0.15).mean() if len(errs) else 0.0
    # negative control: feed Habitat-frame xyz through the same Gazebo-frame scene
    neg = []
    for e in eps:
        # identity control: put habitat xyz (x_h,y_h,z_h) straight into the
        # Gazebo (Z-up) scene, i.e. x=x_h, y=y_h, z=z_h.
        xg, yg, zg, _ = e['start_xyz_yaw']
        x_h, y_h, z_h = xg, zg, -yg   # recover Habitat coords
        zh = raycast_down(scene, x_h, y_h, z_h)  # identity, wrong vertical axis
        if zh is not None: neg.append(zh - z_h)
    neg = np.array(neg)
    neg_rate = (np.abs(neg) <= 0.15).mean() if len(neg) else 0.0
    yaws = [e['start_xyz_yaw'][3] for e in eps]
    g3 = {
        'episodes': len(eps), 'ray_misses': misses,
        'mean_offset': float(errs.mean()) if len(errs) else None,
        'p95_abs': float(np.percentile(np.abs(errs), 95)) if len(errs) else None,
        'pass_rate': float(rate),
        'identity_control_pass_rate': float(neg_rate),
        'yaw_deg_min': float(np.degrees(min(yaws))) if yaws else None,
        'yaw_deg_max': float(np.degrees(max(yaws))) if yaws else None,
        'pass': bool(rate >= 0.95 and neg_rate < rate - 0.3),
    }
    report['G3'] = g3

    # ---- G4 (from collision step)
    cstats = os.path.join(mesh_dir, 'collision_stats.json')
    if os.path.exists(cstats):
        cs = json.load(open(cstats))
        report['G4'] = cs.get('g4')

    json.dump(report, open(os.path.join(out_root, 'reports', f'{scan}.static.json'), 'w'), indent=2)
    print(json.dumps(report, indent=2))

if __name__ == '__main__':
    main()
