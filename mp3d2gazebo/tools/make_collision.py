#!/usr/bin/env python3
"""Build a collision STL from a Habitat MP3D GLB and run G4 fidelity check.

Steps: merge geometry -> drop degenerate/duplicate -> remove isolated
components whose bbox max extent < 0.5 m -> quadric decimate to
TARGET_FACES -> write binary STL. Then sample the cleaned original surface
uniformly by area and report point-to-simplified distance percentiles.

Usage: make_collision.py <scan.glb> <out_dir> [--faces 100000] [--samples 100000]
"""
import argparse, json, os, time
import numpy as np
import open3d as o3d

def bbox_extent(mesh):
    v = np.asarray(mesh.vertices)
    if len(v) == 0: return np.zeros(3)
    return v.max(0) - v.min(0)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('glb'); ap.add_argument('outdir')
    ap.add_argument('--faces', type=int, default=100000)
    ap.add_argument('--samples', type=int, default=100000)
    ap.add_argument('--min-component', type=float, default=0.5)
    a = ap.parse_args()
    os.makedirs(a.outdir, exist_ok=True)
    times = {}
    t0 = time.time()

    m = o3d.io.read_triangle_mesh(a.glb)
    times['load_s'] = time.time() - t0
    n_raw = len(m.triangles); v_raw = len(m.vertices)

    t = time.time()
    m.remove_duplicated_vertices()
    m.remove_degenerate_triangles()
    m.remove_unreferenced_vertices()
    times['clean_s'] = time.time() - t
    n_clean = len(m.triangles)

    t = time.time()
    removed_components = 0
    if n_clean > 0:
        labels, counts, areas = m.cluster_connected_triangles()
        labels = np.asarray(labels); areas = np.asarray(areas); counts = np.asarray(counts)
        tris = np.asarray(m.triangles)
        keep = np.ones(len(tris), dtype=bool)
        verts = np.asarray(m.vertices)
        for lab in np.unique(labels):
            sel = labels == lab
            tv = tris[sel]
            if len(tv) == 0: continue
            vs = verts[np.unique(tv.ravel())]
            ext = (vs.max(0) - vs.min(0)).max()
            if ext < a.min_component:
                keep[sel] = False; removed_components += 1
        if removed_components:
            m.remove_triangles_by_mask(~keep)
            m.remove_unreferenced_vertices()
    times['components_s'] = time.time() - t
    n_after_comp = len(m.triangles)

    # snapshot cleaned original (for fidelity sampling)
    orig = o3d.geometry.TriangleMesh(m)
    orig.compute_vertex_normals()

    t = time.time()
    if len(m.triangles) > a.faces:
        m = m.simplify_quadric_decimation(target_number_of_triangles=a.faces)
    else:
        m = o3d.geometry.TriangleMesh(m)
    times['simplify_s'] = time.time() - t
    m.remove_degenerate_triangles()
    m.remove_unreferenced_vertices()
    n_final = len(m.triangles)

    t = time.time()
    stl = os.path.join(a.outdir, 'collision.stl')
    m.compute_vertex_normals()
    o3d.io.write_triangle_mesh(stl, m, write_ascii=False)
    times['export_s'] = time.time() - t

    # ---- G4 fidelity: uniform-area samples on cleaned original -> dist to simplified
    t = time.time()
    v = np.asarray(orig.vertices); tri = np.asarray(orig.triangles)
    p0, p1, p2 = v[tri[:,0]], v[tri[:,1]], v[tri[:,2]]
    area = 0.5*np.linalg.norm(np.cross(p1-p0, p2-p0), axis=1)
    prob = area/area.sum()
    rng = np.random.default_rng(0)
    pick = rng.choice(len(tri), size=a.samples, p=prob)
    u = rng.random(a.samples); w = rng.random(a.samples)
    flip = u+w > 1; u[flip] = 1-u[flip]; w[flip] = 1-w[flip]
    pts = p0[pick] + u[:,None]*(p1[pick]-p0[pick]) + w[:,None]*(p2[pick]-p0[pick])
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
    d = scene.compute_distance(o3d.core.Tensor(pts.astype(np.float32))).numpy()
    times['g4_s'] = time.time() - t

    report = {
        'source_glb': a.glb,
        'triangles_raw': n_raw, 'vertices_raw': v_raw,
        'triangles_clean': n_clean,
        'isolated_components_removed': removed_components,
        'triangles_after_component_filter': n_after_comp,
        'triangles_final': n_final,
        'target_faces': a.faces,
        'bbox_extent': bbox_extent(m).tolist(),
        'collision_stl_bytes': os.path.getsize(stl),
        'g4': {
            'samples': int(a.samples),
            'p50': float(np.percentile(d,50)),
            'p95': float(np.percentile(d,95)),
            'p99': float(np.percentile(d,99)),
            'max': float(d.max()),
            'threshold_p95': 0.05, 'threshold_p99': 0.15,
            'pass': bool(np.percentile(d,95) <= 0.05 and np.percentile(d,99) <= 0.15),
        },
        'times_s': times,
    }
    json.dump(report, open(os.path.join(a.outdir,'collision_stats.json'),'w'), indent=2)
    print(json.dumps(report, indent=2))

if __name__ == '__main__':
    main()
