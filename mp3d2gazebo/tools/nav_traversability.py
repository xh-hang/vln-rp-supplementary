#!/usr/bin/env python3
"""Navigation traversability check on the Gazebo collision mesh.

For every R2R-CE reference path of a scan:
  - resample at 5 cm
  - floor support: downward ray from z+0.5 must hit within 0.15 m of z
  - body clearance: horizontal rays (16 dirs) at z+0.25/0.55/0.85, up to 1.5 m;
    min hit distance = clearance for a robot body of that height
  - stairs: |dz| > 0.15 between consecutive path points
Report per-episode and overall statistics.

Usage: nav_traversability.py <scan> <out_root> [--radius 0.2]
"""
import argparse, json, math, os
import numpy as np
import open3d as o3d

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scan'); ap.add_argument('out_root')
    ap.add_argument('--radius', type=float, default=0.2)
    ap.add_argument('--step', type=float, default=0.05)
    ap.add_argument('--clearance_max', type=float, default=1.5)
    a = ap.parse_args()
    mesh_path = os.path.join(a.out_root, 'models', f'mp3d_{a.scan}', 'meshes', 'collision.stl')
    m = o3d.io.read_triangle_mesh(mesh_path)
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(m))
    eps = [json.loads(l) for l in open(os.path.join(a.out_root, 'episodes', f'{a.scan}.jsonl'))]
    dirs = [(math.cos(2*math.pi*k/16), math.sin(2*math.pi*k/16)) for k in range(16)]
    heights = [0.25, 0.55, 0.85]

    rows=[]; all_floor=[]; all_clear=[]; stair_eps=0
    for e in eps:
        path = e.get('reference_path_xyz') or []
        if len(path) < 2: continue
        pts=[]; stairs=False
        for i in range(len(path)-1):
            p=np.array(path[i],float); q=np.array(path[i+1],float)
            if abs(q[2]-p[2]) > 0.15: stairs=True
            d=np.linalg.norm(q-p)
            n=max(1,int(d/a.step))
            for k in range(n):
                t=k/n; pts.append(p+t*(q-p))
        pts.append(np.array(path[-1],float))
        P=np.array(pts)
        # floor support
        down=np.column_stack([P[:,0],P[:,1],P[:,2]+0.5,np.zeros(len(P)),np.zeros(len(P)),-np.ones(len(P))]).astype(np.float32)
        hit=scene.cast_rays(o3d.core.Tensor(down)); t=hit['t_hit'].numpy()
        floor_ok=(np.isfinite(t)) & (np.abs((P[:,2]+0.5-t)-P[:,2])<=0.15)
        # clearance: min over rays/heights, but only rays that hit
        rays=[]
        for h in heights:
            for dx,dy in dirs:
                rays.append(np.column_stack([P[:,0],P[:,1],P[:,2]+h,np.full(len(P),dx),np.full(len(P),dy),np.zeros(len(P))]).astype(np.float32))
        dists=[]
        for r in rays:
            tt=scene.cast_rays(o3d.core.Tensor(r))['t_hit'].numpy()
            dists.append(tt)
        D=np.stack(dists,axis=1)  # (N, 48)
        D=np.where(np.isfinite(D),D,a.clearance_max)
        clearance=D.min(axis=1)
        rows.append({'episode_id':e['episode_id'],'samples':len(P),
                     'floor_ok_frac':round(float(floor_ok.mean()),4),
                     'clearance_min':round(float(clearance.min()),3),
                     'clearance_p05':round(float(np.percentile(clearance,5)),3),
                     'clearance_mean':round(float(clearance.mean()),3),
                     'stairs':stairs,
                     'narrow_frac':round(float((clearance<a.radius).mean()),4)})
        all_floor.append(floor_ok); all_clear.append(clearance); stair_eps+=int(stairs)
    all_floor=np.concatenate(all_floor); all_clear=np.concatenate(all_clear)
    summary={'scan':a.scan,'radius':a.radius,'episodes':len(rows),
             'samples':int(len(all_floor)),
             'floor_ok_frac':round(float(all_floor.mean()),4),
             'clearance_p05':round(float(np.percentile(all_clear,5)),3),
             'clearance_p50':round(float(np.percentile(all_clear,50)),3),
             'narrow_frac':round(float((all_clear<a.radius).mean()),4),
             'episodes_with_stairs':stair_eps,
             'pass':bool(all_floor.mean()>=0.99 and np.percentile(all_clear,5)>=a.radius)}
    json.dump({'summary':summary,'episodes':rows},
              open(os.path.join(a.out_root,'reports',f'{a.scan}.navigation.json'),'w'), indent=2)
    print(json.dumps(summary, indent=2))

if __name__ == '__main__':
    main()
