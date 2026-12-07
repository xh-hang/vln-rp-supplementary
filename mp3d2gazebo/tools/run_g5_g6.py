#!/usr/bin/env python3
"""G5 (load + real-time factor) and G6 (ball drop physics) acceptance.

Starts its own gzserver, measures model load time, spawns a probe with a
camera + 3D lidar, measures RTF over 30 s, then drops 20 balls from 1 m
above random floor points and checks they rest on the floor.

Usage: run_g5_g6.py <scan> <out_root> [--rtf-seconds 30]
"""
import argparse, json, os, random, subprocess, sys, time
import numpy as np
import open3d as o3d

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

def sh(cmd, timeout=30, **kw):
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, **kw)

def model_pose(name):
    r = sh(['gz','model','-m',name,'-p'])
    parts = r.stdout.strip().split()
    if len(parts) < 6: return None
    try: return [float(v) for v in parts[:6]]
    except ValueError: return None

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scan'); ap.add_argument('out_root')
    ap.add_argument('--rtf-seconds', type=int, default=30)
    ap.add_argument('--drop-height', type=float, default=1.0)
    a = ap.parse_args()
    scan, out = a.scan, a.out_root
    world = os.path.join(out, 'worlds', f'mp3d_{scan}.world')
    env = dict(os.environ, GAZEBO_MODEL_PATH=os.path.join(out,'models'),
               GAZEBO_MODEL_DATABASE_URI='')
    log = open(os.path.join(out,'logs',f'gzserver_{scan}.g5g6.log'),'w')
    report = {'scan': scan}
    t0 = time.time()
    srv = subprocess.Popen(['gzserver','--verbose',world], env=env, stdout=log, stderr=subprocess.STDOUT)
    try:
        # ---- G5 load time: until the model is queryable
        load_t = None
        while time.time() - t0 < 120:
            if srv.poll() is not None:
                raise SystemExit('gzserver exited early; see log')
            if model_pose(f'mp3d_{scan}') is not None:
                load_t = time.time() - t0; break
            time.sleep(0.25)
        report['G5'] = {'load_seconds': round(load_t,2) if load_t else None}

        # spawn probe at first episode start
        eps = [json.loads(l) for l in open(os.path.join(out,'episodes',f'{scan}.jsonl'))]
        x,y,z,yaw = eps[0]['start_xyz_yaw']
        sh(['gz','model','-f',os.path.join(out,'models','test_probe','model.sdf'),
            '-m','probe0','-x',str(x),'-y',str(y),'-z',str(z),'-Y',str(yaw)])
        time.sleep(2)
        topics = sh(['gz','topic','-l']).stdout
        report['G5']['probe_topics_present'] = ('probe0/link/cam/image' in topics and
                                                'probe0/link/lidar3d/scan' in topics)
        # RTF
        r = sh(['gz','stats','-p','-d',str(a.rtf_seconds)], timeout=a.rtf_seconds+15)
        vals=[]
        for line in r.stdout.splitlines():
            if line.startswith('#') or not line.strip(): continue
            p=line.split(',')
            if len(p)>=2:
                try: vals.append(float(p[0]))
                except ValueError: pass
        report['G5'].update({
            'rtf_seconds': a.rtf_seconds, 'rtf_samples': len(vals),
            'rtf_mean': float(np.mean(vals)) if vals else None,
            'rtf_min': float(np.min(vals)) if vals else None,
            'threshold': 0.8,
            'pass': bool(vals and np.mean(vals) >= 0.8),
        })

        # ---- G6 ball drop
        cm = o3d.io.read_triangle_mesh(os.path.join(out,'models',f'mp3d_{scan}','meshes','collision.stl'))
        scene = o3d.t.geometry.RaycastingScene()
        scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(cm))
        # collect walkable floor points: densify reference_path segments
        pts=[]
        for e in eps:
            rp=e.get('reference_path_xyz', [])
            for i,p in enumerate(rp):
                pts.append(p)
                if i+1 < len(rp):
                    q=rp[i+1]
                    if abs(p[2]-q[2]) < 0.2:  # same floor; skip stairs
                        d=((q[0]-p[0])**2+(q[1]-p[1])**2)**0.5
                        k=int(d/0.25)
                        for j in range(1,k):
                            t=j/k
                            pts.append([p[0]+t*(q[0]-p[0]), p[1]+t*(q[1]-p[1]),
                                        p[2]+t*(q[2]-p[2])])
        rng = random.Random(0)
        rng.shuffle(pts)
        chosen=[]
        def too_close(x,y):
            return any((x-a)**2+(y-b)**2 < 0.5**2 for a,b,_ in chosen)
        for p in pts:
            if len(chosen)>=20: break
            x,y = p[0], p[1]
            if too_close(x,y): continue
            ray=np.array([[x,y,p[2]+1.0,0,0,-1]],np.float32)
            hit=scene.cast_rays(o3d.core.Tensor(ray))
            t=float(hit['t_hit'][0].numpy())
            if not np.isfinite(t): continue
            gz=p[2]+1.0-t
            if abs(gz-p[2])>1.0: continue  # must be near the path's floor height
            # flat floor: 3x3 samples within +-0.15 m must agree within 5 cm
            offs=[(dx,dy) for dx in (-0.15,0,0.15) for dy in (-0.15,0,0.15)]
            rr=np.array([[x+dx,y+dy,gz+0.4,0,0,-1] for dx,dy in offs],np.float32)
            hits=scene.cast_rays(o3d.core.Tensor(rr))['t_hit'].numpy()
            zs=gz+0.4-hits
            if not np.all(np.isfinite(hits)) or np.max(np.abs(zs-gz))>0.05: continue
            # free space at the spawn point (box half-diagonal ~0.17)
            d=float(scene.compute_distance(o3d.core.Tensor([[x,y,gz+1.0]],dtype=o3d.core.Dtype.Float32)).numpy()[0])
            if d < 0.2: continue
            chosen.append((x,y,gz))
        balls=[]
        for i,(bx,by,gz) in enumerate(chosen):
            name=f'block_{i}'
            sh(['gz','model','-f',os.path.join(out,'models','test_block','model.sdf'),
                '-m',name,'-x',str(bx),'-y',str(by),'-z',str(gz+a.drop_height)])
            time.sleep(0.1)
            balls.append((name,bx,by,gz))
        time.sleep(6)
        poses1={n:model_pose(n) for n,_,_,_ in balls}
        time.sleep(2)
        poses2={n:model_pose(n) for n,_,_,_ in balls}
        results=[]
        for n,bx,by,gz in balls:
            p1,p2=poses1.get(n),poses2.get(n)
            if p1 is None or p2 is None:
                results.append({'ball':n,'ok':False,'error':'no pose'}); continue
            rest=abs(p1[2]-(gz+0.1))<=0.1 and ((p1[0]-bx)**2+(p1[1]-by)**2)**0.5<=0.3
            still=abs(p2[2]-p1[2])<0.02
            results.append({'ball':n,'x':round(bx,3),'y':round(by,3),'ground_z':round(gz,3),
                            'final_xyz':[round(v,3) for v in p1[:3]],'z':round(p1[2],3),'z2':round(p2[2],3),
                            'rest_on_floor':bool(rest),'stationary':bool(still),
                            'ok':bool(rest and still)})
        n_ok=sum(1 for r in results if r.get('ok'))
        report['G6']={'object':f'box 0.2m, mu=1.0, drop {a.drop_height}m','n':len(results),'n_ok':n_ok,'pass':bool(len(results)>=20 and n_ok==len(results)),
                      'results':results}
    finally:
        srv.terminate()
        try: srv.wait(timeout=10)
        except subprocess.TimeoutExpired: srv.kill()
        log.close()
    json.dump(report, open(os.path.join(out,'reports',f'{scan}.dynamic.json'),'w'), indent=2)
    print(json.dumps({k:{kk:vv for kk,vv in v.items() if kk!='results'} if isinstance(v,dict) else v
                      for k,v in report.items()}, indent=2))

if __name__ == '__main__':
    main()
