#!/usr/bin/env python3
"""Verify Gazebo/Habitat parity for one scan over N episode starts.

Assumes a gzserver is running with the scene and a probe0 (test_probe) model.
Renders Gazebo frames (last image of the stream) and Habitat frames in-process,
then computes PSNR / SSIM / colour error / gradient correlation.

Usage: verify_parity.py <scan> <out_root> <val_unseen.json> <env_python> <n>
Env: GAZEBO_MASTER_URI, GAZEBO_MODEL_PATH should point at the model.
"""
import json, os, subprocess, sys, time
import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter
import habitat_sim, magnum as mn

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gz_capture import unescape

SCAN, OUT, SRC, ENVPY = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
N = int(sys.argv[5]) if len(sys.argv) > 5 else 5
HSGM_ROOT = os.environ.get('HSGM_ROOT', os.path.expanduser('~/workspace/hsgm_repro'))
GLB = os.path.join(HSGM_ROOT, 'data/scene_datasets/mp3d', SCAN, SCAN + '.glb')
SHOTS = os.path.join(OUT, 'screenshots', f'mp3d_{SCAN}')
os.makedirs(SHOTS, exist_ok=True)

def parse_last_image(path):
    s = open(path, 'r', errors='replace').read()
    k = s.rfind('image {')
    if k < 0: return None
    seg = s[k:]
    def fld(n):
        p = seg.find(n + ':'); j = p + len(n) + 1
        while seg[j] in ' \t': j += 1
        e = j
        while seg[e].isdigit(): e += 1
        return int(seg[j:e])
    w, h, fmt = fld('width'), fld('height'), fld('pixel_format')
    dp = seg.find('data: "'); data, _ = unescape(seg, dp + len('data: "'))
    if len(data) < w * h * 3: return None
    return np.frombuffer(data[:w*h*3], np.uint8).reshape(h, w, 3)

def psnr(a, b):
    mse = np.mean((a.astype(float) - b.astype(float))**2)
    return float('inf') if mse == 0 else float(10*np.log10(255*255/mse))

def ssim(g1, g2):
    g1 = g1.astype(float); g2 = g2.astype(float)
    C1, C2 = (0.01*255)**2, (0.03*255)**2
    mu1 = gaussian_filter(g1, 1.5); mu2 = gaussian_filter(g2, 1.5)
    s1 = gaussian_filter(g1*g1, 1.5) - mu1*mu1
    s2 = gaussian_filter(g2*g2, 1.5) - mu2*mu2
    s12 = gaussian_filter(g1*g2, 1.5) - mu1*mu2
    return float(np.mean(((2*mu1*mu2+C1)*(2*s12+C2))/((mu1*mu1+mu2*mu2+C1)*(s1+s2+C2))))

def grad_corr(a, b):
    ga = np.hypot(*np.gradient(a.astype(float))); gb = np.hypot(*np.gradient(b.astype(float)))
    return float(np.corrcoef(ga.ravel(), gb.ravel())[0,1])

def capture_gazebo(outpath):
    f = '/tmp/verify_stream.txt'
    with open(f, 'w') as fh:
        subprocess.run(['gz','topic','-e','/gazebo/default/probe0/link/cam/image','-u','-d','2'],
                       stdout=fh, stderr=subprocess.DEVNULL, timeout=15, check=False)
    arr = parse_last_image(f)
    if arr is not None: Image.fromarray(arr).save(outpath)
    return arr

# load poses
eps = [json.loads(l) for l in open(os.path.join(OUT,'episodes',f'{SCAN}.jsonl'))]
raw = {e['episode_id']: e for e in json.load(open(SRC))['episodes'] if SCAN in e['scene_id']}
seen=set(); picks=[]
for e in eps:
    k = tuple(round(v,3) for v in e['start_xyz_yaw'])
    if k in seen: continue
    seen.add(k); picks.append(e)
    if len(picks) >= N: break

# habitat simulator
cfg = habitat_sim.SimulatorConfiguration(); cfg.scene_id = GLB; cfg.gpu_device_id = 0
ac = habitat_sim.AgentConfiguration()
spec = habitat_sim.CameraSensorSpec(); spec.uuid='rgb'; spec.resolution=[480,640]; spec.hfov=90.0
spec.sensor_type = habitat_sim.SensorType.COLOR; spec.position = mn.Vector3(0,1.25,0)
ac.sensor_specifications=[spec]
sim = habitat_sim.Simulator(habitat_sim.Configuration(cfg,[ac]))

results=[]
for i,e in enumerate(picks):
    x,y,z,yaw = e['start_xyz_yaw']
    subprocess.run(['gz','model','-m','probe0','-x',str(x),'-y',str(y),'-z',str(z),'-Y',str(yaw)],
                   capture_output=True, check=False)
    time.sleep(2.0)
    gz = capture_gazebo(os.path.join(SHOTS, f'parity{i}_gazebo.png'))
    hb = raw[e['episode_id']]
    sp, sq = hb['start_position'], hb['start_rotation']
    st = sim.agents[0].get_state(); st.position = np.array(sp, dtype=np.float32); st.rotation = np.array(sq, dtype=np.float32)
    sim.agents[0].set_state(st)
    harr = sim.get_sensor_observations()['rgb'][:,:,:3]
    Image.fromarray(harr).save(os.path.join(SHOTS, f'parity{i}_habitat.png'))
    if gz is None:
        results.append({'episode_id': e['episode_id'], 'ok': False}); continue
    g = gz.astype(float); h = harr.astype(float)
    gL = g.mean(2); hL = h.mean(2)
    side = Image.new('RGB',(640*2+10,480),(0,0,0))
    side.paste(Image.fromarray(gz),(0,0)); side.paste(Image.fromarray(harr),(650,0))
    sp_path = os.path.join(SHOTS, f'parity{i}_side.png'); side.save(sp_path)
    r = {'episode_id': e['episode_id'], 'ok': True,
         'pose': [round(v,3) for v in e['start_xyz_yaw']],
         'psnr': round(psnr(g,h),2), 'ssim': round(ssim(gL,hL),4),
         'mean_abs_rgb': round(float(np.abs(g-h).mean()),2),
         'grad_corr': round(grad_corr(gL,hL),3),
         'gazebo_mean': round(float(g.mean()),1), 'habitat_mean': round(float(h.mean()),1),
         'side': sp_path}
    results.append(r); print(json.dumps(r))
sim.close()
json.dump(results, open(os.path.join(OUT,'reports',f'{SCAN}.parity.json'),'w'), indent=2)
