#!/usr/bin/env python3
"""G7: capture Gazebo camera frames at 5 poses and render Habitat ground truth.

Requires a running gzserver with the probe0 model spawned. Moves probe0,
captures one Gazebo frame from its camera topic, renders the same pose in
Habitat, and writes side-by-side comparisons + stats.

Usage: run_g7.py <scan> <out_root> <val_unseen.json> <env_python> <n_poses>
"""
import json, os, subprocess, sys, time
import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gz_capture import unescape

SCAN = sys.argv[1]; OUT = sys.argv[2]; SRC = sys.argv[3]; ENVPY = sys.argv[4]
N = int(sys.argv[5]) if len(sys.argv) > 5 else 5
GLB = f'/home/hang/workspace/hsgm_repro/data/scene_datasets/mp3d/{SCAN}/{SCAN}.glb'
TOPIC = '/gazebo/default/probe0/link/cam/image'
SHOTS = os.path.join(OUT, 'screenshots', f'mp3d_{SCAN}')
os.makedirs(SHOTS, exist_ok=True)

eps = [json.loads(l) for l in open(os.path.join(OUT, 'episodes', f'{SCAN}.jsonl'))]
raw = {e['episode_id']: e for e in json.load(open(SRC))['episodes'] if SCAN in e['scene_id']}

# pick N distinct start poses
seen = set(); picks = []
for e in eps:
    key = tuple(round(v, 3) for v in e['start_xyz_yaw'])
    if key in seen: continue
    seen.add(key); picks.append(e)
    if len(picks) >= N: break

def parse_image(path):
    s = open(path, 'r', errors='replace').read()
    k = s.rfind('image {')
    if k < 0: return None
    seg = s[k:]
    def field(name):
        p = seg.find(name + ':')
        if p < 0: return None
        j = p + len(name) + 1
        while j < len(seg) and seg[j] in ' \t': j += 1
        e2 = j
        while e2 < len(seg) and seg[e2].isdigit(): e2 += 1
        return int(seg[j:e2]) if e2 > j else None
    w, h, fmt = field('width'), field('height'), field('pixel_format')
    dp = seg.find('data: "')
    data, _ = unescape(seg, dp + len('data: "'))
    ch = 3 if fmt == 3 else 1
    if len(data) < w*h*ch: return None
    arr = np.frombuffer(data[:w*h*ch], np.uint8).reshape(h, w, ch)
    return arr

results = []
for i, e in enumerate(picks):
    x, y, z, yaw = e['start_xyz_yaw']
    gzout = os.path.join(SHOTS, f'pose{i}_gazebo.png')
    hbout = os.path.join(SHOTS, f'pose{i}_habitat.png')
    subprocess.run(['gz','model','-m','probe0','-x',str(x),'-y',str(y),'-z',str(z),
                    '-Y',str(yaw)], check=False, capture_output=True)
    time.sleep(2.0)
    rawfile = f'/tmp/g7_{SCAN}_{i}.txt'
    with open(rawfile,'w') as f:
        subprocess.run(['gz','topic','-e',TOPIC,'-u','-d','2'], stdout=f,
                       stderr=subprocess.DEVNULL, timeout=8, check=False)
    arr = parse_image(rawfile)
    if arr is None:
        results.append({'episode_id': e['episode_id'], 'ok': False, 'error': 'gazebo capture failed'})
        continue
    img = Image.fromarray(arr); img.save(gzout)
    hb = raw[e['episode_id']]
    sp, sq = hb['start_position'], hb['start_rotation']
    subprocess.run([ENVPY,'-I', os.path.join(os.path.dirname(os.path.abspath(__file__)),'habitat_render.py'),
                    GLB, str(sp[0]), str(sp[1]), str(sp[2]),
                    str(sq[0]), str(sq[1]), str(sq[2]), str(sq[3]), hbout],
                   capture_output=True, timeout=120, check=False)
    if not os.path.exists(hbout):
        results.append({'episode_id': e['episode_id'], 'ok': False, 'error': 'habitat render failed'})
        continue
    g = np.asarray(img).astype(float); h = np.asarray(Image.open(hbout).convert('RGB')).astype(float)
    side = Image.new('RGB', (img.width*2+10, img.height), (0,0,0))
    side.paste(img, (0,0)); side.paste(Image.open(hbout).convert('RGB'), (img.width+10,0))
    sidepath = os.path.join(SHOTS, f'pose{i}_sidebyside.png'); side.save(sidepath)
    # lighting-robust structure similarity: compare grayscale gradients
    gg = np.asarray(img.convert('L')).astype(float); hg = np.asarray(Image.open(hbout).convert('L')).astype(float)
    ggrad = np.hypot(*np.gradient(gg)); hgrad = np.hypot(*np.gradient(hg))
    corr = float(np.corrcoef(ggrad.ravel(), hgrad.ravel())[0,1])
    results.append({
        'episode_id': e['episode_id'], 'ok': True,
        'pose_xyz_yaw': [round(v,3) for v in e['start_xyz_yaw']],
        'gazebo_mean': float(g.mean()), 'gazebo_std': float(g.std()),
        'habitat_mean': float(h.mean()), 'habitat_std': float(h.std()),
        'gradient_corr': round(corr, 3),
        'side_by_side': sidepath,
    })
    print(json.dumps(results[-1]))

json.dump(results, open(os.path.join(OUT,'reports',f'{SCAN}.g7.json'),'w'), indent=2)
