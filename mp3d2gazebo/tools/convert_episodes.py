#!/usr/bin/env python3
"""Convert R2R-CE episodes for one scan into Gazebo (Z-up) coordinates.

Habitat is Y-up, agent forward -Z. Gazebo/ROS is Z-up, yaw 0 along +X.
Mapping: p_g = (x_h, -z_h, y_h);  f_g = (f_hx, -f_hz, f_hy);
         yaw_g = atan2(f_gy, f_gx).
start_rotation is xyzw (verified: x=z=0 across all episodes).

Usage: convert_episodes.py <episodes.json> <scan> <out.jsonl>
"""
import json, math, sys
import numpy as np

def quat_forward_xyzw(q):
    x, y, z, w = q
    qv = np.array([x, y, z], dtype=float)
    v = np.array([0.0, 0.0, -1.0])
    t = 2.0 * np.cross(qv, v)
    return v + w * t + np.cross(qv, t)

def h2g(p):
    return [float(p[0]), float(-p[2]), float(p[1])]

def main():
    src, scan, out = sys.argv[1], sys.argv[2], sys.argv[3]
    eps = [e for e in json.load(open(src))['episodes'] if scan in e['scene_id']]
    n = 0
    with open(out, 'w') as f:
        for e in eps:
            q = e['start_rotation']
            fh = quat_forward_xyzw(q)
            fg = np.array([fh[0], -fh[2], fh[1]])
            yaw = math.atan2(fg[1], fg[0])
            p = h2g(e['start_position'])
            rec = {
                'episode_id': e['episode_id'],
                'trajectory_id': e['trajectory_id'],
                'scan': scan,
                'start_xyz_yaw': [p[0], p[1], p[2], float(yaw)],
                'reference_path_xyz': [h2g(pt) for pt in e.get('reference_path', [])],
                'goals_xyz': [h2g(g['position']) for g in e.get('goals', [])],
                'goal_radii': [g.get('radius') for g in e.get('goals', [])],
                'instruction': e.get('instruction', {}).get('instruction_text', ''),
            }
            f.write(json.dumps(rec, ensure_ascii=False) + '\n')
            n += 1
    print(json.dumps({'scan': scan, 'episodes_written': n, 'out': out}))

if __name__ == '__main__':
    main()
