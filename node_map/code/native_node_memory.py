"""Replay native HSGM observations directly into one self-contained JSON per scene."""
import argparse
import hashlib
import json
import math
import os
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent
PROJECT = Path('/home/hang/workspace/hsgm_repro')
STREAM = Path('/home/hang/workspace/graph_Pluse/experiments/rgbd_stream/batch-01')
OUT = ROOT / 'native-node-memory-live-v1'


def load(path):
    return json.loads(path.read_text())


def world(local, origin):
    return np.asarray(local)[..., [0, 2, 1]] + origin + [0, 1.2, 0]


def points(pcd):
    if pcd.is_empty():
        return np.empty((0, 3))
    return pcd.point.positions.cpu().numpy()


def native_layers(mapper):
    layers = {'obstacle': points(mapper.obstacle_pcd), 'navigable': points(mapper.navigable_pcd)}
    for name in ('stair', 'frontier'):
        cloud = getattr(mapper, name + '_pcd', None)
        if cloud is not None:
            layers[name] = points(cloud)
    objects = defaultdict(list)
    for entity in mapper.object_entities:
        cloud = points(entity['pcd'])
        if len(cloud):
            objects['object:' + str(entity['class_name'])].append(cloud)
    layers.update({label: np.concatenate(clouds) for label, clouds in objects.items()})
    return layers


def geometry_fingerprints(layers, origin):
    """Independent input check: unique 10 cm world XYZ cells, lexicographic int64 LE rows."""
    result = {}
    for key, local in layers.items():
        xyz = world(np.asarray(local, dtype=np.float64), origin)
        cells = np.unique(np.floor(xyz / .1).astype('<i8'), axis=0)
        result[key] = dict(cells=len(cells), sha256=hashlib.sha256(cells.tobytes()).hexdigest())
    return result


def append_candidates(scene, snapshot, goals, origin, entities, obstacles, seen_doors, planner):
    fid = snapshot['frame']
    for index, goal in enumerate(goals, 1):
        local = np.asarray(goal['target'])
        xyz = world(local, origin).tolist()
        nearby = sorted(label for label, tree in entities.items() if tree.query(local)[0] <= 1.5)
        delta = obstacles - local
        mask = (delta[:, 2] >= .1) & (delta[:, 2] <= 1.2) & (np.linalg.norm(delta[:, :2], axis=1) <= .8)
        cells = np.floor(world(obstacles[mask], origin)[:, [0, 2]] / .1).astype(int)
        doors = []
        for ref in seen_doors:  # episode prefix through this frame, never the scene-wide inventory
            door = scene['door_observations'][ref]
            if (door['estimated_xz'] is not None and abs(door['floor_y'] - xyz[1]) < .6
                    and math.dist(door['estimated_xz'], [xyz[0], xyz[2]]) <= 1.5):
                doors.append(ref)
        matches = [(math.dist(node['anchor'], xyz), key) for key, node in scene['nodes'].items()
                   if math.dist(node['anchor'], xyz) <= .25]
        key = min(matches)[1] if matches else f'N{len(scene["nodes"]) + 1}'
        node = scene['nodes'].setdefault(key, dict(anchor=xyz, observations=[]))
        occurrence = f'{fid}/wp{index}'
        node['observations'].append(occurrence)
        record = planner[fid, index]
        path = record.get('path') or []
        if bool(record['planned']) != bool(path):
            raise ValueError(f'Inconsistent planner record for {occurrence}')
        snapshot['candidates'].append(dict(
            id=occurrence, node=key, native_target=goal['target'], native_path=goal['path'], world_xyz=xyz,
            nearby_object_classes=nearby, obstacle_cells_xz_10cm=np.unique(cells, axis=0).tolist(),
            nearby_door_observations=doors,
            simulation_route=dict(backend='habitat_navmesh', planned=bool(record['planned']), path=path)))


def run(out=None, atlas_path=None):
    # Explicit directory keeps the historical snapshot export available for comparison.
    if out is None and atlas_path is None:
        atlas_path = ROOT / 'instruction-node-memory.json'
    if atlas_path is not None:
        atlas_path = Path(atlas_path).resolve()
    if out is not None:
        out = Path(out).resolve()  # resolve relative CLI paths before entering native model directory
    sys.path.insert(0, str(ROOT))  # also works with python -I
    from scene_node_store import add_geometry, new_scene
    from replay_scene_doors import measure
    from habitat_sim.utils.common import quat_from_coeffs

    records = load(ROOT / 'habitat-route-integration-02.json')
    planner = {(r['frame'], r['candidate']): r for r in records}
    if len(planner) != len(records):
        raise ValueError('Duplicate frame/candidate in validated planner records')
    detections = defaultdict(list)
    for item in load(ROOT / 'bev-multiscene-v1/door-replay/edge-filter-removed.json'):
        detections[item['id']].append(item)
    episodes = defaultdict(list)
    for file in sorted((ROOT / 'native-hsgm-paired').glob('[0-9]*.json'), key=lambda f: int(f.stem)):
        route = load(STREAM / file.stem / 'route.json')
        episodes[route['scene']].append((file, route))
    if not episodes:
        raise ValueError('No frozen native waypoint episodes')

    os.chdir(PROJECT / 'HSGM_public/src')  # native segmentation loads relative model weights
    sys.path.insert(0, str(ROOT / 'native-hsgm-source/src'))
    from mapper import Instruct_Mapper

    from global_node_atlas import append_episode, read_atlas
    existing = read_atlas(atlas_path)['buildings'] if atlas_path and atlas_path.exists() else {}
    if out is not None:
        out.mkdir(parents=True, exist_ok=False)
    for scene_id, inputs in episodes.items():
        scene = new_scene(scene_id)
        for file, route in inputs:
            episode = file.stem
            if atlas_path:
                scene = new_scene(scene_id)
            if episode in existing.get(scene_id, {}).get('episodes', {}):
                continue
            sampled = {int(row['id'].split('/')[1]): row for row in load(file)}
            origin = np.asarray(load(STREAM / episode / '0000/pose.json')['body_xyz'])
            history = scene['episodes'][episode] = dict(origin_xyz=origin.tolist(), intrinsics=route['intrinsics'],
                instruction=route['instruction'], trajectory=[], snapshots=[])
            seen_doors = []
            mapper = Instruct_Mapper(np.asarray(route['intrinsics']), grid_resolution=.05, pcd_resolution=.025,
                                     resolution=(240, 320))
            for step in range(max(sampled) + 1):
                fid = f'{episode}/{step:04d}'
                source = STREAM / fid
                pose = load(source / 'pose.json')
                body = pose['body_xyz']
                rotation = quat_from_coeffs(np.asarray(pose['sensor_rotation_xyzw']))
                if step == 0:
                    mapper.reset(origin, rotation)
                with Image.open(source / 'rgb.png') as image:
                    rgb = np.asarray(image.convert('RGB')).copy()
                mapper.update_multiview([dict(rgb=rgb, depth=np.load(source / 'depth.npy').squeeze(),
                                              position=np.asarray(body), rotation=rotation)])
                pose_fields = {k: pose[k] for k in ('yaw_deg', 'sensor_xyz', 'camera_to_world', 'sensor_rotation_xyzw')}
                history['trajectory'].append(dict(frame=fid, xyz=body, floor_level=int(mapper.floor_level), **pose_fields))
                if step not in sampled:
                    continue
                snapshot = dict(frame=fid, trajectory_end=step, floor_y=body[1], floor_level=int(mapper.floor_level),
                                view_width_m=9, candidates=[], doors=[], **pose_fields)
                layers = native_layers(mapper)
                snapshot['geometry_fingerprints'] = geometry_fingerprints(layers, origin)
                add_geometry(scene, snapshot, origin, layers)
                snapshot['obstacle_points'] = len(layers['obstacle'])
                entities = {k[len('object:'):]: cKDTree(v) for k, v in layers.items() if k.startswith('object:')}
                for idx, item in enumerate(detections[fid]):
                    key = f'{fid}/door{idx}'
                    evidence = measure(fid, item['box'])
                    scene['door_observations'][key] = dict(source='DETR-541', frame=fid, score=item['score'],
                        box=item['box'], estimated_xz=evidence['estimated_xz'], depth_evidence=evidence,
                        floor_y=body[1], state='unknown')
                    snapshot['doors'].append(key)
                seen_doors.extend(snapshot['doors'])
                append_candidates(scene, snapshot, sampled[step]['goals'], origin, entities, layers['obstacle'],
                                  seen_doors, planner)
                history['snapshots'].append(snapshot)
            if atlas_path:
                append_episode(atlas_path,scene,episode)
            print('mapped', episode, flush=True)
            del mapper
        if out is not None:
            with (out / f'{scene_id}.json').open('x') as stream:
                json.dump(scene, stream, allow_nan=False, separators=(',', ':'))
            print('wrote', scene_id, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--out', '--output-dir', type=Path, help='legacy per-scene snapshot export directory')
    group.add_argument('--atlas', type=Path, help='persistent atlas JSON (default: instruction-node-memory.json)')
    args = parser.parse_args()
    run(args.out,args.atlas)
