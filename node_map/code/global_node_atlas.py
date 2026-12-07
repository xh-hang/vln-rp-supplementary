"""Single-writer atlas: stable building-local world coordinates, causal first-seen geometry."""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import sys
import tempfile
from itertools import groupby

sys.path.insert(0,str(Path(__file__).resolve().parent))
from scene_node_store import new_scene, read_scene, footprint


def read_atlas(path):
    atlas = json.loads(Path(path).read_text())
    if atlas.get('schema') != 'hsgm.instruction-maps/1':
        raise ValueError('Expected hsgm.instruction-maps/1')
    return atlas


def save(path, atlas):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as f:
        try:
            json.dump(atlas,f,allow_nan=False,separators=(',',':'))
            f.flush()
            os.fsync(f.fileno())
            f.close()
            os.replace(f.name,path)
        finally:
            Path(f.name).unlink(missing_ok=True)


def expand(rows):
    return {(x,z,y) for x,z,lo,hi in rows for y in range(lo,hi+1)}


def compact(cells):
    rows = []
    for (x,z), col in groupby(sorted(cells), key=lambda v:v[:2]):
        for _, seq in groupby(enumerate(p[2] for p in col), key=lambda v:v[1]-v[0]):
            ys = [v for i,v in seq]
            rows.append([x,z,ys[0],ys[-1]])
    return rows


def append_episode(path, src, ep):
    """Atomically checkpoint a completed visit. Writers must run serially."""
    path = Path(path)
    atlas = read_atlas(path) if path.exists() else dict(schema='hsgm.instruction-maps/1',buildings={})
    building = atlas['buildings'].setdefault(src['scene'],dict(episodes={}))
    if ep in building['episodes']:
        raise ValueError(f'Instruction already recorded: {src["scene"]}/{ep}')
    h = building['episodes'][ep] = copy.deepcopy(src['episodes'][ep])
    b = h['map'] = dict(floors={}, nodes={}, door_observations={}, timeline=[], coordinates=dict(src['coordinates'], temporal_scope='Current instruction through the current decision only.'))
    hmap = {}
    for snap in h['snapshots']:
        fid = snap['frame']
        n = len(b['timeline']); b['timeline'].append(fid)
        y = snap['floor_y']
        # Episode-local mapper floor_level is zero even when visits start on different storeys.
        near = [(abs(f['y']-y),k) for k,f in b['floors'].items() if abs(f['y']-y)<.6]
        key = min(near)[1] if near else f'F{len(b["floors"])}'
        floor = b['floors'].setdefault(key,dict(y=y, regions={}))
        snap.update(seq=n,atlas_floor=key)
        frontier = {}
        for rid in snap.pop('region_ids'):
            old = src['regions'][rid]
            reg = floor['regions'].setdefault(rid,dict(tile_xz=old['tile_xz'], first_seen={}))
            for label, rows in old['observations'][fid].items():
                if label=='frontier':
                    frontier[rid]=rows
                    continue
                events = reg['first_seen'].setdefault(label,[])
                known = hmap.get((key,rid,label))
                if known is None:
                    known = hmap[key,rid,label] = set().union(*(expand(r) for _,r in events))
                new = expand(rows) - known
                if new:
                    events.append([n,compact(new)])
                    known.update(new)
        snap['current_frontier'] = frontier
        for k in snap['doors']:
            b['door_observations'][k] = src['door_observations'][k]
        for c in snap['candidates']:
            xyz = c['world_xyz']
            matches = [(math.dist(node['anchor'],xyz),k) for k,node in b['nodes'].items() if math.dist(node['anchor'],xyz)<=.25]
            nk = min(matches)[1] if matches else f'N{len(b["nodes"])+1}'
            b['nodes'].setdefault(nk,dict(anchor=xyz,observations=[]))['observations'].append(c['id'])
            c['node']=nk
    save(path,atlas)


def view(atlas,sceneid,frame,node=None):
    """Build a transient, current-floor rendering/query view from committed evidence only."""
    ep=frame.split('/')[0]; h=atlas['buildings'][sceneid]['episodes'][ep]; b=h['map']
    current=next(s for s in h['snapshots'] if s['frame']==frame)
    key,end=current['atlas_floor'],current['seq']
    scene=new_scene(sceneid); snap=dict(current,region_ids=[])
    for rid,region in b['floors'][key]['regions'].items():
        layers={}
        for label,events in region['first_seen'].items():
            rows=[row for seq,rs in events if seq<=end for row in rs]
            if rows: layers[label]=rows
        if rid in current['current_frontier']: layers['frontier']=current['current_frontier'][rid]
        if layers:
            snap['region_ids'].append(rid)
            scene['regions'][rid]=dict(tile_xz=region['tile_xz'],observations={frame:layers})
    doors={}; known={}; occurrences=[]
    for old in h['snapshots']:
        if old['seq']>end or old['atlas_floor']!=key: continue
        for k in old['doors']:
            x,y,z=h['trajectory'][old['trajectory_end']]['xyz']
            doors[k]=dict(b['door_observations'][k],id=k,observed_from_xz=[x,z])
        for c in old['candidates']:
            known[c['node']]=c
            if c['node']==node: occurrences.append(c)
    scene['door_observations']=doors
    snap['candidates']=[]
    for c in current['candidates']:
        x,y,z=c['world_xyz']; refs=[k for k,d in doors.items() if d['estimated_xz'] is not None and abs(d['floor_y']-y)<.6 and math.dist(d['estimated_xz'],[x,z])<=1.5]
        snap['candidates'].append(dict(c,nearby_door_observations=refs))
    query=dict(frame=frame, candidates=snap['candidates'], doors=list(doors.values()), known_waypoints=list(known.values()), node_observations=occurrences, prior_walked_xyz={}, walked_xyz=[t['xyz'] for t in h['trajectory'][:snap['trajectory_end']+1]], obstacle_cells=len(footprint(scene,snap,'obstacle')),navigable_cells=len(footprint(scene,snap,'navigable')))
    return scene,h,snap,query


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path);parser.add_argument('atlas',type=Path)
    args=parser.parse_args()
    if args.atlas.exists(): parser.error('Migration expects a new atlas; use append_episode for new visits.')
    for file in sorted(args.source.glob('*.json')):
        src=read_scene(file)
        for ep in src['episodes']: append_episode(args.atlas,src,ep)
