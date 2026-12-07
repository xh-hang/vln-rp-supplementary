"""Persistent spatial nodes in Habitat world coordinates; no raster/point-cloud I/O."""
import json
from pathlib import Path

import numpy as np

CELL = 0.1
TILE = 10


def new_scene(scene_id):
    return dict(schema='hsgm.scene-nodes/1', scene=scene_id, coordinates=dict(
        system='Habitat world XYZ, metres, Y up', grid_origin_xyz=[0, 0, 0],
        cell_m=CELL, region_width_cells=TILE,
        native_to_world='origin_xyz + [native[0],native[2]+1.2,native[1]]',
        span_fields=['local_x_cell','local_z_cell','world_y_cell_min','world_y_cell_max_inclusive'],
        temporal_scope='An observation is the cumulative mapper state at the specified decision frame within one episode.'),
        nodes={}, regions={}, episodes={}, door_observations={})


def add_geometry(scene, snapshot, origin_xyz, layers):
    """One persistent column per square metre. Store occupied vertical runs, not point samples."""
    region_ids = set()
    for label, cloud in layers.items():
        local = np.asarray(cloud, dtype=np.float64).reshape(-1, 3)
        if not len(local):
            continue
        if not np.isfinite(local).all():
            raise ValueError(f'{snapshot["frame"]}: nonfinite {label} coordinate')
        world = local[:, [0, 2, 1]] + origin_xyz + [0, 1.2, 0]
        cells = np.floor(world / CELL).astype(np.int64)
        # Lexicographic x,z,y order makes connected vertical runs adjacent.
        columns = np.unique(cells[:, [0, 2, 1]], axis=0)
        breaks = np.flatnonzero(np.any(columns[1:] - columns[:-1] != [0, 0, 1], axis=1)) + 1
        starts = columns[np.r_[0, breaks]].tolist()
        ends = columns[np.r_[breaks - 1, len(columns) - 1], 2].tolist()
        for (x, z, lo), hi in zip(starts, ends):
            tx, dx = divmod(x, TILE)
            tz, dz = divmod(z, TILE)
            rid = f'R{tx},{tz}'
            region = scene['regions'].setdefault(rid, dict(tile_xz=[tx, tz], observations={}))
            observation = region['observations'].setdefault(snapshot['frame'], {})
            observation.setdefault(label, []).append([dx, dz, lo, hi])
            region_ids.add(rid)
    snapshot['region_ids'] = sorted(region_ids)


def spans(scene, snapshot, label):
    """Return world-cell (x,z,lowest y,highest y), exactly at this decision."""
    for rid in snapshot['region_ids']:
        region = scene['regions'][rid]
        tx, tz = region['tile_xz']
        observation = region['observations'][snapshot['frame']]
        for dx, dz, lo, hi in observation.get(label, ()):
            yield tx*TILE + dx, tz*TILE + dz, lo, hi


def voxels(scene, snapshot, label):
    for x, z, lo, hi in spans(scene, snapshot, label):
        for y in range(lo, hi + 1):
            yield x, y, z


def footprint(scene, snapshot, label):
    return {(x, z) for x, z, _, _ in spans(scene, snapshot, label)}


def read_scene(path):
    scene = json.loads(Path(path).read_text())
    if scene.get('schema') != 'hsgm.scene-nodes/1':
        raise ValueError('Expected hsgm.scene-nodes/1')
    return scene


def query_frame(scene, frame, node=None):
    ep = scene['episodes'][frame.split('/')[0]]
    snap = next(s for s in ep['snapshots'] if s['frame'] == frame)
    end = snap['trajectory_end']
    doors, occurrences = {}, []
    for observed in ep['snapshots']:
        if observed['trajectory_end'] > end:
            break
        for key in observed['doors']:
            xyz = ep['trajectory'][observed['trajectory_end']]['xyz']
            doors[key] = dict(scene['door_observations'][key], id=key, observed_from_xz=[xyz[0],xyz[2]])
        candidates = [dict(c, nearby_door_observations=[k for k in c['nearby_door_observations'] if k in doors]) for c in observed['candidates']]
        occurrences.extend(c for c in candidates if c['node'] == node)
    return dict(frame=frame, candidates=candidates, node_observations=occurrences, doors=list(doors.values()),
                walked_xyz=[t['xyz'] for t in ep['trajectory'][:end+1]],
                obstacle_cells=len(footprint(scene,snap,'obstacle')), navigable_cells=len(footprint(scene,snap,'navigable')))


def projection(history, snap, size):
    rotation = np.array(snap['camera_to_world'])
    right, forward = rotation[[0,2], 0], -rotation[[0,2], 2]
    axes = np.array([right / np.linalg.norm(right), -forward / np.linalg.norm(forward)])
    pos = np.asarray(history['trajectory'][snap['trajectory_end']]['xyz'])[[0,2]]
    def pixel(xz):
        return ((np.asarray(xz) - pos) @ axes.T) * (size / snap['view_width_m']) + size / 2
    return pixel


def render_base(scene, history, snap, size=720):
    from PIL import Image, ImageDraw
    im = Image.new('RGB', (size, size), 'white')
    draw = ImageDraw.Draw(im)
    pixel = projection(history, snap, size)
    corners = np.array([[0,0],[1,0],[1,1],[0,1]])
    for label, fill in [('navigable','#c8c8c8'),('stair','#87a58c'),('obstacle','#282828'),('frontier','#d29d42')]:
        cells = np.array(sorted(footprint(scene, snap, label)), dtype=int).reshape(-1,1,2)
        polygons = pixel((cells + corners) * CELL).round().astype(int)
        for polygon in polygons:
            draw.polygon(list(map(tuple, polygon)), fill=fill)
    # Name objects at witnessed cells (one label per connected component).
    from scipy.ndimage import label as components, find_objects
    labels = {name for rid in snap['region_ids'] for name in scene['regions'][rid]['observations'][snap['frame']] if name.startswith('object:')}
    for name in sorted(labels):
        cells = np.array(sorted(footprint(scene, snap, name)))
        low = cells.min(axis=0)
        grid = np.zeros(cells.max(axis=0)-low+1, dtype=bool)
        grid[tuple((cells-low).T)] = True
        groups, _ = components(grid, structure=np.ones((3,3)))
        for ident, window in enumerate(find_objects(groups), 1):
            members = np.argwhere(groups[window] == ident)
            at = members[np.argmin(np.sum((members-members.mean(axis=0))**2,axis=1))]
            center = low + [s.start for s in window] + at + 0.5
            draw.text(tuple(pixel(center*CELL)), name[7:], fill='black', stroke_width=1, stroke_fill='white')
    return im
