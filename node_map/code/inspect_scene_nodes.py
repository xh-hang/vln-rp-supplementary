"""Inspect a decision frame in the global atlas, a legacy scene JSON or a scene directory."""
import argparse
from functools import partial
import json
from pathlib import Path
import sys

import numpy as np
from PIL import ImageDraw

ROOT = Path(__file__).resolve().parent
DEFAULT_ATLAS = ROOT / 'instruction-node-memory.json'
sys.path.insert(0, str(ROOT))
from global_node_atlas import read_atlas, view
from scene_node_store import projection, query_frame, read_scene, render_base


def legacy_view(scene, frame, node=None):
    history = scene['episodes'][frame.split('/')[0]]
    known = {}
    for snap in history['snapshots']:
        known.update((c['node'], c) for c in snap['candidates'])
        if snap['frame'] == frame:
            query = query_frame(scene, frame, node)
            query.update(known_waypoints=list(known.values()), prior_walked_xyz={})
            return scene, history, snap, query
    raise ValueError(f'Unknown frame {frame}')


def buildings(source):
    """Yield each building's episode index and callable causal frame reader."""
    if source.is_dir():
        paths = sorted(source.glob('*.json'))
        if not paths:
            raise ValueError(f'No scene node files in {source}')
    else:
        try:
            atlas = read_atlas(source)
        except ValueError:
            paths = [source]  # Legacy JSON uses a different schema.
        else:
            for name, building in sorted(atlas['buildings'].items()):
                yield name, building['episodes'], partial(view, atlas, name)
            return
    for path in paths:
        scene = read_scene(path)
        yield scene['scene'], scene['episodes'], partial(legacy_view, scene)


def draw_trails(draw, project, query):
    def track(xyz, color, width):
        points = [tuple(p) for p in project(np.asarray(xyz).reshape(-1, 3)[:, [0, 2]])]
        if len(points) > 1:
            draw.line(points, fill=color, width=width)
        elif points:
            draw.point(points[0], fill=color)
    for xyz in query['prior_walked_xyz'].values():
        track(xyz, '#80849a', 3)
    track(query['walked_xyz'], '#a1460c', 4)


def render_view(scene, history, snap, query):
    image = render_base(scene, history, snap)
    draw = ImageDraw.Draw(image)
    project = projection(history, snap, image.width)
    draw_trails(draw, project, query)
    origin = np.asarray(history['origin_xyz'])[[0,2]]
    for c in snap['candidates']:
        route = c['simulation_route']
        if route['planned']:
            path = [tuple(p) for p in project(np.array(route['path'])[:,:2]+origin)]
            if len(path)>1:
                draw.line(path, fill='#34879c', width=3)
    current_nodes = {c['node'] for c in snap['candidates']}
    for c in query['known_waypoints']:
        if c['node'] not in current_nodes:
            x,y = project(np.array(c['world_xyz'])[[0,2]])
            draw.rectangle((x-2,y-2,x+2,y+2), fill='#506975')
            draw.text((x+4,y+1), c['node'], fill='#506975', stroke_width=1, stroke_fill='white')
    label_boxes = []
    for i,c in enumerate(snap['candidates'],1):
        if not c['simulation_route']['planned']:
            continue
        x,y = project(np.array(c['world_xyz'])[[0,2]])
        text = f"{i} {c['node']}"
        for dx,dy in [(6,-14),(6,6),(-42,-14),(-42,6),(6,23)]:
            at = (x+dx,y+dy)
            box = draw.textbbox(at,text,stroke_width=1)
            if not any(box[0]<r[2]+2 and box[2]+2>r[0] and box[1]<r[3]+2 and box[3]+2>r[1] for r in label_boxes): break
        label_boxes.append(box)
        draw.line((x,y,*at),fill='#00366d')
        draw.ellipse((x-4,y-4,x+4,y+4), fill='white', outline='#00366d', width=2)
        draw.text(at,text,fill='#00366d', stroke_width=1, stroke_fill='white')
    x,y = project(np.array(query['walked_xyz'][-1])[[0,2]])
    draw.polygon([(x,y-8),(x-5,y+5),(x+5,y+5)], fill='#9c3814')
    for i, door in enumerate(query['doors'], 1):
        if door['estimated_xz'] is None:
            continue
        x,y = project(door['estimated_xz'])
        draw.polygon([(x,y-6),(x+6,y),(x,y+6),(x-6,y)],fill='#821d79',outline='white')
        draw.text((x+8,y-12),f'D{i}',fill='#821d79',stroke_width=1,stroke_fill='white')
    return image


def render(scene, frame, query):
    """Keep the original legacy scene rendering entry point."""
    _, h, snap, normalized = legacy_view(scene, frame)
    return render_view(scene, h, snap, dict(normalized, **query))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', nargs='?', type=Path, default=DEFAULT_ATLAS)
    parser.add_argument('frame')
    parser.add_argument('--scene-id', help='Select building when frame IDs overlap')
    parser.add_argument('--node')
    parser.add_argument('--map',type=Path, help='Optional PNG export')
    args = parser.parse_args()
    ep = args.frame.split('/')[0]
    try:
        matches = [reader for name, episodes, reader in buildings(args.source)
                   if (args.scene_id is None or name == args.scene_id) and ep in episodes
                   and any(s['frame'] == args.frame for s in episodes[ep]['snapshots'])]
        if not matches:
            parser.error(f'Unknown scene or frame {args.frame}')
        if len(matches) > 1:
            parser.error(f'Ambiguous frame {args.frame}; supply --scene-id')
        scene, history, snap, result = matches[0](args.frame, args.node)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    if args.map:
        render_view(scene,history,snap,result).save(args.map)
    print(json.dumps(result, ensure_ascii=False, indent=2))
