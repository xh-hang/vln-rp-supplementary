"""Add a live dual-BEV *only* to pinned native HSGM multiview decisions.

Install into a private extraction: python map_adapter.py install /path/to/upstream
Runtime: importable map_adapter + pinned graph_door modules (see --help),
NODE_TRACE_DIR (new per episode), NODE_EPISODE_ID (dataset ID). No API client here.
"""
import argparse
import base64
import hashlib
import json
import os
from pathlib import Path

AGENT_SHA = 'ee8dc78600a7e11d3aff5ce0bf02902e77ab7906be69da0c12fd66317eec7148'
MODULES = {
    'dual_bev': 'd5e5ad58cb77a1e76d596babba45f4c6cb42cc1c19386c606d7797d284eeea78',
    'scene_node_store': '56428bf30c882a395367de896f338edd478d404ede7eaced63189b50ea81f997',
    'native_node_memory': '844ee398156fb2833b541b09f7218089ae894a69bc131d7211e8ba3629a9311f',
    'inspect_scene_nodes': 'e51e2de5b3fb0bb08af2aa4359e942d0cb9d0cb26571ef084214e9896f08e37b',
    'global_node_atlas': '614d5b251955a8dece6c1e69e6cd0851d8c6e7a1cce1b4e14e6e42ed34462f77',
}
LEGEND = ('Supplemental map: left = current-instruction overview; right = forward-up 16 m local map. '
          'A label such as 2 / N7 means current native action 2, persistent node N7. '
          'N labels are memory only, never actions. Use the original response format and action menu.')


def install(upstream):
    path = Path(upstream) / 'src/agent/agent.py'
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != AGENT_SHA:
        raise ValueError('Expected pristine agent.py from native_gpt5_100_20261206_213332; refusing to patch')
    text = raw.decode('utf8')

    def after(anchor, addition):
        nonlocal text
        if text.count(anchor) != 1:
            raise ValueError(f'Expected one anchor: {anchor!r}')
        text = text.replace(anchor, anchor + addition)

    # Capture the path that already passed native preprocessing. No re-planning,
    # mutation of actions, or filtering/renumbering of native candidates.
    after('        action_idx = 1\n', '        self._node_paths = {}\n')
    after('                text = str(action_idx)\n', '                self._node_paths[text] = path\n')
    after('        pil_map_image = Image.fromarray(top_down_map_rgb)\n\n        active_instr = self.instruction\n',
          '        import map_adapter\n'
          '        self._node_part, node_folder = map_adapter.prepare(self, pil_labeled_rgb_image, view_images, pil_map_image)\n')
    after('            if self.instruction_obj.current_step_count <= rollback_step_threshold:\n',
          '                self._node_step = step\n')
    after('                    pil_map_image, prompt, self.img_buffer\n                )\n',
          '                map_adapter.log_attempt(node_folder, attempt, self._node_response_id, vlm_response_text)\n')
    # Modify only GPTAgent's multiview method, not decomposition, history or single-view calls.
    after('            front_img_b64 = self._pil_to_base64(front_rgb_image)\n', '            self._node_response_id = None\n')
    after('                {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{map_img_b64}", "detail": "high"}},\n            ])\n',
          '            import map_adapter\n'
          '            content_for_request.extend([{"type":"text", "text":map_adapter.LEGEND}, self._node_part])\n')
    marker = '    def _get_vlm_response_multiview(self, front_rgb_image: PIL.Image.Image, left_rgb_image: PIL.Image.Image,\n'
    start, end = text.split(marker)
    first, rest = end.split('    def _get_llm_response(', 1)
    anchor = '            result = response.choices[0].message.content\n'
    if first.count(anchor) != 1: raise ValueError('Unexpected multiview response builder')
    text = start + marker + first.replace(anchor, '            self._node_response_id = response.id\n' + anchor) + '    def _get_llm_response(' + rest
    compile(text, str(path), 'exec')
    tmp = path.with_suffix('.native100pilot.tmp')
    with tmp.open('x', encoding='utf8') as f: f.write(text)
    tmp.replace(path)


def check_modules():
    from importlib import import_module
    for name, expected in MODULES.items():
        p = Path(import_module(name).__file__)
        if hashlib.sha256(p.read_bytes()).hexdigest() != expected:
            raise ValueError(f'Not the pinned graph_door source: {p}')


def prepare(agent, front, views, native_map):
    """One call per native decision, outside the parser's retry/exception loop."""
    import numpy as np
    from scipy.spatial import cKDTree
    import dual_bev
    from native_node_memory import append_candidates, native_layers
    from scene_node_store import add_geometry, new_scene

    if not hasattr(agent, '_node_decision'):
        check_modules()
        if os.environ.get('NODE_BEV_FONT'): dual_bev.FONT = os.environ['NODE_BEV_FONT']
        agent._node_decision = 0
        agent._node_anchors = {}
        agent._node_known = {}
    eid, i = os.environ['NODE_EPISODE_ID'], agent._node_decision
    folder = Path(os.environ['NODE_TRACE_DIR']) / f'{i:04d}'
    folder.mkdir(parents=True, exist_ok=False)
    mapper = agent.mapper
    origin = np.asarray(mapper.initial_position)[[0,2,1]]
    body = np.asarray(agent.curr_obs['agent_state'].position)
    xyz = np.asarray(mapper.trajectory_position).reshape(-1,3)[:,[0,2,1]] + origin
    if not len(xyz) or not np.array_equal(body, xyz[-1]): xyz = np.vstack((xyz,body))
    # habitat_rotation premultiplies the Habitat camera-to-world matrix by the Y/Z swap.
    rotation = np.asarray(mapper.current_rotation, dtype=float)[[0,2,1]]
    floor = int(mapper.floor_level); sid = agent.config['scene_id']; fid = f'{eid}/{i:04d}'
    scene = new_scene(sid); scene['nodes'] = agent._node_anchors
    snap = dict(frame=fid, trajectory_end=len(xyz)-1, floor_y=float(body[1]), floor_level=floor,
                camera_to_world=rotation.tolist(), doors=[], candidates=[])
    layers = native_layers(mapper); add_geometry(scene, snap, origin, layers)
    actions = agent.last_actions
    keys = [k for k,v in actions.items() if v['type']=='waypoint']
    if keys != [str(n) for n in range(1, len(keys)+1)] or set(keys) != set(agent._node_paths):
        raise ValueError('Dual-BEV numbering would differ from native actions')
    goals, planner = [], {}
    for k in keys:
        path = np.asarray(agent._node_paths[k]).tolist()
        goals.append(dict(target=np.asarray(actions[k]['target_point_world']).tolist(), path=path))
        planner[fid,int(k)] = dict(planned=True, path=path)
    entities = {k[7:]: cKDTree(v) for k,v in layers.items() if k.startswith('object:')}
    append_candidates(scene, snap, goals, origin, entities, layers['obstacle'], [], planner)
    known = agent._node_known.setdefault(floor, {})
    for k, c in zip(keys, snap['candidates']):
        c['action_id'] = k
        c['simulation_route']['backend'] = 'native_hsgm_astar'
        known[c['node']] = c
    walked = xyz.tolist()
    query = dict(walked_xyz=walked, prior_walked_xyz={}, known_waypoints=list(known.values()), doors=[])
    history = dict(origin_xyz=origin.tolist(), trajectory=[{'xyz':p} for p in walked])
    image, scales = dual_bev.render_pair(scene, history, snap, query)
    images = dict(front=front, native_map=native_map, map=image)
    images.update(zip(('left','right','back'),views))
    for name, img in images.items(): img.save(folder/(name+'.png'))
    encoded = agent._pil_to_base64(image)
    wire = base64.b64decode(encoded, validate=True)
    (folder/'map-wire.jpg').write_bytes(wire)
    meta = dict(episode_id=eid, decision=i, native_step=agent._node_step, scene=sid, frame=fid, floor_level=floor,
                map_wire_sha256=hashlib.sha256(wire).hexdigest(),
                map_png_sha256=hashlib.sha256((folder/'map.png').read_bytes()).hexdigest(),
                instruction=agent.instruction, subtask=agent.instruction_obj.get_current_subtask_key(),
                action_ids=list(actions), action_to_node={c['action_id']:c['node'] for c in snap['candidates']},
                candidates=snap['candidates'], walked_xyz=walked, camera_to_world=snap['camera_to_world'],
                origin_xyz=history['origin_xyz'], scales=scales, images=[n+'.png' for n in images],
                door_evidence='No external detector; native semantic point clouds only.')
    (folder/'meta.json').write_text(json.dumps(meta,ensure_ascii=False,allow_nan=False,indent=2))
    agent._node_decision += 1
    return {'type':'image_url','image_url':{'detail':'high','url':'data:image/jpeg;base64,'+encoded}}, folder


def log_attempt(folder, attempt, response_id, text):
    with (folder/'attempts.jsonl').open('a') as f:
        f.write(json.dumps(dict(attempt=attempt,response_id=response_id,response=text),ensure_ascii=False)+'\n')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, epilog='Required graph_door modules: '+', '.join(MODULES))
    p.add_argument('command',choices=['install']); p.add_argument('upstream',type=Path)
    args = p.parse_args(); install(args.upstream)
