#!/usr/bin/env python3
"""Generate model.config, model.sdf, model:// world and config.yaml.

Usage: gen_model.py <scan> <out_root>
"""
import json, os, sys, datetime

MODEL_TMPL = '''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="mp3d_{scan}">
    <static>true</static>
    <link name="scene">
      <!-- GLB/MP3D geometry is Z-up in metres: no rotation needed -->
      <pose>0 0 0 0 0 0</pose>
      <visual name="visual">
        <geometry>
          <mesh>
            <uri>model://mp3d_{scan}/meshes/visual.obj</uri>
            <scale>1 1 1</scale>
          </mesh>
        </geometry>
      </visual>
      <collision name="collision">
        <geometry>
          <mesh>
            <uri>model://mp3d_{scan}/meshes/collision.stl</uri>
            <scale>1 1 1</scale>
          </mesh>
        </geometry>
      </collision>
    </link>
  </model>
</sdf>
'''

CONFIG_TMPL = '''<?xml version="1.0"?>
<model>
  <name>mp3d_{scan}</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <author><name>mp3d2gazebo pipeline</name></author>
  <description>Matterport3D scan {scan} converted to Gazebo</description>
</model>
'''

WORLD_TMPL = '''<?xml version="1.0"?>
<sdf version="1.6">
  <world name="default">
    <include>
      <uri>model://mp3d_{scan}</uri>
    </include>
    <scene>
      <ambient>1 1 1 1</ambient>
      <background>0 0 0 1</background>
      <shadows>false</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0 0 0 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>0.3 0.2 -1</direction>
    </light>
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
  </world>
</sdf>
'''

def main():
    scan, out_root = sys.argv[1], sys.argv[2]
    model_dir = os.path.join(out_root, 'models', f'mp3d_{scan}')
    world_dir = os.path.join(out_root, 'worlds')
    os.makedirs(os.path.join(model_dir, 'meshes'), exist_ok=True)
    os.makedirs(world_dir, exist_ok=True)
    open(os.path.join(model_dir, 'model.sdf'), 'w').write(MODEL_TMPL.format(scan=scan))
    open(os.path.join(model_dir, 'model.config'), 'w').write(CONFIG_TMPL.format(scan=scan))
    world = os.path.join(world_dir, f'mp3d_{scan}.world')
    open(world, 'w').write(WORLD_TMPL.format(scan=scan))
    cfg = {
        'scan': scan,
        'input_glb': f'/home/hang/workspace/hsgm_repro/data/scene_datasets/mp3d/{scan}/{scan}.glb',
        'input_frame': 'Z-up, metres (verified empirically)',
        'sdf_pose_rotation': 0.0,
        'collision_faces_target': 100000,
        'world_ambient': [1, 1, 1, 1],
        'world_directional_diffuse': [0, 0, 0, 1],
        'world_shadows': False,
        'note': 'Parity with Habitat: textures are baked, so ambient=1.0 and no directional light; background black to match Habitat holes. Textures decoded from Basis are flipped vertically (see decode_basis_batch.js).',
        'host_os': 'Ubuntu 22.04.5 LTS',
        'generated_at': datetime.datetime.now().isoformat(timespec='seconds'),
        'tool_versions': {
            'python': sys.version.split()[0],
            'open3d': '0.19.0',
            'node': os.popen('node --version').read().strip(),
            'transcoder': 'three.js r187 basis_transcoder.wasm',
            'gazebo': os.popen('gazebo --version 2>/dev/null | head -1').read().strip(),
            'gcc': os.popen('g++ --version 2>/dev/null | head -1').read().strip(),
            'cmake_used_only_for_tools': '3.22.1 (extracted local, not required at runtime)',
        },
    }
    open(os.path.join(out_root, 'config.yaml'), 'w').write(
        json.dumps(cfg, indent=2) + '\n')
    # note: JSON is valid YAML; keeps stdlib-only
    print(json.dumps({'model_dir': model_dir, 'world': world}))

if __name__ == '__main__':
    main()
