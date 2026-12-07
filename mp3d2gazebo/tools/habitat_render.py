#!/usr/bin/env python3
"""Render a single RGB frame from a Habitat MP3D GLB at an episode start pose.

Used as ground truth for comparing Gazebo rendering. Habitat coordinates are
Y-up; start_rotation is xyzw.

Usage: habitat_render.py <glb> <x> <y> <z> <qx> <qy> <qz> <qw> <out.png>
"""
import sys, json
import numpy as np
import habitat_sim

def main():
    glb = sys.argv[1]
    x, y, z, qx, qy, qz, qw = map(float, sys.argv[2:9])
    out = sys.argv[9]
    cfg = habitat_sim.SimulatorConfiguration()
    cfg.scene_id = glb
    cfg.gpu_device_id = 0
    agent_cfg = habitat_sim.AgentConfiguration()
    spec = habitat_sim.CameraSensorSpec()
    spec.uuid = 'rgb'
    spec.resolution = [480, 640]
    spec.hfov = 90.0
    spec.sensor_type = habitat_sim.SensorType.COLOR
    spec.position = [0.0, 1.25, 0.0]  # eye height above agent origin
    agent_cfg.sensor_specifications = [spec]
    sim = habitat_sim.Simulator(habitat_sim.Configuration(cfg, [agent_cfg]))
    state = sim.agents[0].get_state()
    state.position = np.array([x, y, z], dtype=np.float32)
    state.rotation = np.array([qx, qy, qz, qw], dtype=np.float32)
    sim.agents[0].set_state(state)
    obs = sim.get_sensor_observations()
    rgb = obs['rgb'][:, :, :3]
    from PIL import Image
    Image.fromarray(rgb).save(out)
    print(json.dumps({'ok': True, 'mean': float(rgb.mean()), 'std': float(rgb.std()), 'out': out}))
    sim.close()

if __name__ == '__main__':
    main()
