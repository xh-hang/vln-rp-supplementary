# Gazebo navigation baseline

Baseline for the MP3D → Gazebo / VLN-CE navigation port used in Section 4.3.2.

- Tag: `baseline-accum-native-stop-v1`
- Code commit: `788b106`
- Result document commit: `9da14e0`
- Result: **vln47, ep1148, success_stop**, final distance **0.634 m**, strict success **true**, path **10.46 m**, **15 decisions**, **329 s**.

## Scheme

- Map: the online **accumulated node graph** (`AccumGraph`, 4.3.1). Nodes and edges are added only from the explored area; candidates are forward local nodes in the accumulated graph.
- Decision input: three first-person RGB views (front with candidate annotations; left/right raw with view labels) + a JSON node graph (`map_graph` / `waypoints` / `objects_nearby` / `subtasks` / `anchor_graph` / `structural_graph`). The default is **no BEV image**; set `decision_views=hsgm` to restore the BEV version.
- Stop: **native model STOP**. The model's `-1` is executed directly; there is no external stop gate or veto.
- Subtasks: instruction clauses (not model-generated); intermediate `-1` is accepted directly.
- Semantics: YOLOE (`stool` vocabulary, `imgsz=1280`, `conf=0.25`; front/side online detection).
- Execution: Nav2 static map + scan costmap, local inflation 0.25/0.40, global 0.25/0.60; navigation stall watchdog (15 s without displacement -> cancel, clear costmaps, back up), lethal recovery, goal clamp.
- No evaluation goal hint is used in this baseline.

## Contents

```
gazebo_nav/
├── navcore/        # planner, accumulated graph, waypoints, geometry, metrics
├── scripts/        # Stage-A runner, semantic server, viewer, map builders
├── ros2_ws/        # ROS2 package, launch, Nav2 config, maps, URDF, world
├── tests/          # unit tests and fixtures
├── sample/         # global_nodes.json, occupancy map, config
└── docs/
    ├── design.md
    └── repro-results.md
```

## Reproduction

Prerequisites: ROS2, Gazebo Classic 11, Nav2, Python environment with `rclpy`, `cv2`, `PIL`, `numpy`, `scipy`, and the DeepSeek/OpenAI-compatible client.

```bash
cd gazebo_nav
python3 scripts/run_stage_a.py \
  --episode-id 1148 --run-id vln47 \
  --out-dir out/experiments/global_node_deepseek_stage0 \
  --max-decisions 40 --timeout 1200
```

The fixture graph and map are in `sample/`. Full run traces and the converted MP3D model are not included; the model is in `../mp3d2gazebo/`.

## Scope and next steps

This is a planar-probe baseline. The next steps are the GO2 appearance model and more scenes. The current success is one instruction (ep1148), not a multi-scene success rate.
