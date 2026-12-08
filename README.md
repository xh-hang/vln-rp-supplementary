# Supplementary materials

Three top-level sections:

```
.
├── node_map/       # GPT-5 33-episode native/node-map comparison, source and replays
│   ├── results/
│   ├── code/
│   └── replays/
├── mp3d2gazebo/    # MP3D → Gazebo Classic conversion method, model and pilot reports
│   ├── docs/
│   ├── tools/
│   └── out/
├── gazebo_nav/     # Gazebo VLN-CE baseline: code, tests, sample data, vln47 result
│   ├── docs/
│   ├── navcore/
│   ├── ros2_ws/
│   ├── scripts/
│   ├── tests/
│   └── sample/
├── README.md
└── MANIFEST.sha256
```

## node_map

`node_map/` contains the GPT-5 33-episode native vs node-map CSVs, testable node-map core (5 offline tests pass), and five illustrative key-point replay pages. See `node_map/README.md`.

## mp3d2gazebo

`mp3d2gazebo/` contains the stable MP3D → Gazebo Classic pilot conversion for scene `8194nk5LbLH`: design/pilot/parity reports, conversion tools, the runnable Gazebo model and world, Gazebo-coordinate episodes, G1–G7 machine-readable reports and key screenshots. See `mp3d2gazebo/README.md`.

## gazebo_nav

`gazebo_nav/` contains the `baseline-accum-native-stop-v1` navigation baseline (code commit `788b106`, documentation commit `9da14e0`): accumulated graph + node-graph JSON + native STOP, ROS2/Nav2 source, unit tests, sample graph/map, and the vln47 ep1148 result (success_stop, 0.634 m, 15 decisions, 329 s). See `gazebo_nav/README.md`.

## Notes

Full per-decision navigation traces (about 1 GB per batch) are not stored here. The MP3D input GLB is not included; the converted model is provided for direct Gazebo use. R2R-CE, Habitat-Sim, HSGM code, MP3D assets and model outputs retain their original licenses.
