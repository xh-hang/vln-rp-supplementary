# Supplementary materials

Two top-level sections:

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
├── README.md
└── MANIFEST.sha256
```

## node_map

`node_map/` contains the GPT-5 33-episode native vs node-map CSVs, testable node-map core (5 offline tests pass), and five illustrative key-point replay pages. See `node_map/README.md`.

## mp3d2gazebo

`mp3d2gazebo/` contains the stable MP3D → Gazebo Classic pilot conversion for scene `8194nk5LbLH`: design/pilot/parity reports, conversion tools, the runnable Gazebo model and world, Gazebo-coordinate episodes, G1–G7 machine-readable reports and key screenshots. See `mp3d2gazebo/README.md`.

## Notes

Full per-decision navigation traces (about 1 GB per batch) are not stored here. The MP3D input GLB is not included; the converted model is provided for direct Gazebo use. R2R-CE, Habitat-Sim, HSGM code, MP3D assets and model outputs retain their original licenses.
