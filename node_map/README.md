# Node map supplementary

R2R-CE `val_unseen` first 33 episodes, GPT-5. Native HSGM and node map share the same candidates, A*, waypoint numbering and STOP; only the decision input changes.

## Results

| 33-episode list | Native HSGM | Node map |
|---|---:|---:|
| Valid episodes | 32 | 31 |
| Success | 10 | 9 |
| SR (33) | 30.3% | 27.3% |
| OSR (33) | 42.4% (14/33) | 30.3% (10/33) |
| Mean SPL | 0.236 | 0.168 |
| Mean final distance | 7.63 m | 7.26 m |

- Node map: 31 valid (448, 896 unscored), 9 successes.
- Native: 32 valid (949 execution error), 10 successes.
- On the 30 episodes with valid terminals in both arms: node map 9, native 10.
- Node map did not improve success; OSR and SPL are lower than native.

## Directory

```
node_map/
├── results/        # GPT-5 33-episode native/node-map CSVs
├── code/           # testable node-map core + 5 passing offline tests
└── replays/        # five illustrative node-map key-point pages
```

## Code and tests

See `code/README.md`.

```bash
cd node_map/code
PYTHONPATH=. /home/hang/workspace/hsgm_repro/env/bin/python -B -m unittest test_scene_node_store test_dual_bev -v
```

## Replays

Open `replays/index.html`. Five illustrative node-map cases, each with three key points, a world-aligned 16 m local map, a small global overview, and the native local BEV. They are mechanism examples, not the 33-episode statistics: 984 and 1267 are in the 33-episode list; 839, 1485 and 1819 are additional archive examples.

## Data notes

- `results/batch-33.csv`: manifest order, `index`, `episode_id`, scene.
- `results/native-gpt5-33.csv`: native GPT-5 per-episode outcome.
- `results/node-map-gpt5-33.csv`: node-map GPT-5 per-episode outcome.
- `results/summary.md`: the 33-episode table and notes.
- Full per-decision traces (about 1 GB per batch) are not stored here; the CSVs are archived terminal metrics.
