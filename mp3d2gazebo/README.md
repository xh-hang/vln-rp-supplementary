# MP3D → Gazebo scene conversion

Stable pilot conversion for the Habitat MP3D scene `8194nk5LbLH` to a Gazebo Classic model/world. The pipeline converts the Habitat GLB, decodes Basis textures to PNG, builds a 100k-face collision mesh, converts episodes to Gazebo coordinates, and runs automatic gates G1–G7.

## Quick start

```bash
export GAZEBO_MODEL_PATH="$PWD/mp3d2gazebo/out/models"
export GAZEBO_MODEL_DATABASE_URI=""
gazebo mp3d2gazebo/out/worlds/mp3d_8194nk5LbLH.world
```

## Contents

```
mp3d2gazebo/
├── docs/
│   ├── design-2026-12-02.md
│   ├── pilot-report-2026-12-04.md
│   └── parity-diagnosis-2026-12-04.md
├── tools/                 # conversion scripts
└── out/
    ├── config.yaml
    ├── summary.csv
    ├── models/mp3d_8194nk5LbLH/
    ├── worlds/mp3d_8194nk5LbLH.world
    ├── episodes/8194nk5LbLH.jsonl
    ├── reports/8194nk5LbLH.*.json
    └── screenshots/       # key parity/GUI frames
```

## Pilot results (8194nk5LbLH)

| Gate | Result | Measurement |
|---|---|---|
| G1 integrity | pass | 34/34 textures; ASCII names; `gz sdf -k` model and world pass |
| G2 mesh | pass | collision 99,999 faces; bbox 20.12 × 13.68 × 5.49 m |
| G3 alignment | pass | 39/39 start rays hit; mean offset −0.092 m, p95 |offset| 0.111 m |
| G4 collision fidelity | pass | 100k samples: p50 0.0006 m, p95 0.0042 m, p99 0.0083 m |
| G5 load/performance | pass | load 1.1 s; 640×480@5 Hz + 360×8@10 Hz lidar; 30 s RTF mean 0.964 |
| G6 physics | pass | 20/20 blocks settle at ground+0.1 m |
| G7 rendering | pass | 5 poses non-blank, textured; Habitat side-by-side saved |

Key conventions: GLB is Z-up in metres, SDF pose rotation is 0; Habitat→mesh mapping is `(x_g, y_g, z_g) = (x_h, −z_h, y_h)`; `start_rotation` is xyzw with pure yaw; Basis textures are decoded to PNG and V-flipped.

## Three-pose visual parity

![Three-pose Habitat / Gazebo / absolute RGB difference](out/screenshots/three-pose-parity.png)

Rows: ep220 (lobby, MAE 4.4), ep289 (kitchen, 3.3), ep919 (open kitchen, 4.7). Columns: Habitat, Gazebo, absolute RGB difference (turbo colormap, p99-normalized). Dark holes in the Gazebo column are missing scan geometry; the difference panel makes them visible rather than hiding them.

## Model contents

The runtime model is about 122 MB: `model.config`, `model.sdf`, `meshes/visual.obj` (49 MB), `visual.mtl`, 34 `tex_*.png` textures, and `collision.stl` (5 MB). Intermediate `.basis` and `visual_singlesided.obj` are omitted. The input Habitat GLB is not included; conversion details are in `docs/design-2026-12-02.md`.

## Reports

- `docs/pilot-report-2026-12-04.md`: full pilot report and G1–G7 results.
- `docs/parity-diagnosis-2026-12-04.md`: Gazebo/Habitat parity diagnosis.
- `out/reports/*.json`: static, dynamic, G7, navigation/parity machine-readable reports.
- `out/summary.csv`: one-row pilot summary.
