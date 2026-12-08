#!/usr/bin/env bash
set -euo pipefail
rsync -az --exclude 'out/' --exclude '.tools/' --exclude '.venv/' \
  --exclude '.git/' --exclude '.superpowers/' --exclude '__pycache__/' \
  --exclude 'ros2_ws/build/' --exclude 'ros2_ws/install/' --exclude 'ros2_ws/log/' \
  -e "ssh -p 15288" ./ ajifang@183.220.246.35:workspace/matterport3D2world/
