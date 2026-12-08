#!/usr/bin/env bash
set -euo pipefail
ts=${1:?usage: sync_from_rental.sh <timestamp>}
src="ajifang@183.220.246.35:workspace/matterport3D2world/out/experiments/global_node_deepseek_${ts}/"
dst="out/experiments/global_node_deepseek_${ts}/"
mkdir -p "$dst"
rsync -az --partial -e "ssh -p 15288" "$src" "$dst"
