#!/usr/bin/env bash
set -euo pipefail
ssh -o BatchMode=yes -o ConnectTimeout=8 -p 15288 ajifang@183.220.246.35 "$@"
