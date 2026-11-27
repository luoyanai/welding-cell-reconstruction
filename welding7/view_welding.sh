#!/usr/bin/env bash
set -euo pipefail
scene_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export OMNI_KIT_ACCEPT_EULA=YES
cd "$scene_dir/.."
exec "${ISAAC_PYTHON:-python3}" "$scene_dir/run_welding_demo.py" "$@"
