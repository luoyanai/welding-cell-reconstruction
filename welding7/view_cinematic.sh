#!/usr/bin/env bash
set -euo pipefail
scene_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec mpv --title='IIMT5 Welding Film' --keep-open=yes --loop-file=inf --osd-level=0 --no-osc --volume=35 --autofit=2560x1440 "$scene_dir/cinematic/welding_cinematic.mp4"
