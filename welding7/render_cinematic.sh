#!/usr/bin/env bash
set -euo pipefail
scene_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export OMNI_KIT_ACCEPT_EULA=YES
cd "$scene_dir/.."
"${ISAAC_PYTHON:-python3}" "$scene_dir/prepare_cinematic.py"
"${ISAAC_PYTHON:-python3}" "$scene_dir/render_cinematic.py"
"${ISAAC_PYTHON:-python3}" "$scene_dir/cinematic/sound_design.py"
ffmpeg -y -v warning -i "$scene_dir/cinematic/cinematic_silent.mp4" -i "$scene_dir/cinematic/soundtrack.wav" -map 0:v:0 -map 1:a:0 -c:v copy -c:a aac -b:a 192k -af loudnorm=I=-20:TP=-2:LRA=9 -ar 48000 -movflags +faststart -shortest "$scene_dir/cinematic/welding_cinematic.mp4"
