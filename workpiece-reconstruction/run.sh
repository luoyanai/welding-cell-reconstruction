#!/usr/bin/env bash
# Reproduce the welding7 workpiece from the original 30 phone photos.
set -euo pipefail
cd "$(dirname "$0")"

if ! compgen -G "photos/*.jpg" > /dev/null && ! compgen -G "photos/*.JPG" > /dev/null; then
  echo "把 30 张原图放到 photos/ 里再运行。文件名和 source_manifest.json 里的一致。" >&2
  exit 1
fi

python3 - << 'PY'
import hashlib, json, sys
from pathlib import Path
root = Path("photos")
manifest = json.loads(Path("source_manifest.json").read_text())
bad = []
for item in manifest:
    path = root / item["name"]
    if not path.exists():
        bad.append(item["name"] + " missing")
        continue
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != item["sha256"]:
        bad.append(item["name"] + " sha256 differs")
if bad:
    print("照片和这台机器上的原图不一致：", file=sys.stderr)
    print("\n".join(bad), file=sys.stderr)
    if not __import__("os").environ.get("ALLOW_PHOTO_MISMATCH"):
        raise SystemExit(1)
print("photos", len(manifest), "match source_manifest.json")
PY

mkdir -p reconstruction/images
for photo in photos/*.jpg photos/*.JPG; do
  [ -e "$photo" ] || continue
  ln -sfn "$(readlink -f "$photo")" "reconstruction/images/$(basename "$photo")"
done

python3 reconstruct_sfm.py
python3 reconstruct_dense.py
python3 finish_geometry_sfm.py
python3 calibrate_scene.py
python3 apply_metric.py
python3 extract_seam.py
python3 regularize_workpiece.py
python3 texture_scene.py
python3 export_textured_usd.py
echo "工件在 assets/scene_metric.usdc 和 assets/workpiece_completed.ply"
