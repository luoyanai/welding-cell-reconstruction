# Photo-to-metric workpiece reconstruction

This is the complete reconstruction pipeline for the three-plate steel
workpiece used in `../welding7/`. The original 30 phone photographs are not
redistributed. Their names and hashes are in `source_manifest.json`. Import
local originals with `../scripts/import_local_assets.py --photos ...` or place
matching files in `photos/`.

## Run

Use Python 3.10 with `requirements.txt`, a CUDA-enabled build of PyCOLMAP 4.2.1,
and OpenUSD bindings for the final export:

```bash
python -m pip install -r requirements.txt
./run.sh
```

The entry point verifies image SHA-256 hashes, then runs:

1. `reconstruct_sfm.py`: CPU SIFT, SIMPLE_RADIAL cameras, maximum side 2,000
   pixels, up to 8,192 features/image, exhaustive matching and incremental
   mapping; undistorted images have maximum side 1,600 pixels.
2. `reconstruct_dense.py`: CUDA PatchMatch, geometric stereo fusion and Poisson
   meshing at depth 10. A CPU-only PyCOLMAP build stops with an error.
3. `finish_geometry_sfm.py`: remove fragments below 150 faces and transfer
   dense-point colors to the mesh.
4. `calibrate_scene.py`: infer scale from hole observations in three named
   capture images; the measured table-hole spacing is **100 mm**.
5. `apply_metric.py`: transform dense points into the metric scene frame.
6. `extract_seam.py` and `regularize_workpiece.py`: fit base, upright and rib
   planes, then complete three rectangular plates using observed bounds.
7. `texture_scene.py` and `export_textured_usd.py`: project photographs onto
   surfaces and export textured USD.

Outputs include `assets/workpiece_completed.ply`, `assets/photographic_atlas.jpg`,
`assets/texturing.npz`, `assets/scene_metric.usdc`, `planning/calibration.json`,
`planning/seam.json` and `sfm_to_scene.npy`. Without OpenUSD the mesh, atlas and
texturing arrays from earlier steps remain available. Transfer completed output
from the repository root:

```bash
python scripts/import_local_assets.py --workpiece-output workpiece-reconstruction --overwrite
```

## Capture-specific assumptions

Hole-detection image names, thresholds, plate bounds and pitch are specific to
this capture. `ALLOW_PHOTO_MISMATCH=1 ./run.sh` intentionally bypasses the hash
gate, but does not adapt calibration and completion to arbitrary new scenes.
Different captures require revising those assumptions and revalidating outputs.

The historical `reference_sfm_report.json` records 26/30 registered images,
3,067 sparse points and 1.215 px mean reprojection error. The associated scale
was 0.07955371883162213 m per SfM unit. Incremental reconstruction and Open3D
plane segmentation do not fix every random seed; software versions, threading,
image recompression and pose differences can change a new result.

Photo textures include captured illumination, not measured relightable PBR
materials. Scan gaps are completed using fitted planes and observed boundaries.
The simulator's larger table is procedural, not a reconstructed full workcell.

The [original Chinese workflow notes](README.zh-CN.md) are also retained.
