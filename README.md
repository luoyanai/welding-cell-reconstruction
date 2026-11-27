# Reconstructing a welding cell for robot simulation

Research code for the project on [Yan Luo's website](https://luoyanai.github.io/#projects).
The workflow reconstructs a photographed steel workpiece at metric scale,
combines it with a supplied IIMT5 robot and torch, plans seam-following motion,
and plays the trajectory with Isaac Sim / PhysX joint drives.

The workpiece is completed from scan-fitted planes and observed boundaries.
The surrounding welding table is a procedural extension with **100 mm hole
pitch**. The robot mounting pose is selected for reachability, not measured
extrinsic calibration. The cinematic construction sequence animates recovered
geometry and supplied CAD; it is not a recording of the SfM solver.

## Repository layout

| Directory | Contents |
| --- | --- |
| `workpiece-reconstruction/` | Complete photo-to-textured-USD pipeline, photo hash manifest and historical SfM summary |
| `welding7/` | Robot kinematics, trajectory planning, workcell assembly, physical replay and cinematic renderer |
| `welding7/robot/` | Preparation/import/material-restoration scripts and TCP report; CAD is external |
| `welding7/demo/` | A 287-knot reference trajectory and historical planning / simulation reports |
| `scripts/import_local_assets.py` | Local import of owned CAD, photos and reconstructed workpiece outputs |

Robot CAD, raw photos, photo-derived meshes/textures, derived robot USD, videos,
Gaussian-splat outputs and environment installations are excluded. Reproducing
the same scene requires the original authorized inputs. No private assets are
downloaded. See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Environment

The original work used Python 3.10. For kinematics and asset preparation:

```bash
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-planning.txt
```

Reconstruction additionally uses `workpiece-reconstruction/requirements.txt`
and a CUDA build of PyCOLMAP 4.2.1; the dense script rejects CPU-only builds.
OpenUSD's `pxr` bindings are needed for final export. Simulation requires
**Isaac Sim 4.0** with the packages in `requirements-simulation.txt` installed
in its compatible Python environment. FFmpeg assembles movies; Noto CJK fonts
are used for the technical demo overlay (`fonts-noto-cjk` on Ubuntu/Debian).
Install these tools separately.

## 1. Import and prepare the robot

Obtain `iimt_ros2_description/` and `welding/` from the asset owner. The importer
checks recorded hashes before copying. Imported CAD stays in ignored `urdf/`.

```bash
python scripts/import_local_assets.py --cad-root /path/to/original/urdf --dry-run
python scripts/import_local_assets.py --cad-root /path/to/original/urdf
python welding7/robot/prepare_assets.py
```

This builds the merged URDF, torch mesh intermediates, native COLLADA material
groups and geometric TCP. Alternatively set `URDF_ASSET_ROOT` to the existing
authorized directory to prepare directly without copying. Then use Isaac Sim
Python for these commands:

```bash
python welding7/robot/import_asset.py
python welding7/robot/restore_materials.py
```

Generated robot assets remain ignored. Other projects can set
`WELDING_CELL_ROOT` to this repository's absolute `welding7/` path.

## 2. Reconstruct the photographed workpiece

Use the 30 original JPEGs listed in the source manifest:

```bash
python scripts/import_local_assets.py --photos /path/to/original/photos --dry-run
python scripts/import_local_assets.py --photos /path/to/original/photos
cd workpiece-reconstruction
python -m pip install -r requirements.txt
./run.sh
cd ..
python scripts/import_local_assets.py \
  --workpiece-output workpiece-reconstruction --overwrite
```

The last step copies reconstructed assets and calibration into the simulator
layout. An existing local checkout with complete `assets/` and `planning/`
directories can instead be passed as `--workpiece-output /path/to/existing/welding7`.
See [the reconstruction workflow](workpiece-reconstruction/README.md).

The original capture registered 26 of 30 images with 3,067 sparse points and
mean reprojection error of 1.215 pixels. These are historical reference values,
not a reconstruction newly performed for this release.

## 3. Plan and run

Replan after changing geometry or calibration:

```bash
python welding7/plan_welding_demo.py
export ISAAC_PYTHON=/path/to/isaac-sim/python.sh
./welding7/view_welding.sh --headless --cycles 1 --record
```

Omit `--headless` for the interactive demo; `--cycles 0` repeats until closed.
The reference path follows an approximately 164 mm seam at 15 mm/s with
approach, welding, withdrawal and return phases. The TCP is inferred from the
supplied STL nozzle plane plus 15 mm of simulated wire and requires physical
calibration for real-robot use. The demo uses joint drives, not a learned
policy. Beads, arc and sparks are visual effects, without a weld-quality model.

## 4. Render the cinematic sequence

```bash
./welding7/render_cinematic.sh
```

The wrapper prepares the construction animation, renders 42 seconds,
synthesizes a local soundtrack and mixes it with FFmpeg. It uses
`ISAAC_PYTHON` from the preceding step. Output is
`welding7/cinematic/welding_cinematic.mp4`; `view_cinematic.sh` plays it with
mpv. See [the simulation workflow](welding7/README.md).

## Validation

[VALIDATION.md](VALIDATION.md) lists checks run on the packaged copy.
Historical reports are retained alongside their inputs, not presented as new
simulation runs. Sampled collision checks do not prove continuous clearance.
Gaussian Splatting training is not included because its original entry point
was outside these sources; the simulator uses the reconstructed textured mesh.
