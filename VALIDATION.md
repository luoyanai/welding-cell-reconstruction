# Release validation

Checks performed on the release copy on 2026-11-27:

- All 20 Python modules parse successfully; all JSON metadata files decode.
- All four shell entry points pass `bash -n`.
- The local import tool's dry run validates the original 18 required CAD inputs
  and all 30 source photographs against their SHA-256 manifests. It also checks
  the completed workpiece outputs without copying private assets into this
  release. Including two local package notices, 55 files would be copied and
  three already-identical calibration files are skipped.
- The updated robot preparation script ran in an isolated temporary directory,
  reading the operator's original CAD. It rebuilt six robot DOFs and 23 native
  material components. The geometric TCP matches the historical tool report to
  numerical precision.
- Forward kinematics of all **287** included trajectory knots using that
  rebuilt robot gives maximum TCP position error **3.87e-13 m** relative to the
  stored targets. This verifies packaging and geometric consistency, not
  physical tracking or collision clearance. See
  [the report](validation/asset_preparation.json).
- The calibration reader now selects the original sparse model recorded as
  `best_model` in `reconstruction/sfm_report.json`, matching the model selected
  for undistortion. Reports without that field retain the historical model-0
  fallback. Texturing correctly reads the canonical `undistorted/sparse/0`
  export of the selected model.

The release does not include a fresh SfM / dense reconstruction, collision
planning run, Isaac Sim rollout or cinematic rendering. Existing SfM, planning,
simulation and rendering reports remain historical research evidence. Original
source directories were not modified. No photographs, robot CAD or generated
robot meshes were copied into the public release.
