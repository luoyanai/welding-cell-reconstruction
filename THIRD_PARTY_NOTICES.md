# Source provenance and third-party materials

This release contains Yan Luo's workpiece reconstruction and welding simulation
research scripts, plus compact reference trajectories and calibration reports.
No project-wide license was present in these source directories, and this
packaging does not assign a new one. Contact the author for reuse terms.

The original IIMT5 robot description and welding torch CAD were supplied by the
user. A redistribution license was not found in the supplied asset directories.
**Their URDF/COLLADA/STL files, derived robot meshes and USD assets are therefore
not included.** `external_assets_manifest.json` records filenames and SHA-256
hashes for the required original inputs; a hash is not a license grant.
`scripts/import_local_assets.py` copies assets the operator already possesses
into ignored local directories and preserves any provided licensing notices.

The original 30 smartphone photographs and photo-derived textured meshes are
also omitted. `workpiece-reconstruction/source_manifest.json` identifies the
original capture without distributing the images. Obtain permission from the
capture owner before using or distributing those photographs.

External dependencies are installed separately under their own terms:

- [COLMAP / PyCOLMAP](https://github.com/colmap/colmap),
  [Open3D](https://github.com/isl-org/Open3D), and
  [OpenCV](https://github.com/opencv/opencv) for reconstruction.
- [NumPy](https://numpy.org/), [SciPy](https://scipy.org/),
  [Trimesh](https://github.com/mikedh/trimesh),
  [MPlib](https://github.com/haosulab/MPlib), and
  [OpenUSD](https://github.com/PixarAnimationStudios/OpenUSD).
- [NVIDIA Isaac Sim](https://developer.nvidia.com/isaac/sim) and its
  RTX / PhysX / Omniverse components for simulation and rendering.
- Pillow, ImageIO, ImageIO-FFmpeg and FFmpeg for image/video output;
  Noto CJK fonts and mpv are optional display dependencies.

`welding7/cinematic/sound_design.py` synthesizes sound locally; it does not
redistribute recorded music or third-party audio.
