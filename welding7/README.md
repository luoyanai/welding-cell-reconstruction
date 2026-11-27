# Welding workcell and cinematic replay

This directory combines a metric reconstructed workpiece with the supplied
IIMT5 arm and torch. Follow the top-level README to import external assets;
the checked-in reports and trajectory alone are insufficient to render.

| Step | Command from repository root |
| --- | --- |
| Prepare torch meshes, merged URDF and native material groups | `python welding7/robot/prepare_assets.py` |
| Import robot into Isaac Sim | `python welding7/robot/import_asset.py` |
| Restore original COLLADA colors | `python welding7/robot/restore_materials.py` |
| Plan IK and sampled collision checks | `python welding7/plan_welding_demo.py` |
| Record one physical replay | `./welding7/view_welding.sh --headless --cycles 1 --record` |
| Render and mix the cinematic film | `./welding7/render_cinematic.sh` |

Isaac-dependent commands use Isaac Sim 4.0 Python. Wrappers accept
`ISAAC_PYTHON=/path/to/isaac-sim/python.sh`, otherwise `python3` on PATH.
Rendering also needs Open3D, ImageIO, FFmpeg and Noto CJK fonts.
`view_cinematic.sh` plays the resulting movie with mpv.

`demo/trajectory.npz` contains time, six joint angles, TCP positions and
orientations, arc flags and virtual base position in metres, seconds and radians.
`demo/plan_report.json`, `demo/simulation_validation.json` and
`cinematic/render_report.json` are historical research reports. Replanning
overwrites local trajectory/report files. The source project is unaffected.

The geometric TCP is inferred from the STL nozzle plane plus 15 mm of wire;
`robot/tool_report.json` records the transform. It is not physical calibration.
The selected robot base pose is virtual. The completed scan supplies workpiece
collision geometry; the larger table is a procedural 100 mm pitch extension.

The 42-second film shows point-cloud, wireframe and photographic surfaces for
0–6 seconds, robot/table assembly for 6–13, an overview for 13–19, physical
joint-drive welding for 19–30, and retreat/closing views for 30–42 seconds.
The construction segment is an animation of reconstructed data and supplied
CAD, not live SfM computation or policy training.
`cinematic/sound_design.py` generates every soundtrack sample procedurally.
Arc, sparks and bead are visual effects without heat-flow or weld-quality
prediction.
