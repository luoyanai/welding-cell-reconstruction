"""Put the dense cloud into the metric scene frame used by the plate fit.

metric = meters_per_sfm_unit * (point @ R.T + t)

R and t are the unscaled frame in sfm_to_scene.npy. This is the inverse of the
projection in texture_scene.py, and it reproduces welding7/assets/dense_metric.ply
with zero error on the cloud from this machine.
"""
from pathlib import Path
import json
import numpy as np
import open3d as o3d

b = Path(__file__).resolve().parent
scale = json.loads((b / "planning" / "calibration.json").read_text())["meters_per_sfm_unit"]
transform = np.load(b / "sfm_to_scene.npy")
rotation, translation = transform[:3, :3], transform[:3, 3]


def to_metric(points):
    return scale * (np.asarray(points) @ rotation.T + translation)


assets = b / "assets"
assets.mkdir(exist_ok=True)
cloud = o3d.io.read_point_cloud(str(b / "reconstruction" / "dense.ply"))
cloud.points = o3d.utility.Vector3dVector(to_metric(cloud.points))
o3d.io.write_point_cloud(str(assets / "dense_metric.ply"), cloud)

mesh_path = assets / "scene_sfm_mesh.ply"
if mesh_path.exists():
    mesh = o3d.io.read_triangle_mesh(str(mesh_path))
    mesh.vertices = o3d.utility.Vector3dVector(to_metric(mesh.vertices))
    mesh.compute_vertex_normals()
    o3d.io.write_triangle_mesh(str(assets / "scene_metric_mesh.ply"), mesh)

print("METRIC", scale, "points", len(cloud.points), flush=True)
