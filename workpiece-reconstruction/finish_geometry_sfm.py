"""Clean and colour the recovered mesh in original SfM coordinates; no metric assumptions."""
from pathlib import Path
import json
import numpy as np,open3d as o3d
from scipy.spatial import cKDTree
b=Path(__file__).resolve().parent;r=b/'reconstruction';a=b/'assets';a.mkdir(exist_ok=True)
assert (r/'poisson.done').exists()
cloud=o3d.io.read_point_cloud(str(r/'dense.ply'));mesh=o3d.io.read_triangle_mesh(str(r/'mesh_raw.ply'));initial=len(mesh.triangles)
clusters,counts,_=mesh.cluster_connected_triangles();mesh.remove_triangles_by_mask(np.asarray(counts)[np.asarray(clusters)]<150);mesh.remove_unreferenced_vertices()
if len(mesh.triangles)>400000:mesh=mesh.simplify_quadric_decimation(400000)
xyz=np.asarray(cloud.points);rgb=np.asarray(cloud.colors);_,near=cKDTree(xyz).query(np.asarray(mesh.vertices),workers=8);mesh.vertex_colors=o3d.utility.Vector3dVector(rgb[near]);mesh.compute_vertex_normals();o3d.io.write_triangle_mesh(str(a/'scene_sfm_mesh.ply'),mesh)
report={'coordinates':'original COLMAP SfM, not metric','dense_points':len(cloud.points),'initial_faces':initial,'cleaned_faces':len(mesh.triangles),'vertices':len(mesh.vertices),'mesh_sfm_bounds':[mesh.get_min_bound().tolist(),mesh.get_max_bound().tolist()]};(a/'geometry_sfm_report.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
