"""Bake multi-view photographs onto the recovered mesh, checking visibility by ray casting."""
from pathlib import Path
import json
import numpy as np
import open3d as o3d
import pycolmap
from PIL import Image
b=Path(__file__).resolve().parent;a=b/'assets';root=b/'reconstruction/undistorted'
mesh=o3d.io.read_triangle_mesh(str(a/'workpiece_completed.ply'));mesh.compute_vertex_normals();mesh.compute_triangle_normals()
v=np.asarray(mesh.vertices);f=np.asarray(mesh.triangles);T=np.load(b/'sfm_to_scene.npy');scale=json.loads((b/'planning/calibration.json').read_text())['meters_per_sfm_unit'];world=(v/scale-T[:3,3])@T[:3,:3]
centers=world[f].mean(axis=1);normals=np.asarray(mesh.triangle_normals)@T[:3,:3]
raw=o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(world),o3d.utility.Vector3iVector(f))
scene=o3d.t.geometry.RaycastingScene(nthreads=8);scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(raw))
r=pycolmap.Reconstruction(root/'sparse/0');ims=sorted(r.images.values(),key=lambda im:im.name)
best=np.full(len(f),-np.inf);chosen=np.full(len(f),-1,dtype=np.int32);uv_best=np.zeros((len(f),3,2))
cols=6;tile_w=1024;tile_h=768;rows=5;atlas=Image.new('RGB',(cols*tile_w,rows*tile_h));
for idx,im in enumerate(ims):
 cam=r.cameras[im.camera_id];P=im.cam_from_world().matrix();eye=-P[:,:3].T@P[:,3]
 q=world@P[:,:3].T+P[:,3];uv=cam.img_from_cam(q);uvw=uv[f]
 valid=(q[f,2].min(axis=1)>0)&np.isfinite(uvw).all(axis=(1,2))&(uvw[:,:,0].min(axis=1)>2)&(uvw[:,:,0].max(axis=1)<cam.width-3)&(uvw[:,:,1].min(axis=1)>2)&(uvw[:,:,1].max(axis=1)<cam.height-3)
 dirs=centers-eye;distance=np.linalg.norm(dirs,axis=1);dirs/=distance[:,None]
 rays=np.concatenate([np.broadcast_to(eye,dirs.shape),dirs],axis=1).astype(np.float32)
 hit=scene.cast_rays(o3d.core.Tensor(rays))['t_hit'].numpy()
 visible=np.abs(hit-distance)<0.025
 facing=np.maximum(0,np.einsum('ij,ij->i',normals,-dirs))
 score=facing**2/np.maximum(distance**2,1e-8);valid &= visible & (facing>.10)
 # Prefer a consistent photograph per planar face to avoid a patchwork of exposures.
 score_sum={}
 groups=np.load(a/'surface_groups.npy')
 for group in np.unique(groups):
  group_mask=(groups==group);visible_group=group_mask&valid
  coverage=visible_group.sum()/max(1,group_mask.sum());score_sum[group]=float(np.median(score[visible_group]))*coverage**12 if visible_group.any() else 0
 score=np.array([score_sum[g] for g in groups]);take=valid&(score>best);best[take]=score[take];chosen[take]=idx
 # OpenUSD texture coordinates use a bottom-left origin.
 tex=uvw.copy();tex[:,:,0]=(idx%cols+tex[:,:,0]/cam.width)/cols;tex[:,:,1]=1-(idx//cols+tex[:,:,1]/cam.height)/rows
 uv_best[take]=tex[take]
 photo=Image.open(root/'images'/im.name).convert('RGB').resize((tile_w,tile_h),Image.Resampling.LANCZOS);atlas.paste(photo,((idx%cols)*tile_w,(idx//cols)*tile_h))
 print(im.name,'visible',int(valid.sum()),'covered',int((chosen>=0).sum()),flush=True)
atlas.save(a/'photographic_atlas.jpg',quality=96,subsampling=0)
np.savez_compressed(a/'texturing.npz',vertices=v,triangles=f,normals=np.asarray(mesh.vertex_normals),colors=np.asarray(mesh.vertex_colors),uv=uv_best,chosen=chosen)
report={'method':'visibility-tested per-face photograph projection','source_views':len(ims),'textured_faces':int((chosen>=0).sum()),'total_faces':len(f),'texture_size':[cols*tile_w,rows*tile_h],'lighting':'baked into photographs; not relightable PBR','geometry_changed':True,'metric_scale_known':True}
(a/'texturing_report.json').write_text(json.dumps(report,indent=2));print(report)
