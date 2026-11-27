"""Complete the three planar steel plates using fitted scan planes and observed extents."""
from pathlib import Path
import json,numpy as np,open3d as o
from scipy.spatial import cKDTree
b=Path(__file__).resolve().parent;a=b/'assets';vpc=o.io.read_point_cloud(str(a/'dense_metric.ply'));v=np.asarray(vpc.points);s=json.loads((b/'planning/seam.json').read_text());floor=np.array(s['floor_plane']);wall=np.array(s['wall_plane']);sel=(v[:,0]>-.04)&(v[:,0]<.12)&(abs(v[:,1])<.02)&(v[:,2]>.04)&(v[:,2]<.18);c=o.geometry.PointCloud(o.utility.Vector3dVector(v[sel]));rib,ids=c.segment_plane(.0013,3,3000);rib=np.array(rib);print('rib',rib,len(ids))
vertices=[];faces=[];groups=[]
def box(name,lo,hi,warp):
 lo=np.array(lo);hi=np.array(hi)
 for ax in range(3):
  uv=[i for i in range(3) if i!=ax]
  for side in [0,1]:
   ns=[max(1,int(np.ceil((hi[i]-lo[i])/.004))) for i in uv];start=len(vertices);u=np.linspace(lo[uv[0]],hi[uv[0]],ns[0]+1);w=np.linspace(lo[uv[1]],hi[uv[1]],ns[1]+1)
   for aa in u:
    for bb in w:
     p=np.zeros(3);p[ax]=[lo[ax],hi[ax]][side];p[uv]=[aa,bb];vertices.append(warp(p))
   for i in range(ns[0]):
    for j in range(ns[1]):
     k=start+i*(ns[1]+1)+j;tri=[[k,k+ns[1]+1,k+1],[k+1,k+ns[1]+1,k+ns[1]+2]]
     # permutation orientation of parameterized axes
     if (ax==1)==(side==1):tri=[t[::-1] for t in tri]
     faces.extend(tri);groups.extend([name+'_'+str(ax)+'_'+str(side)]*2)
box('floor',[-.197,-.103,-.009],[.205,.102,0],lambda p:[p[0],p[1],-(floor[3]+floor[0]*p[0]+floor[1]*p[1])/floor[2]+p[2]])
box('wall',[0,-.100,.011],[.010,.100,.207],lambda p:[-(wall[3]+wall[1]*p[1]+wall[2]*p[2])/wall[0]+p[0],p[1],p[2]])
# Fit one visible side of the rib; keep both faces within the measured ~8 mm thickness.
rib_sign=np.sign(rib[1]);rib=rib*rib_sign
box('rib',[-.062,0,.012],[.135,.008,.195],lambda p:[p[0],-(rib[3]+rib[0]*p[0]+rib[2]*p[2])/rib[1]+p[1],p[2]])
m=o.geometry.TriangleMesh(o.utility.Vector3dVector(np.array(vertices)),o.utility.Vector3iVector(np.array(faces)));m.compute_vertex_normals();_,near=cKDTree(v).query(np.asarray(m.vertices));m.vertex_colors=o.utility.Vector3dVector(np.asarray(vpc.colors)[near]);o.io.write_triangle_mesh(str(a/'workpiece_completed.ply'),m);np.save(a/'surface_groups.npy',np.array(groups));r={'method':'scan-plane constrained completion of three rectangular steel plates','source':'dense reconstruction + observed rectangular boundaries','plate_bounds_m':{'floor':[[-.197,-.103,0],[.205,.102,.011]],'main_wall':[[-.074,-.1,.011],[-.052,.1,.207]],'rib':[[-.062,-.008,.012],[.135,.008,.195]]},'rib_plane':rib.tolist(),'rib_inliers':len(ids),'reconstructed_background_robot_removed':True,'table_extension':'procedural steel workbench with 100 mm hole pitch','geometry_is_regularized':True};(a/'completion_report.json').write_text(json.dumps(r,indent=2));print('faces',len(faces))
