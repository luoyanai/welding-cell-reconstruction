from pathlib import Path
import json,numpy as np,open3d as o
b=Path(__file__).resolve().parent;p=o.io.read_point_cloud(str(b/'assets/dense_metric.ply'));v=np.asarray(p.points)
def fit(mask):
 c=o.geometry.PointCloud(o.utility.Vector3dVector(v[mask]));plane,idx=c.segment_plane(.0012,3,2000);return np.array(plane),np.asarray(c.points)[idx]
floor,fp=fit((v[:,0]<-.11)&(v[:,0]>-.19)&(abs(v[:,1])<.08)&(v[:,2]>.004)&(v[:,2]<.02))
wall,wp=fit((v[:,0]<-.06)&(v[:,0]>-.09)&(abs(v[:,1])<.09)&(v[:,2]>.025)&(v[:,2]<.18))
# Plane intersections at trimmed ends, exterior face of the long upright plate.
ends=[]
for y in [-.082,.082]:
 x,z=np.linalg.solve(np.stack([floor[[0,2]],wall[[0,2]]]),-np.array([floor[3]+floor[1]*y,wall[3]+wall[1]*y]));ends.append([x,y,z])
up=floor[:3]*np.sign(floor[2]);away=wall[:3]*(-np.sign(wall[0]));direction=np.array(ends[1])-ends[0]
boxes=[{'name':'table','center':[0,0,-.04],'size':[1.6,1.4,.08],'yaw':0},{'name':'base_plate','center':[.005,0,.0045],'size':[.415,.205,.009],'yaw':0},{'name':'main_wall','center':[float(np.mean(wp[:,0]))+.004,0,.106],'size':[.008,.205,.2],'yaw':0},{'name':'rib','center':[.035,.002,.092],'size':[.215,.008,.166],'yaw':0}]
r={'seam':'Exterior base fillet of main upright plate','endpoints_m':ends,'floor_plane':floor.tolist(),'wall_plane':wall.tolist(),'up':up.tolist(),'outward':away.tolist(),'boxes':boxes,'source':'planes fitted to dense multi-view reconstruction; trimmed to visible plate length','plane_inliers':[len(fp),len(wp)]};(b/'planning/seam.json').write_text(json.dumps(r,indent=2));print(json.dumps(r,indent=2))
