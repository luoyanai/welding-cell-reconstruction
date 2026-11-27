"""Prepare actual recovered points and construction wire geometry for the film."""
from pathlib import Path
import json,numpy as np,open3d as o
b=Path(__file__).resolve().parent;out=b/'cinematic';out.mkdir(exist_ok=True)
p=o.io.read_point_cloud(str(b/'assets/dense_metric.ply'));v=np.asarray(p.points);mask=(v[:,0]>-.20)&(v[:,0]<.21)&(abs(v[:,1])<.105)&(v[:,2]>.003)&(v[:,2]<.21);v=v[mask];rng=np.random.default_rng(72);v=v[rng.choice(len(v),min(len(v),7500),replace=False)];v=v[np.argsort(v[:,2])]
# Renderable octahedral dots, avoiding renderer-dependent point-size behavior.
u=np.array([[1,0,0],[-1,0,0],[0,1,0],[0,-1,0],[0,0,1],[0,0,-1]])*.0008;tri=np.array([[0,2,4],[2,1,4],[1,3,4],[3,0,4],[2,0,5],[1,2,5],[3,1,5],[0,3,5]])
pv=(v[:,None]+u).reshape(-1,3);pf=(np.arange(len(v))[:,None,None]*6+tri).reshape(-1,3)
# Draw the observed planar surfaces as a sparse construction grid.
cal=json.loads((b/'planning/seam.json').read_text());comp=json.loads((b/'assets/completion_report.json').read_text());floor=np.array(cal['floor_plane']);wall=np.array(cal['wall_plane']);rib=np.array(comp['rib_plane']);ends=[]
def grid(lo,hi,fn):
 for u in np.linspace(lo[0],hi[0],int((hi[0]-lo[0])/.014)+1):ends.append([fn(u,lo[1]),fn(u,hi[1])])
 for w in np.linspace(lo[1],hi[1],int((hi[1]-lo[1])/.014)+1):ends.append([fn(lo[0],w),fn(hi[0],w)])
grid([-.197,-.103],[.205,.102],lambda x,y:[x,y,-(floor[3]+floor[0]*x+floor[1]*y)/floor[2]+.0002])
for offset in [-.0003,.0103]:grid([-.1,.011],[.1,.207],lambda y,z:[-(wall[3]+wall[1]*y+wall[2]*z)/wall[0]+offset,y,z])
for offset in [-.0003,.0083]:grid([-.062,.012],[.135,.195],lambda x,z:[x,-(rib[3]+rib[0]*x+rib[2]*z)/rib[1]+offset,z])
ends=np.array(ends);wv=[];wf=[]
for a,c in ends:
 d=c-a;n=np.cross(d,[0,0,1])
 if np.linalg.norm(n)<1e-8:n=np.cross(d,[0,1,0])
 n=n/np.linalg.norm(n)*.00016;z=np.cross(d,n);z=z/np.linalg.norm(z)*.00016;k=len(wv);ring=np.array([n,z,-n,-z]);wv.extend(a+ring);wv.extend(c+ring)
 for j in range(4):l=(j+1)%4;wf.extend([[k+j,k+l,k+4+j],[k+l,k+4+l,k+4+j]])
np.savez_compressed(out/'construction_geometry.npz',points=pv.astype(np.float32),point_faces=pf.astype(np.int32),wire_points=np.array(wv,np.float32),wire_faces=np.array(wf,np.int32));print('Cinematic geometry',len(v),'points;',len(ends),'wire segments')
