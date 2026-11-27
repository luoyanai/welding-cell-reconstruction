from pathlib import Path
import json
import numpy as np,cv2,pycolmap,open3d as o3d
from scipy.spatial import cKDTree
b=Path(__file__).resolve().parent;out=b/'planning';out.mkdir(exist_ok=True)
report=json.loads((b/'reconstruction/sfm_report.json').read_text())
r=pycolmap.Reconstruction(b/'reconstruction/sparse'/str(report.get('best_model',0)));ims={im.name:im for im in r.images.values()};xyz=np.array([p.xyz for p in r.points3D.values()]);colors=np.array([p.color for p in r.points3D.values()])/255
name='IMG_20261027_133728.jpg';im=ims[name];cam=r.cameras[im.camera_id];P=im.cam_from_world().matrix();q=xyz@P[:,:3].T+P[:,3];uv=cam.img_from_cam(q);xy=uv/np.array([cam.width,cam.height]);sel=(q[:,2]>0)&(xy[:,0]>0)&(xy[:,0]<1)&(xy[:,1]>0)&(xy[:,1]<1)&((xy[:,0]<.21)|(xy[:,0]>.87)|(xy[:,1]<.22)|(xy[:,1]>.86))
pc=o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz[sel]));plane,idx=pc.segment_plane(.008,3,3000);plane=np.array(plane);eye=-P[:,:3].T@P[:,3]
if plane[:3]@eye+plane[3]<0:plane=-plane
assert len(idx)>50,(len(idx),len(pc.points));print('TABLE',plane,'inliers',len(idx),'/',len(pc.points),flush=True)
def ray(name,pixel):
 im=ims[name];P=im.cam_from_world().matrix();cam=r.cameras[im.camera_id];uv=cam.cam_from_img(np.array(pixel));e=-P[:,:3].T@P[:,3];d=P[:,:3].T@np.r_[uv,1];return e-d*(plane[:3]@e+plane[3])/(plane[:3]@d)
views=[];pitches=[]
for suffix in ['133637','133728','133733']:
 name='IMG_20261027_'+suffix+'.jpg';image=cv2.imread(str(b/'photos'/name));h,w=image.shape[:2];factor=1200/max(h,w);small=cv2.resize(image,(round(w*factor),round(h*factor)));gray=cv2.cvtColor(small,cv2.COLOR_BGR2GRAY);n,lab,stats,cents=cv2.connectedComponentsWithStats((gray<65).astype(np.uint8));pts=[];pix=[]
 for i in range(1,n):
  x,y,ww,hh,area=stats[i];u,v=cents[i];uu=u/small.shape[1];vv=v/small.shape[0]
  if not (70<area<5000 and .30<ww/hh<3 and .48<area/(ww*hh)<.88 and x>3 and y>3 and x+ww<small.shape[1]-3 and y+hh<small.shape[0]-3):continue
  valid=(uu<.27 or vv>.77 or (uu>.88 and vv>.4)) if suffix=='133637' else ((uu<.21 or uu>.87 or vv<.22 or vv>.86) if suffix=='133728' else (uu<.25 or vv<.15 or vv>.84))
  if valid:pix.append([u,v]);pts.append(ray(name,np.array([u,v])/factor))
 pts=np.array(pts);dist,nearest=cKDTree(pts).query(pts,k=2);ds=dist[:,1];hist,edges=np.histogram(ds,bins=120,range=(float(ds.min())*.9,float(np.median(ds))*1.5));peak=np.mean(edges[np.argmax(hist):np.argmax(hist)+2]);valid=abs(ds-peak)<peak*.06;good=ds[valid];assert len(good)>=5,(suffix,len(good),ds);pitch=float(np.median(good));pitches.extend(good.tolist())
 for i in np.flatnonzero(valid):cv2.circle(small,tuple(np.array(pix[i],int)),4,(0,0,255),2);cv2.line(small,tuple(np.array(pix[i],int)),tuple(np.array(pix[nearest[i,1]],int)),(0,255,0),2)
 cv2.imwrite(str(out/('pitch_'+suffix+'.jpg')),small);views.append({'image':name,'pairs':len(good),'pitch_sfm':pitch,'scale':.1/pitch});print(views[-1],flush=True)
scale=.1/float(np.median(pitches));name='IMG_20261027_133728.jpg';cam=r.cameras[ims[name].camera_id];orig_size=np.array([cam.width,cam.height]);origin=ray(name,np.array([.51,.53])*orig_size);p1=ray(name,np.array([460/1200,100/900])*orig_size);p2=ray(name,np.array([615/1200,104/900])*orig_size);x=p2-p1;x-=plane[:3]*np.dot(x,plane[:3]);x/=np.linalg.norm(x);z=plane[:3];y=np.cross(z,x);R=np.stack([x,y,z]);T=np.eye(4);T[:3,:3]=R;T[:3,3]=-R@origin
np.save(b/'sfm_to_scene.npy',T);result={'source':'user measured 100 mm adjacent hole center spacing','hole_pitch_m':.1,'meters_per_sfm_unit':scale,'table_plane_sfm':plane.tolist(),'table_inlier_count':len(idx),'sfm_to_scene_unscaled':T.tolist(),'axis_convention':'Z table normal; X along table hole row; origin below central workpiece','view_scale_cv':float(np.std([v['scale'] for v in views])/scale),'views':views};assert result['view_scale_cv']<.05,result
(out/'calibration.json').write_text(json.dumps(result,indent=2));print('CALIBRATED',scale,result['view_scale_cv'])
