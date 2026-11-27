"""Plan a simulated welding pass with the supplied IIMT5 and a synthetic calibrated torch."""
from pathlib import Path
import json
import numpy as np
from scipy.spatial.transform import Rotation
import mplib
from mplib.collision_detection import fcl
from iimt_kinematics import IIMT5
b=Path(__file__).resolve().parent;o=b/'demo';o.mkdir(exist_ok=True);cal=json.loads((b/'planning/calibration.json').read_text());scale=cal['meters_per_sfm_unit'];geometry=json.loads((b/'planning/seam.json').read_text());tool=np.array(json.loads((b/'robot/tool_report.json').read_text())['flange_to_tcp']);kin=IIMT5();rng=np.random.default_rng(13)
a,c=np.array(geometry['endpoints_m']);tangent=(c-a)/np.linalg.norm(c-a);up=np.array(geometry['up']);inward=np.array(geometry['outward']);inward-=up*np.dot(up,inward);inward/=np.linalg.norm(inward);away=up*np.cos(np.deg2rad(30))+inward*np.sin(np.deg2rad(30));z=-away;x=tangent-z*np.dot(z,tangent);x/=np.linalg.norm(x);y=np.cross(z,x);rotation=np.stack([x,y,z],axis=1)
start=a+away*.006;end=c+away*.006;speed=.015;weld_duration=np.linalg.norm(end-start)/speed
boxes=[geometry['boxes'][0]];table_z=0.
workpiece_mesh=fcl.load_mesh_as_BVH(str(b/'assets/workpiece_completed.ply'),np.ones(3))
phases=[('approach',start+up*.12,start,3.,False),('weld',start,end,weld_duration,True),('retreat',end,end+up*.12,3.,False),('return',end+up*.12,start+up*.12,4.,False)]
positions=[];times=[];arc=[];names=[];offset=0
for name,p0,p1,duration,on in phases:
 count=max(25,int(np.linalg.norm(p1-p0)/.002)+1)
 for u in np.linspace(0,1,count,endpoint=False):
  s=u if on else (10*u**3-15*u**4+6*u**5);positions.append(p0+(p1-p0)*s);times.append(offset+u*duration);arc.append(on);names.append(name)
 offset+=duration
positions.append(start+up*.12);times.append(offset);arc.append(False);names.append('return');positions=np.array(positions);times=np.array(times)
for base_xy in [[-.5,0],[-.48,-.25],[-.4,-.4],[-.6,0],[-.45,.3]]:
 base=np.array([*base_xy,table_z+.018]);objects=[]
 for box in boxes:
  T=np.eye(4);T[:3,:3]=Rotation.from_euler('z',box['yaw']).as_matrix();T[:3,3]=np.array(box['center'])-base
  objects.append(fcl.FCLObject(box['name'],mplib.Pose(T),[fcl.CollisionObject(fcl.Box(*box['size']))],[mplib.Pose()]))
 mesh_pose=np.eye(4);mesh_pose[:3,3]=-base
 objects.append(fcl.FCLObject('reconstructed_workpiece',mplib.Pose(mesh_pose),[fcl.CollisionObject(workpiece_mesh)],[mplib.Pose()]))
 planner=mplib.Planner(urdf=str(b/'robot/iimt5_torch_planner.urdf'),srdf=str(b/'robot/iimt5_torch.srdf'),move_group='welding_tcp',objects=objects)
 target=np.eye(4);target[:3,:3]=rotation;target[:3,3]=positions[0]-base
 seeds=[np.array([.2,-1.2,1.4,-1.1,1.0,.3]),np.array([-1.,-1.6,1.6,-1.6,-1.5,0])]+[rng.uniform(np.maximum(kin.lower,-3),np.minimum(kin.upper,3)) for _ in range(30)]
 found=False
 for si,seed in enumerate(seeds):
  q,ep,er=kin.ik(target,seed,tool)
  if ep>.0001 or er>.001:continue
  collisions=planner.check_for_self_collision(q)+planner.check_for_env_collision(q)
  if collisions:
   if si<3: print('initial collision',base_xy,si,[(v.link_name1,v.link_name2) for v in collisions],flush=True)
   continue
  print('Testing branch',base_xy,si,flush=True);qs=[];errors=[];valid=True
  for i,p in enumerate(positions):
   target[:3,3]=p-base;qnew,ep,er=kin.ik(target,q,tool)
   if ep>.0001 or er>.001 or (len(qs)>0 and np.max(np.abs(qnew-q))>.20):valid=False;break
   collisions=planner.check_for_self_collision(qnew)+planner.check_for_env_collision(qnew)
   if collisions:
    print('collision',i,[(v.link_name1,v.link_name2) for v in collisions],flush=True);valid=False;break
   qs.append(qnew);errors.append([ep,er]);q=qnew
  if valid:found=True;break
 if found:break
else:raise RuntimeError('No collision-free demo branch found')
qs=np.array(qs);dq=np.diff(qs,axis=0)/np.diff(times)[:,None];assert np.all(np.max(np.abs(dq),axis=0)<kin.velocity)
# Also check joint-space midpoints between consecutive samples.
for q in (qs[:-1]+qs[1:])/2:assert not planner.check_for_self_collision(q) and not planner.check_for_env_collision(q)
np.savez(o/'trajectory.npz',q=qs,time=times,tcp=positions,rotation=rotation,arc=np.array(arc),base_position=base)
report={'seam':'main wall exterior base fillet','mode':'simulation demonstration; not real robot program','base_position_m':base.tolist(),'base_registration':'chosen virtual placement; not measured extrinsics','meters_per_sfm_unit':scale,'nominal_welding_speed_m_s':speed,'standoff_m':.006,'torch_tilt_from_vertical_degrees':30,'tcp_model':'supplied STL torch; geometry-defined wire-tip TCP','welding_length_m':float(np.linalg.norm(end-start)),'cycle_duration_s':offset,'sample_count':len(qs),'collision_samples_checked':2*len(qs)-1,'collision_geometry':'URDF robot + supplied torch + completed scan triangle mesh + table box','max_ik_position_error_m':float(np.max(np.array(errors)[:,0])),'max_ik_rotation_error_rad':float(np.max(np.array(errors)[:,1])),'max_joint_speed_rad_s':np.max(np.abs(dq),axis=0).tolist(),'boxes':boxes,'tracking_training':False}
(o/'plan_report.json').write_text(json.dumps(report,indent=2));print('PLAN_READY',json.dumps({k:v for k,v in report.items() if k!='boxes'}),flush=True)
