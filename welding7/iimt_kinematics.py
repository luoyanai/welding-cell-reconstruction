"""Kinematics from the supplied URDF, using metres and radians."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares

def transform(xyz=(0,0,0),rpy=(0,0,0)):
 T=np.eye(4);T[:3,:3]=Rotation.from_euler('xyz',rpy).as_matrix();T[:3,3]=xyz;return T
class IIMT5:
 def __init__(self,path=None):
  path=path or Path(__file__).resolve().parent/'robot/iimt5_torch_resolved.urdf';self.xml=ET.parse(path).getroot();self.joints=[]
  for j in self.xml.findall('joint'):
   if j.get('type') != 'revolute': continue
   o=j.find('origin');l=j.find('limit');self.joints.append({'name':j.get('name'),'parent':j.find('parent').get('link'),'child':j.find('child').get('link'),'origin':transform(np.fromstring(o.get('xyz'),sep=' '),np.fromstring(o.get('rpy'),sep=' ')),'axis':np.fromstring(j.find('axis').get('xyz'),sep=' '),'lower':float(l.get('lower')),'upper':float(l.get('upper')),'velocity':float(l.get('velocity'))})
  self.lower=np.array([j['lower'] for j in self.joints]);self.upper=np.array([j['upper'] for j in self.joints]);self.velocity=np.array([j['velocity'] for j in self.joints]);self.names=[j['name'] for j in self.joints]
 def frames(self,q):
  out={'base_link':np.eye(4)}
  for j,angle in zip(self.joints,q):
   R=np.eye(4);R[:3,:3]=Rotation.from_rotvec(j['axis']*angle).as_matrix();out[j['child']]=out[j['parent']]@j['origin']@R
  return out
 def fk(self,q,tcp=None):return self.frames(q)['wrist_3_link']@(np.eye(4) if tcp is None else tcp)
 def ik(self,target,seed,tcp=None):
  def error(q):
   f=self.fk(q,tcp);return np.r_[(f[:3,3]-target[:3,3])*5,Rotation.from_matrix(target[:3,:3].T@f[:3,:3]).as_rotvec()]
  result=least_squares(error,np.clip(seed,self.lower+1e-7,self.upper-1e-7),bounds=(self.lower,self.upper),xtol=1e-11,ftol=1e-11,gtol=1e-11,max_nfev=250)
  f=self.fk(result.x,tcp);ep=np.linalg.norm(f[:3,3]-target[:3,3]);er=Rotation.from_matrix(target[:3,:3].T@f[:3,:3]).magnitude();return result.x,float(ep),float(er)
