"""Native Isaac workcell presentation; reconstructed part plus a procedural bench extension."""
import numpy as np
from pxr import UsdGeom,UsdShade,UsdLux,Sdf,Gf,Vt

def look_at(eye,target):
 eye=np.array(eye,float);z=eye-np.array(target);z/=np.linalg.norm(z);x=np.cross([0,0,1],z);x/=np.linalg.norm(x);y=np.cross(z,x);p=np.eye(4);p[:3,:3]=np.stack([x,y,z],axis=1);p[:3,3]=eye;return p

def setup(stage,base):
 def mat(name,color,metal=.0,rough=.4):
  m=UsdShade.Material.Define(stage,'/Looks/'+name);s=UsdShade.Shader.Define(stage,m.GetPath().AppendChild('Surface'));s.CreateIdAttr('UsdPreviewSurface');s.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color));s.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(metal);s.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(rough);m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(),'surface');return m
 steel=mat('BenchSteel',(.24,.27,.3),.75,.38);dark=mat('BenchFrame',(.035,.045,.055),.5);floor=mat('RoomFloor',(.12,.145,.17),0,.8)
 def cube(name,p,size,m):
  c=UsdGeom.Cube.Define(stage,'/World/Bench/'+name);c.CreateSizeAttr(1);x=UsdGeom.Xformable(c);x.AddTranslateOp().Set(Gf.Vec3d(*map(float,p)));x.AddScaleOp().Set(Gf.Vec3f(*size));UsdShade.MaterialBindingAPI(c).Bind(m)
 cube('Floor',[0,0,-.86],[12,12,.08],floor)
 cube('ApronFront',[0,-.69,-.09],[1.6,.025,.16],dark);cube('ApronBack',[0,.69,-.09],[1.6,.025,.16],dark)
 cube('ApronLeft',[-.79,0,-.09],[.025,1.4,.16],dark);cube('ApronRight',[.79,0,-.09],[.025,1.4,.16],dark)
 for i,x in enumerate([-.65,.65]):
  for j,y in enumerate([-.55,.55]):cube('Leg'+str(i)+str(j),[x,y,-.45],[.065,.065,.8],dark)
 cube('RobotMount',[base[0],base[1],.006],[.18,.18,.024],steel)
 # Actual perforated triangle mesh, 100 mm hole pitch. This extends the captured table.
 vertices=[];faces=[];theta=np.arange(32)*2*np.pi/32;unit=np.stack([np.cos(theta),np.sin(theta)],axis=1)
 for x in np.arange(-.75,.8,.1):
  for y in np.arange(-.65,.7,.1):
   outer=unit*.05/np.max(abs(unit),axis=1)[:,None];inner=unit*.013
   n=len(vertices)
   for points,z in [(outer,0.),(inner,0.),(inner,-.04)]:vertices.extend(np.c_[points+[x,y],np.full(32,z)].tolist())
   for k in range(32):
    l=(k+1)%32
    faces.extend([[n+k,n+l,n+32+k],[n+l,n+32+l,n+32+k],[n+32+k,n+32+l,n+64+k],[n+32+l,n+64+l,n+64+k]])
 mesh=UsdGeom.Mesh.Define(stage,'/World/Bench/PerforatedTop');mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.array(vertices,np.float32)));mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces),3,np.int32)));mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.array(faces,np.int32).ravel()));mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateDoubleSidedAttr(True);UsdShade.MaterialBindingAPI(mesh).Bind(steel)
 for name,eye,target,intensity,size in [('Key',[-.7,-.5,1.7],[-.2,0,0],1000,1.2),('Fill',[.5,.2,1.2],[0,0,.2],700,.8)]:
  light=UsdLux.RectLight.Define(stage,'/World/'+name);light.CreateIntensityAttr(intensity);light.CreateWidthAttr(size);light.CreateHeightAttr(size);UsdGeom.Xformable(light).MakeMatrixXform().Set(Gf.Matrix4d(look_at(eye,target).T.tolist()))
