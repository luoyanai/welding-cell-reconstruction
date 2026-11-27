"""Physical joint-drive welding demonstration. Supplied torch; geometry-derived TCP; no learned policy or weld-pool physics."""
from pathlib import Path
import argparse,json,time
import numpy as np
from scipy.spatial.transform import Rotation
parser=argparse.ArgumentParser();parser.add_argument('--headless',action='store_true');parser.add_argument('--cycles',type=int,default=0);parser.add_argument('--record',action='store_true');parser.add_argument('--preview',action='store_true');args=parser.parse_args();args.headless=True
import isaacsim
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'width':1920,'height':1080,'window_width':2200,'window_height':1400})
import omni.usd,omni.ui as ui
from pxr import Usd,UsdGeom,UsdShade,UsdPhysics,PhysxSchema,Sdf,Gf,Vt,UsdLux
from omni.isaac.core import World
from omni.isaac.core.articulations import Articulation
from omni.isaac.core.utils.stage import add_reference_to_stage
from omni.isaac.core.utils.types import ArticulationAction
from omni.isaac.core.utils.semantics import add_update_semantics
from omni.isaac.sensor import Camera
from omni.kit.viewport.utility import get_active_viewport
from PIL import Image,ImageFont
font=ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",20)
from iimt_kinematics import IIMT5
b=Path(__file__).resolve().parent;o=b/'demo';plan=json.loads((o/'plan_report.json').read_text());data=np.load(o/'trajectory.npz');scale=plan['meters_per_sfm_unit'];duration=float(data['time'][-1]);dt=1/120;fps=12 if args.preview else 30;render_every=120//fps;world=World(stage_units_in_meters=1,physics_dt=dt,rendering_dt=dt*render_every);stage=omni.usd.get_context().get_stage()
scan=add_reference_to_stage(str(b/'assets/scene_metric.usdc'),'/World/Scan')
for prim in Usd.PrimRange(scan):
 if prim.IsA(UsdGeom.Mesh):UsdPhysics.CollisionAPI.Apply(prim)
add_reference_to_stage(str(b/'robot/iimt5_torch.usd'),'/World/IIMT5')
robot_xf=UsdGeom.Xformable(stage.GetPrimAtPath('/World/IIMT5'));robot_xf.ClearXformOpOrder();robot_xf.AddTranslateOp().Set(Gf.Vec3d(*map(float,data['base_position'])))
robot=world.scene.add(Articulation('/World/IIMT5',name='iimt5'))
# Remove malformed UVs from the derived, untextured CAD visual prims.
for prim in stage.Traverse():
 if not str(prim.GetPath()).startswith('/World/IIMT5') or not prim.IsA(UsdGeom.Mesh):continue
 mesh=UsdGeom.Mesh(prim);n=len(mesh.GetFaceVertexIndicesAttr().Get() or [])
 for var in UsdGeom.PrimvarsAPI(prim).GetPrimvars():
  if var.GetPrimvarName().startswith('st') and var.GetInterpolation()=='faceVarying':
   values=var.ComputeFlattened()
   if values is not None and len(values)!=n:var.GetAttr().Block()
def material(name,color,emission=None):
 mat=UsdShade.Material.Define(stage,'/Looks/'+name);sh=UsdShade.Shader.Define(stage,mat.GetPath().AppendChild('Shader'));sh.CreateIdAttr('UsdPreviewSurface');sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color));sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.35);sh.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(.15)
 if emission:sh.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emission))
 mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface');return mat
black=material('Graphite',(.035,.045,.055));gold=material('SafetyYellow',(.8,.47,.025));arc_mat=material('Arc',(.3,.6,1),(10,16,28));bead_mat=material('Bead',(.55,.27,.08),(.35,.08,.015))
for prim in stage.Traverse():
 if str(prim.GetPath()).startswith('/World/IIMT5') and prim.IsA(UsdGeom.Mesh):add_update_semantics(prim,'dynamic')
# Static proxy collisions are invisible; the photo mesh remains the visible reconstruction.
for box in plan['boxes']:
 cube=UsdGeom.Cube.Define(stage,'/World/Collision/'+box['name']);cube.CreateSizeAttr(1);xf=UsdGeom.Xformable(cube);xf.AddTranslateOp().Set(Gf.Vec3d(*box['center']));xf.AddRotateZOp().Set(float(np.rad2deg(box['yaw'])));xf.AddScaleOp().Set(Gf.Vec3f(*box['size']));UsdPhysics.CollisionAPI.Apply(cube.GetPrim());cube.CreateVisibilityAttr('invisible')
UsdLux.DomeLight.Define(stage,'/World/Light').CreateIntensityAttr(260)
from workcell_visuals import setup,look_at
setup(stage,data['base_position'])
arc=UsdGeom.Sphere.Define(stage,'/World/WeldArc');arc.CreateRadiusAttr(.0035);arc_xf=UsdGeom.Xformable(arc).AddTranslateOp();UsdShade.MaterialBindingAPI(arc).Bind(arc_mat);add_update_semantics(arc.GetPrim(),'dynamic');arc.CreateVisibilityAttr('invisible')
arc_light=UsdLux.SphereLight.Define(stage,'/World/ArcLight');arc_light.CreateRadiusAttr(.008);arc_light.CreateColorAttr(Gf.Vec3f(.55,.7,1.));arc_light.CreateIntensityAttr(0);arc_light_position=UsdGeom.Xformable(arc_light).AddTranslateOp()
bead=UsdGeom.Cylinder.Define(stage,'/World/WeldBead');bead.CreateRadiusAttr(.0015);bead.CreateHeightAttr(.001);bead_xf=UsdGeom.Xformable(bead);bead_position=bead_xf.AddTranslateOp();bead_rotation=bead_xf.AddOrientOp();UsdShade.MaterialBindingAPI(bead).Bind(bead_mat);add_update_semantics(bead.GetPrim(),'dynamic');bead.CreateVisibilityAttr('invisible')
# Smooth STL cylinder shading while keeping sharp CAD edges and all collision geometry.
for prim in stage.Traverse():
 if '/IIMT5/torch_' not in str(prim.GetPath()) or '/visuals' not in str(prim.GetPath()) or not prim.IsA(UsdGeom.Mesh):continue
 mesh=UsdGeom.Mesh(prim);counts=np.array(mesh.GetFaceVertexCountsAttr().Get())
 if not np.all(counts==3):continue
 vertices=np.array(mesh.GetPointsAttr().Get());faces=np.array(mesh.GetFaceVertexIndicesAttr().Get(),np.int32).reshape(-1,3);weighted=np.cross(vertices[faces[:,1]]-vertices[faces[:,0]],vertices[faces[:,2]]-vertices[faces[:,0]]);flat=weighted/np.maximum(np.linalg.norm(weighted,axis=1)[:,None],1e-12);smooth=np.zeros_like(vertices)
 for column in range(3):np.add.at(smooth,faces[:,column],weighted)
 smooth/=np.maximum(np.linalg.norm(smooth,axis=1)[:,None],1e-12);corner=smooth[faces];dot=np.sum(corner*flat[:,None],axis=2);normals=np.where((dot>np.cos(np.deg2rad(35)))[:,:,None],corner,flat[:,None]);mesh.GetNormalsAttr().Set(Vt.Vec3fArray.FromNumpy(normals.reshape(-1,3).astype(np.float32)));mesh.SetNormalsInterpolation('faceVarying')
bead_shader=UsdShade.Shader(stage.GetPrimAtPath('/Looks/Bead/Shader'));bead_shader.GetInput('diffuseColor').Set(Gf.Vec3f(.26,.29,.33));bead_shader.GetInput('metallic').Set(.75);bead_shader.GetInput('roughness').Set(.38);bead_shader.GetInput('emissiveColor').Set(Gf.Vec3f(0))
hot_mat=material('MoltenTrailingSpot',(.8,.18,.02),(3.,.45,.04));hot_spot=UsdGeom.Sphere.Define(stage,'/World/HotTrailingSpot');hot_spot.CreateRadiusAttr(.0020);hot_position=UsdGeom.Xformable(hot_spot).AddTranslateOp();UsdShade.MaterialBindingAPI(hot_spot).Bind(hot_mat)
# Single-camera film. Assembly is a visual explanation, not a reconstruction solver recording.
from scipy.interpolate import PchipInterpolator
import carb
import imageio.v2 as imageio
out=b/'cinematic';out.mkdir(exist_ok=True);width,height=(1280,720) if args.preview else (1920,1080);film_duration=42.;motion_start=16.
settings=carb.settings.get_settings()
for key,value in {'/rtx/post/aa/op':4,'/rtx/ambientOcclusion/enabled':True,'/rtx/ambientOcclusion/rayLength':12.,'/rtx/ambientOcclusion/minSamples':4,'/rtx/ambientOcclusion/maxSamples':16,'/rtx/post/lensFlares/enabled':True,'/rtx/post/lensFlares/flareScale':.12}.items():settings.set(key,value)
# Large charcoal studio floor eliminates the empty default horizon.
floor_prim=stage.GetPrimAtPath('/World/Bench/Floor');floor_xf=UsdGeom.Xformable(floor_prim)
for op in floor_xf.GetOrderedXformOps():
 if op.GetOpType()==UsdGeom.XformOp.TypeScale:op.Set(Gf.Vec3f(200,200,.08))
floor_shader=UsdShade.Shader(stage.GetPrimAtPath('/Looks/RoomFloor/Surface'));floor_shader.GetInput('diffuseColor').Set(Gf.Vec3f(.025,.03,.04));floor_shader.GetInput('roughness').Set(.45)
for name,intensity,color in [('Key',1800,(1.,.88,.72)),('Fill',1100,(.58,.74,1.))]:
 light=UsdLux.RectLight(stage.GetPrimAtPath('/World/'+name));light.GetIntensityAttr().Set(intensity);light.CreateColorAttr(Gf.Vec3f(*color))
for name,eye,target,intensity,color,size in [('Rim',[.3,.65,1.2],[-.2,0,.3],2200,(.45,.65,1.),.65),('Strip',[-.9,.3,.8],[-.25,0,.3],1400,(1.,.8,.54),.75),('Front',[-.45,-.8,.55],[-.1,0,.10],2000,(1.,.94,.86),.8)]:
 light=UsdLux.RectLight.Define(stage,'/World/'+name);light.CreateIntensityAttr(intensity);light.CreateColorAttr(Gf.Vec3f(*color));light.CreateWidthAttr(size);light.CreateHeightAttr(.18);UsdGeom.Xformable(light).MakeMatrixXform().Set(Gf.Matrix4d(look_at(eye,target).T.tolist()))
# Separate visual build animation from the static collision mesh.
stage.RemovePrim('/World/Scan')
scan=add_reference_to_stage(str(b/'assets/scene_metric.usdc'),'/World/FilmWorkpiece');scan_offset=UsdGeom.Xformable(scan).AddTranslateOp(opSuffix='reveal');scan_offset.Set(Gf.Vec3d(0,0,-20))
# Relight the photographed steel, retaining the real recovered surface colors.
surface=UsdShade.Shader(stage.GetPrimAtPath('/World/FilmWorkpiece/PhotoMaterial/Surface'));tex=UsdShade.Shader(stage.GetPrimAtPath('/World/FilmWorkpiece/PhotoMaterial/Texture'))
surface.GetInput('emissiveColor').DisconnectSource();surface.GetInput('emissiveColor').Set(Gf.Vec3f(0));surface.GetInput('diffuseColor').ConnectToSource(tex.ConnectableAPI(),'rgb');surface.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(.38);surface.GetInput('roughness').Set(.47)
emit=UsdShade.Shader.Define(stage,'/World/FilmWorkpiece/PhotoMaterial/LowEmission');emit.CreateIdAttr('UsdUVTexture');emit.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(b/'assets/photographic_atlas.jpg')));emit.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB');emit.CreateInput('scale',Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(.16,.16,.16,1));emit.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(UsdShade.Shader(stage.GetPrimAtPath('/World/FilmWorkpiece/PhotoMaterial/UV')).ConnectableAPI(),'result');emit.CreateOutput('rgb',Sdf.ValueTypeNames.Float3);surface.GetInput('emissiveColor').ConnectToSource(emit.ConnectableAPI(),'rgb')
# Cyan construction points and wire mesh use geometry from the actual recovered object.
ge=np.load(out/'construction_geometry.npz');cyan=material('ConstructionCyan',(.02,.32,.44),(.02,1.4,2.2))
def mesh_asset(name,points,faces,mat):
 m=UsdGeom.Mesh.Define(stage,'/World/Construction/'+name);m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points));m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces),3,np.int32)));m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.ravel()));m.CreateSubdivisionSchemeAttr('none');m.CreateDoubleSidedAttr(True);UsdShade.MaterialBindingAPI(m).Bind(mat);return m
points=mesh_asset('RecoveredPoints',ge['points'],ge['point_faces'],cyan);wire=mesh_asset('SurfaceEdges',ge['wire_points'],ge['wire_faces'],cyan);points_offset=UsdGeom.Xformable(points).AddTranslateOp();wire_offset=UsdGeom.Xformable(wire).AddTranslateOp()
scan_meshes=[]
for prim in Usd.PrimRange(scan):
 if prim.IsA(UsdGeom.Mesh):
  m=UsdGeom.Mesh(prim);faces=np.array(m.GetFaceVertexIndicesAttr().Get(),np.int32).reshape(-1,3);verts=np.array(m.GetPointsAttr().Get());order=np.argsort(verts[faces].mean(1)[:,2]);uv=UsdGeom.PrimvarsAPI(m).GetPrimvar('st');uvs=np.array(uv.Get(),np.float32).reshape(-1,3,2)[order] if uv else None;scan_meshes.append((m,faces[order],uv,uvs))
bench_prims=[p for p in stage.Traverse() if str(p.GetPath()).startswith('/World/Bench/') and p.IsA(UsdGeom.Mesh) or (str(p.GetPath()).startswith('/World/Bench/') and p.IsA(UsdGeom.Cube) and p!=floor_prim)]
bench_moves=[]
for prim in bench_prims:
 xf=UsdGeom.Xformable(prim);ops=[o for o in xf.GetOrderedXformOps() if o.GetOpType()==UsdGeom.XformOp.TypeTranslate];op=ops[0] if ops else xf.AddTranslateOp(opSuffix='assembly');original=np.array(op.Get() if ops else [0.,0,0]);bench_moves.append((prim,op,original))
robot_visuals=[]
for i,name in enumerate(['base_link','shoulder_link','upper_arm_link','forearm_link','wrist_1_link','wrist_2_link','wrist_3_link','torch_adapter','torch_body','torch_wire']):
 prim=stage.GetPrimAtPath('/World/IIMT5/'+name+'/visuals')
 if prim:robot_visuals.append((i,prim,UsdGeom.Xformable(prim).AddTranslateOp(opSuffix='assembly')))
def visible(prim,on):UsdGeom.Imageable(prim).GetVisibilityAttr().Set('inherited' if on else 'invisible')
def ease(t):t=np.clip(t,0,1);return t*t*t*(t*(t*6-15)+10)
# A moving scan line reinforces the point-cloud-to-surface transition.
line=UsdGeom.Cube.Define(stage,'/World/Construction/ScanLine');line.CreateSizeAttr(1);line_xf=UsdGeom.Xformable(line);line_pos=line_xf.AddTranslateOp();line_xf.AddScaleOp().Set(Gf.Vec3f(.44,.001,.001));UsdShade.MaterialBindingAPI(line).Bind(cyan)
cam_sensor=Camera('/World/FilmCamera',name='film_camera',resolution=(width,height),frequency=fps);world.scene.add(cam_sensor)
world.reset();robot.set_world_pose(position=data['base_position'],orientation=np.array([1.,0,0,0]));robot.set_default_state(position=data['base_position'],orientation=np.array([1.,0,0,0]));cam_sensor.initialize();cam=UsdGeom.Camera(stage.GetPrimAtPath(cam_sensor.prim_path));cam_matrix=UsdGeom.Xformable(cam).MakeMatrixXform();cam.GetHorizontalApertureAttr().Set(36.);cam.GetVerticalApertureAttr().Set(36.*height/width);cam.GetClippingRangeAttr().Set(Gf.Vec2f(.005,1000));cam.GetFStopAttr().Set(0.)
controller=robot.get_articulation_controller();controller.set_gains(kps=np.full(6,30000.),kds=np.full(6,600.));robot.set_joint_positions(data['q'][0]);robot.set_joint_velocities(np.zeros(6));robot.apply_action(ArticulationAction(joint_positions=data['q'][0]))
key_t=[0,6,9,14,16,19,23,29,32,37,42]
key_eye=[[-.42,-.55,.35],[-.34,-.48,.32],[-1.05,-1.20,.90],[-1.10,-1.20,.85],[-1.05,-1.20,.80],[-.28,-.36,.23],[-.26,-.34,.20],[-.22,-.25,.14],[-.36,-.45,.26],[-1.,-1.15,.80],[-1.05,-.95,.90]]
key_target=[[-.02,0,.09],[-.02,0,.09],[-.22,0,.30],[-.22,0,.28],[-.22,0,.28],[-.065,-.04,.055],[-.065,0,.05],[-.07,.065,.045],[-.08,.05,.09],[-.2,0,.25],[-.2,0,.25]]
key_lens=[36,36,33,32,32,36,38,40,36,32,34]
eyes=PchipInterpolator(key_t,key_eye);targets=PchipInterpolator(key_t,key_target);lenses=PchipInterpolator(key_t,key_lens)
def camera_at(t):
 eye=eyes(t);target=targets(t);cam_matrix.Set(Gf.Matrix4d(look_at(eye,target).T.tolist()));cam.GetFocalLengthAttr().Set(float(lenses(t)));cam.GetFocusDistanceAttr().Set(float(np.linalg.norm(eye-target)))
camera_at(0)
for _ in range(45):world.step(render=True)
# Calculate each visual's vertical entrance in its own coordinates, preserving CAD transforms.
assembly_dirs={}
for i,prim,op in robot_visuals:
 matrix=np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T;assembly_dirs[i]=np.linalg.inv(matrix[:3,:3])@np.array([0,0,.16+.012*i])
qdot=np.gradient(data['q'],data['time'],axis=0);away=-data['rotation'][:,2];weld_ids=np.flatnonzero(data['arc']);weld_start=float(data['time'][weld_ids[0]]);weld_end=weld_start+plan['welding_length_m']/plan['nominal_welding_speed_m_s'];trace_start=data['tcp'][weld_ids[0]]-away*plan['standoff_m'];trace_end=trace_start+(data['tcp'][weld_ids[-1]]-data['tcp'][weld_ids[0]])/(data['time'][weld_ids[-1]]-weld_start)*(weld_end-weld_start)
# Deterministic short-lived sparks; these are presentation effects, not a thermal model.
spark_mat=material('HotSparks',(1.,.42,.06),(9.,2.6,.25));sparks=[];rng=np.random.default_rng(17)
for i in range(14):
 sp=UsdGeom.Sphere.Define(stage,f'/World/Sparks/S{i:02}');sp.CreateRadiusAttr(.00065);UsdShade.MaterialBindingAPI(sp).Bind(spark_mat);sparks.append((sp,UsdGeom.Xformable(sp).AddTranslateOp(),rng.uniform([-.10,-.12,.14],[.02,.12,.28]),rng.random()))
writer=imageio.get_writer(str(out/('preview_silent.mp4' if args.preview else 'cinematic_silent.mp4')),fps=fps,codec='libx264',quality=9,macro_block_size=1,ffmpeg_params=['-preset','medium','-pix_fmt','yuv420p','-movflags','+faststart'])
errors=[];frames=round(film_duration*fps);last_phase=None;started=time.perf_counter();snapshots=[1.8,4.2,6.6,10.5,14.5,20.5,25.5,29.5,35.,39.]
try:
 for frame_idx in range(frames):
  t=frame_idx/fps;motion_t=float(np.clip(t-motion_start,0,duration));q=np.array([np.interp(motion_t,data['time'],data['q'][:,j]) for j in range(6)]);vel=np.array([np.interp(motion_t,data['time'],qdot[:,j]) for j in range(6)]) if motion_start<t<motion_start+duration else np.zeros(6);desired=np.array([np.interp(motion_t,data['time'],data['tcp'][:,j]) for j in range(3)]);is_weld=weld_start<=motion_t<weld_end
  # Staged construction: actual point cloud, fitted grid, photographed surface, robot assembly.
  count=int(len(ge['point_faces'])*ease((t-.3)/2.5));visible(points.GetPrim(),.3<t<3.6)
  if t<3.7:points.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.full(count,3,np.int32)));points.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(ge['point_faces'][:count].ravel()))
  visible(wire.GetPrim(),2.7<t<5.9);visible(line.GetPrim(),.5<t<5.8);line_pos.Set(Gf.Vec3d(0,-.11,float(.215*((t-.5)/5.3%1))))
  visible(scan,t>4.5);scan_offset.Set(Gf.Vec3d(0,0,0 if t>4.5 else -20));points_offset.Set(Gf.Vec3d(0,0,0 if .3<t<3.6 else -20));wire_offset.Set(Gf.Vec3d(0,0,0 if 2.7<t<5.9 else -20))
  for m,faces,uv,uvs in scan_meshes:
   count=int(len(faces)*ease((t-4.5)/1.7));visible(m.GetPrim(),t>4.5)
   if t<6.3:m.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.full(count,3,np.int32)));m.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(faces[:count].ravel()))
   if t<6.3 and uvs is not None:uv.Set(Vt.Vec2fArray.FromNumpy(uvs[:count].reshape(-1,2)))
  for prim,op,original in bench_moves:
   u=ease((t-6.3)/1.2);visible(prim,u>0);op.Set(Gf.Vec3d(*(original+[0,0,-.3*(1-u)])))
  if frame_idx==round(7*fps):
   for m,faces,uv,uvs in scan_meshes:UsdPhysics.CollisionAPI.Apply(m.GetPrim())
  for i,prim,op in robot_visuals:
   u=ease((t-8.2-i*.39)/1.15);visible(prim,u>0);op.Set(Gf.Vec3d(*((1-u)*assembly_dirs[i])))
  camera_at(t)
  robot.apply_action(ArticulationAction(joint_positions=q,joint_velocities=vel))
  for _ in range(render_every):world.step(render=False)
  actual=np.array(UsdGeom.Xformable(stage.GetPrimAtPath('/World/IIMT5/welding_tcp')).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T;tip=actual[:3,3];errors.append(float(np.linalg.norm(tip-desired)))
  visible(arc.GetPrim(),is_weld);arc_xf.Set(Gf.Vec3d(*(tip-away*plan['standoff_m']*.55)));arc_light_position.Set(Gf.Vec3d(*(tip+away*.003)));arc_light.GetIntensityAttr().Set(float((45000+8000*np.sin(t*103))*is_weld))
  progress=np.clip((motion_t-weld_start)/(weld_end-weld_start),0,1);visible(bead.GetPrim(),progress>0)
  if progress>0:
   end=trace_start+(trace_end-trace_start)*progress;direction=end-trace_start;length=np.linalg.norm(direction);bead.GetHeightAttr().Set(float(length));bead_position.Set(Gf.Vec3d(*((trace_start+end)/2+[0,0,.0015])));quat=Rotation.align_vectors([direction/length],[[0,0,1]])[0].as_quat();bead_rotation.Set(Gf.Quatf(float(quat[3]),Gf.Vec3f(*quat[:3])))
  visible(hot_spot.GetPrim(),is_weld)
  if progress>0:
   tangent=(trace_end-trace_start)/np.linalg.norm(trace_end-trace_start);hot_position.Set(Gf.Vec3d(*(trace_start+(trace_end-trace_start)*progress-tangent*.004+np.array([0,0,.0015]))))
  for sp,op,velocity,offset in sparks:
   age=(t*1.4+offset)%1*.24;visible(sp.GetPrim(),is_weld and age<.16);pos=tip-away*plan['standoff_m']+velocity*age+np.array([0,0,-2.2*age*age]);op.Set(Gf.Vec3d(*pos))
  world.render();raw=cam_sensor.get_rgba()
  if raw is None or raw.ndim!=3:raise RuntimeError(f'Missing film frame {frame_idx}')
  rgb=raw[:,:,:3];fade=float(min(ease(t/.8),ease((film_duration-t)/1.3)));rgb=np.clip(rgb.astype(np.float32)*fade,0,255).astype(np.uint8);writer.append_data(rgb)
  for shot in snapshots:
   if abs(t-shot)<.5/fps:Image.fromarray(rgb).save(out/f'{"preview" if args.preview else "frame"}_{shot:04.1f}.jpg',quality=95)
  if frame_idx%fps==0:print('FILM',round(t,1),'/',film_duration,'render_seconds',round(time.perf_counter()-started,1),flush=True)
finally:
 writer.close();report={'resolution':[width,height],'fps':fps,'duration_s':film_duration,'frames_rendered':frame_idx+1,'visuals':'single full-frame camera; no captions, split screens or HUD','construction_sequence':'presentation animation using recovered points, completed scan surfaces and supplied CAD; not an SfM solver recording','welding_motion':'PhysX joint-drive playback of planned path; no policy training','tcp_tracking_rms_m':float(np.sqrt(np.mean(np.square(errors)))),'tcp_tracking_max_m':float(max(errors)),'native_arm_materials_preserved':True,'torch':'source CAD with metallic material','renderer':'Isaac RTX real-time, DLAA, AO and studio lighting','camera_motion':'shape-preserving cubic camera position / target / focal-length curves'};(out/('preview_report.json' if args.preview else 'render_report.json')).write_text(json.dumps(report,indent=2));print('FILM_RESULT',json.dumps(report),flush=True);app.close()
