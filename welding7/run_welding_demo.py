"""Physical joint-drive welding demonstration. Supplied torch; geometry-derived TCP; no learned policy or weld-pool physics."""
from pathlib import Path
import argparse,json,time
import numpy as np
from scipy.spatial.transform import Rotation
parser=argparse.ArgumentParser();parser.add_argument('--headless',action='store_true');parser.add_argument('--cycles',type=int,default=0);parser.add_argument('--record',action='store_true');args=parser.parse_args()
import isaacsim
from isaacsim import SimulationApp
app=SimulationApp({'headless':args.headless,'width':1280,'height':960,'window_width':2200,'window_height':1400})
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
b=Path(__file__).resolve().parent;o=b/'demo';plan=json.loads((o/'plan_report.json').read_text());data=np.load(o/'trajectory.npz');scale=plan['meters_per_sfm_unit'];duration=float(data['time'][-1]);dt=1/120;render_every=6;fps=20;world=World(stage_units_in_meters=1,physics_dt=dt,rendering_dt=dt*render_every);stage=omni.usd.get_context().get_stage()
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
UsdLux.DomeLight.Define(stage,'/World/Light').CreateIntensityAttr(450)
from workcell_visuals import setup,look_at
setup(stage,data['base_position'])
arc=UsdGeom.Sphere.Define(stage,'/World/WeldArc');arc.CreateRadiusAttr(.0035);arc_xf=UsdGeom.Xformable(arc).AddTranslateOp();UsdShade.MaterialBindingAPI(arc).Bind(arc_mat);add_update_semantics(arc.GetPrim(),'dynamic');arc.CreateVisibilityAttr('invisible')
arc_light=UsdLux.SphereLight.Define(stage,'/World/ArcLight');arc_light.CreateRadiusAttr(.008);arc_light.CreateColorAttr(Gf.Vec3f(.55,.7,1.));arc_light.CreateIntensityAttr(0);arc_light_position=UsdGeom.Xformable(arc_light).AddTranslateOp()
bead=UsdGeom.Cylinder.Define(stage,'/World/WeldBead');bead.CreateRadiusAttr(.0015);bead.CreateHeightAttr(.001);bead_xf=UsdGeom.Xformable(bead);bead_position=bead_xf.AddTranslateOp();bead_rotation=bead_xf.AddOrientOp();UsdShade.MaterialBindingAPI(bead).Bind(bead_mat);add_update_semantics(bead.GetPrim(),'dynamic');bead.CreateVisibilityAttr('invisible')
# Use a calibrated capture viewpoint; RGB and Gaussian cameras share the exact USD transform.
pose=look_at([-1.25,-1.25,1.05],[-.18,0,.28])
camera=Camera('/World/DemoCamera',resolution=(960,720),frequency=fps);world.scene.add(camera)
close_camera=Camera('/World/CloseCamera',name='close_camera',resolution=(640,480),frequency=fps);world.scene.add(close_camera)
world.reset();robot.set_world_pose(position=data['base_position'],orientation=np.array([1.,0,0,0]));robot.set_default_state(position=data['base_position'],orientation=np.array([1.,0,0,0]))
for sensor,matrix,focal in [(camera,pose,19.),(close_camera,look_at([-.28,-.36,.23],[-.065,0,.07]),22.)]:
 sensor.initialize();cam=UsdGeom.Camera(stage.GetPrimAtPath(sensor.prim_path));UsdGeom.Xformable(cam).MakeMatrixXform().Set(Gf.Matrix4d(matrix.T.tolist()));cam.GetHorizontalApertureAttr().Set(20.955);cam.GetVerticalApertureAttr().Set(20.955*.75);cam.GetFocalLengthAttr().Set(focal);cam.GetClippingRangeAttr().Set(Gf.Vec2f(.005,1000))
viewport=get_active_viewport();viewport.camera_path=camera.prim_path;viewport.set_texture_resolution((960,720))
controller=robot.get_articulation_controller();controller.set_gains(kps=np.full(6,30000.),kds=np.full(6,600.));robot.set_joint_positions(data['q'][0]);robot.set_joint_velocities(np.zeros(6));robot.apply_action(ArticulationAction(joint_positions=data['q'][0]))
for _ in range(90):world.step(render=True)
provider=ui.ByteImageProvider();window=None
if not args.headless:
 window=ui.Window('Welding simulation - IIMT5',width=1000,height=800)
 with window.frame:
  with ui.VStack():
   status=ui.Label('Scene 7 / 100 mm hole pitch / supplied IIMT5 and welding torch',height=28)
   ui.ImageWithProvider(provider,fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT)
 for _ in range(10):app.update()
 vp_window=ui.Workspace.get_window('Viewport')
 if vp_window:window.dock_in(vp_window,ui.DockPosition.RIGHT,.55)
# The editable scene is a review artifact; script supplies drive targets and animated effects.
stage.GetRootLayer().Export(str(o/'welding_workcell.usda'))
writer=None
if args.record:
 import imageio.v2 as imageio
 writer=imageio.get_writer(str(o/'welding_demo.mp4'),fps=fps,codec='libx264',quality=8,macro_block_size=1)
kin=IIMT5();tool=np.array(json.loads((b/'robot/tool_report.json').read_text())['flange_to_tcp']);qdot=np.gradient(data['q'],data['time'],axis=0);errors=[];angular=[];steps=0;saved=False;lastphase=None;away=-data['rotation'][:,2];weld_indices=np.flatnonzero(data['arc']);weld_start=float(data['time'][weld_indices[0]]);weld_end=weld_start+plan['welding_length_m']/plan['nominal_welding_speed_m_s'];trace_start=data['tcp'][weld_indices[0]]-away*plan['standoff_m'];trace_end=trace_start+((data['tcp'][weld_indices[-1]]-data['tcp'][weld_indices[0]])/(data['time'][weld_indices[-1]]-weld_start))*(weld_end-weld_start)
print('WELDING_DEMO_READY',plan['cycle_duration_s'],'seconds per cycle',flush=True)
try:
 while app.is_running() and (args.cycles==0 or steps*dt<args.cycles*duration):
  t=(steps*dt)%duration;q=np.array([np.interp(t,data['time'],data['q'][:,j]) for j in range(6)]);vel=np.array([np.interp(t,data['time'],qdot[:,j]) for j in range(6)]);desired=np.array([np.interp(t,data['time'],data['tcp'][:,j]) for j in range(3)]);robot.apply_action(ArticulationAction(joint_positions=q,joint_velocities=vel));is_weld=weld_start<=t<weld_end
  phase='approach' if t<weld_start else ('weld' if is_weld else ('retreat' if t<weld_end+3 else 'return'))
  if phase!=lastphase:print('PHASE',phase,'t',round(t,2),flush=True);lastphase=phase
  render_now=steps%render_every==0
  if render_now:
   arc.CreateVisibilityAttr().Set('inherited' if is_weld else 'invisible');arc_xf.Set(Gf.Vec3d(*(desired-away*plan['standoff_m']*.5)))
   arc_light.GetIntensityAttr().Set(50000. if is_weld else 0.);arc_light_position.Set(Gf.Vec3d(*(desired+away*.003)))
   progress=np.clip((t-weld_start)/(weld_end-weld_start),0,1)
   if progress>0:
    current_end=trace_start+(trace_end-trace_start)*progress;direction=current_end-trace_start;length=float(np.linalg.norm(direction));bead.GetHeightAttr().Set(length);bead_position.Set(Gf.Vec3d(*((trace_start+current_end)/2+np.array([0,0,.0015]))));quat=Rotation.align_vectors([direction/length],[[0,0,1]])[0].as_quat();bead_rotation.Set(Gf.Quatf(float(quat[3]),Gf.Vec3f(*quat[:3])));bead.CreateVisibilityAttr().Set('inherited')
   else:bead.CreateVisibilityAttr().Set('invisible')
  world.step(render=render_now)
  if render_now:
   actual=np.array(UsdGeom.Xformable(stage.GetPrimAtPath('/World/IIMT5/welding_tcp')).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
   ep=float(np.linalg.norm(actual[:3,3]-desired));er=float(Rotation.from_matrix(data['rotation'].T@actual[:3,:3]).magnitude());errors.append(ep);angular.append(er)
   raw=camera.get_rgba();detail=close_camera.get_rgba();frame=None
   if raw is not None and raw.ndim==3 and detail is not None and detail.ndim==3:
    from PIL import ImageDraw
    canvas=Image.new('RGB',(1600,720),(22,27,34));canvas.paste(Image.fromarray(raw[:,:,:3]),(0,0));canvas.paste(Image.fromarray(detail[:,:,:3]),(960,100));draw=ImageDraw.Draw(canvas);draw.text((980,36),'IIMT5 焊接仿真 · 场景 7',font=font,fill=(240,240,240));draw.text((980,612),f'{dict(approach="接近焊缝",weld="焊接中",retreat="抬枪",**{"return":"返回"})[phase]}  |  末端误差 {ep*1000:.2f} mm',font=font,fill=(230,230,230));draw.text((980,649),'孔距 100 mm · 焊接速度 15 mm/s',font=font,fill=(170,190,210));frame=np.asarray(canvas)
   if frame is not None:
    if writer:writer.append_data(frame)
    if not args.headless:
     rgba=np.concatenate([frame,np.full((*frame.shape[:2],1),255,np.uint8)],axis=2);provider.set_bytes_data(rgba.ravel().tolist(),[frame.shape[1],frame.shape[0]]);status.text=f'{phase.upper()} | TCP error {ep*1000:.2f} mm | 15 mm/s | supplied torch'
    if is_weld and t>(weld_start+weld_end)/2 and not saved:Image.fromarray(frame).save(o/'welding_demo_preview.png');saved=True
  steps+=1
finally:
 if writer:writer.close()
 if errors:
  report={'simulation_steps':steps,'simulated_seconds':steps*dt,'tcp_error_rms_m':float(np.sqrt(np.mean(np.square(errors)))),'tcp_error_max_m':float(max(errors)),'tcp_rotation_error_max_rad':float(max(angular)),'physics_dt':dt,'controller':'PhysX position/velocity joint drives; no RL training','robot_base_is_virtual':True,'torch_tcp_geometry_defined':True,'scale_from_user_hole_pitch_m':.1};(o/('simulation_validation.json' if args.headless else 'last_gui_run.json')).write_text(json.dumps(report,indent=2));print('SIMULATION_RESULT',json.dumps(report),flush=True)
 app.close()
