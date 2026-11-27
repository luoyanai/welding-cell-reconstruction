"""Restore native per-part COLLADA colors and normals, leaving physics/collision geometry unchanged."""
from pathlib import Path
import json
import numpy as np
from pxr import Usd,UsdGeom,UsdShade,UsdPhysics,Sdf,Gf,Vt
b=Path(__file__).resolve().parent;s=Usd.Stage.Open(str(b/'iimt5_torch.usd'));root=s.GetDefaultPrim().GetPath();entries=json.loads((b/'native_visuals.json').read_text());arrays=np.load(b/'native_visuals.npz');report={'robot_material_source':'original supplied DAE per-component diffuse values','components':[],'geometry_bbox_comparison':{},'robot_uniform_recoloring':False}
# Compare source geometry transformed according to COLLADA to imported geometry before replacing visuals.
for name in sorted(set(e['link'] for e in entries)):
 path=root.AppendPath(name+'/visuals');old=UsdGeom.Mesh(s.GetPrimAtPath(path));pts=np.array(old.GetPointsAttr().Get());M=np.array(old.GetLocalTransformation()).T;pts=pts@M[:3,:3].T+M[:3,3];native=np.concatenate([arrays[e['key']+'_points'] for e in entries if e['link']==name]);a=np.stack([pts.min(0),pts.max(0)]);z=np.stack([native.min(0),native.max(0)]);delta=float(np.max(np.abs(a-z)));report['geometry_bbox_comparison'][name]=delta;print(name,'bbox max delta',delta,flush=True);assert delta<.0001,(name,a,z)
 s.RemovePrim(path);UsdGeom.Xform.Define(s,path)
def material(name,color,metallic=.05,roughness=.36):
 mat=UsdShade.Material.Define(s,root.AppendPath('NativeLooks/'+name));sh=UsdShade.Shader.Define(s,mat.GetPath().AppendChild('Surface'));sh.CreateIdAttr('UsdPreviewSurface');sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color));sh.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(metallic);sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(roughness);mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface');return mat
mats={}
for e in entries:
 key=e['key'];color=e['diffuse_linear_rgba'][:3];ckey=tuple(color)
 if ckey not in mats:mats[ckey]=material('NativeColor'+str(len(mats)),color)
 mesh=UsdGeom.Mesh.Define(s,root.AppendPath(e['link']+'/visuals/'+key));mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(arrays[key+'_points']));f=arrays[key+'_faces'];mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(f),3,dtype=np.int32)));mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(f.ravel().astype(np.int32)));mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(arrays[key+'_normals']));mesh.SetNormalsInterpolation('faceVarying');mesh.CreateDisplayColorPrimvar('constant').Set([Gf.Vec3f(*color)]);UsdShade.MaterialBindingAPI(mesh).Bind(mats[ckey]);mesh.GetPrim().SetCustomDataByKey('nativeDAEMaterial',e['native_material']);mesh.GetPrim().SetCustomDataByKey('nativeDAEComponent',e['native_component']);report['components'].append({'path':str(mesh.GetPath()),'color':color,'faces':len(f),'native_material':e['native_material']})
steel=material('TorchSteel',(.66,.69,.73),metallic=.85,roughness=.25)
for name in ['torch_adapter','torch_body','torch_wire']:
 visual=s.GetPrimAtPath(root.AppendPath(name+'/visuals'));assert visual,name;UsdShade.MaterialBindingAPI(visual).Bind(steel,bindingStrength='strongerThanDescendants')
# Report final loaded shaders and articulation DOF; no invalid UV arrays survive new robot visuals.
report['native_color_count']=len(mats);report['torch_material']={'diffuse':[.66,.69,.73],'metallic':.85,'roughness':.25};report['revolute_joint_count']=sum(p.IsA(UsdPhysics.RevoluteJoint) for p in s.Traverse());assert report['revolute_joint_count']==6
s.GetDefaultPrim().SetCustomDataByKey('assetOrigin','User supplied IIMT5 and welding URDFs; geometric TCP + 15mm simulated wire');s.GetRootLayer().Save();(b/'material_report.json').write_text(json.dumps(report,indent=2));print('RESTORED',len(entries),'source components;',len(mats),'source colors')
