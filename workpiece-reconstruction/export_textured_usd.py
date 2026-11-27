from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom,UsdShade,Sdf,Gf,Vt
import argparse
parser=argparse.ArgumentParser();parser.add_argument('--clean',action='store_true');args=parser.parse_args()
b=Path(__file__).resolve().parent;a=b/('clean_scene' if args.clean else 'assets');d=np.load(a/'texturing.npz')
s=Usd.Stage.CreateNew(str(a/'scene_metric.usdc'));UsdGeom.SetStageUpAxis(s,UsdGeom.Tokens.z);UsdGeom.SetStageMetersPerUnit(s,1)
root=UsdGeom.Xform.Define(s,'/WeldingScene');s.SetDefaultPrim(root.GetPrim());root.GetPrim().SetCustomData({'metricScaleKnown':True,'geometryUnits':'metres','purposeNote':'Static scan; photograph lighting baked in; no robot articulation or collision'})
sel=d['chosen']>=0
for name,mask in [('PhotoMesh',sel),('UncoveredMesh',~sel)]:
 mesh=UsdGeom.Mesh.Define(s,'/WeldingScene/'+name);f=d['triangles'][mask]
 mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(d['vertices'].astype(np.float32)));mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(f),3,dtype=np.int32)));mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(f.astype(np.int32).ravel()));mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateDoubleSidedAttr(True)
 mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(d['normals'].astype(np.float32)));mesh.SetNormalsInterpolation('vertex')
 if name=='UncoveredMesh':
  mesh.CreateDisplayColorPrimvar('vertex').Set(Vt.Vec3fArray.FromNumpy(d['colors'].astype(np.float32)));continue
 uv=UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,'faceVarying');uv.Set(Vt.Vec2fArray.FromNumpy(d['uv'][mask].reshape(-1,2).astype(np.float32)))
 mat=UsdShade.Material.Define(s,'/WeldingScene/PhotoMaterial')
 surface=UsdShade.Shader.Define(s,'/WeldingScene/PhotoMaterial/Surface');surface.CreateIdAttr('UsdPreviewSurface');surface.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0));surface.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(1);surface.CreateInput('specular',Sdf.ValueTypeNames.Float).Set(0)
 tex=UsdShade.Shader.Define(s,'/WeldingScene/PhotoMaterial/Texture');tex.CreateIdAttr('UsdUVTexture');tex.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath('../assets/photographic_atlas.jpg' if args.clean else 'photographic_atlas.jpg'));tex.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB');tex.CreateOutput('rgb',Sdf.ValueTypeNames.Float3)
 st=UsdShade.Shader.Define(s,'/WeldingScene/PhotoMaterial/UV');st.CreateIdAttr('UsdPrimvarReader_float2');st.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st');st.CreateOutput('result',Sdf.ValueTypeNames.Float2)
 tex.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(),'result');surface.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(),'rgb');mat.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI(mesh).Bind(mat)
s.GetRootLayer().Save();print('Exported',s.GetRootLayer().identifier)
