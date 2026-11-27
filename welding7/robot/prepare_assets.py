"""Prepare supplied IIMT5 + supplied welding gun, preserving native robot DAE material groups."""
from pathlib import Path
import xml.etree.ElementTree as ET
import json,os,hashlib,copy
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation
B=Path(__file__).resolve().parent;SRC=Path(os.environ.get('URDF_ASSET_ROOT',B.parents[1]/'urdf')).expanduser().resolve();arm=SRC/'iimt_ros2_description';gun=SRC/'welding';ns={'c':'http://www.collada.org/2005/11/COLLADASchema'}
# Rebuild compact torch meshes from the user's licensed STL files. The source
# workspace had these intermediates already; they are not distributed here.
for stem in ('base_link','1_Link'):
 mesh=trimesh.load(gun/'meshes'/(stem+'.STL'),force='mesh',process=True)
 np.savez_compressed(B/(stem+'_mesh.npz'),vertices=np.asarray(mesh.vertices),faces=np.asarray(mesh.faces))
root=ET.parse(arm/'urdf/iimt5.urdf').getroot();root.set('name','iimt5_welding')
for e in root.findall('.//mesh'):e.set('filename',str(arm/e.get('filename').split('package://iimt_ros2_description/')[1]))
groot=ET.parse(gun/'urdf/焊枪 urdf.SLDASM.urdf').getroot();rename={'base_link':'torch_adapter','1_Link':'torch_body'}
for link in groot.findall('link'):
 link.set('name',rename[link.get('name')])
 for e in link.findall('.//mesh'):e.set('filename',str(gun/'meshes'/Path(e.get('filename')).name))
 root.append(link)
for j in groot.findall('joint'):
 j.set('name','torch_body_mount')
 for tag in ['parent','child']:j.find(tag).set('link',rename[j.find(tag).get('link')])
 root.append(j)
mount=np.eye(4);mount[2,3]=.004
j=ET.SubElement(root,'joint',name='torch_flange_mount',type='fixed');ET.SubElement(j,'parent',link='wrist_3_link');ET.SubElement(j,'child',link='torch_adapter');ET.SubElement(j,'origin',xyz='0 0 .004',rpy='0 0 0')
# Terminal nozzle rim, measured from supplied STL vertices on its terminal axial plane.
m=np.load(B/'1_Link_mesh.npz');v=m['vertices'];axis=np.array([1.,0,1.])/np.sqrt(2);projection=v@axis;tip_vertices=v[projection>projection.max()-.00005];rim=tip_vertices.mean(axis=0)
wire_length=.015;wire_radius=.0008;R=Rotation.from_euler('y',np.pi/4).as_matrix();tcp=np.eye(4);tcp[:3,:3]=R;tcp[:3,3]=rim+axis*wire_length;flange_tcp=mount@tcp
wire=ET.SubElement(root,'link',name='torch_wire');inert=ET.SubElement(wire,'inertial');ET.SubElement(inert,'origin',xyz=f'0 0 {wire_length/2}',rpy='0 0 0');ET.SubElement(inert,'mass',value='.001');ET.SubElement(inert,'inertia',ixx='1e-7',iyy='1e-7',izz='1e-8',ixy='0',ixz='0',iyz='0')
for kind in ['visual','collision']:
 el=ET.SubElement(wire,kind);ET.SubElement(el,'origin',xyz=f'0 0 {wire_length/2}',rpy='0 0 0');geo=ET.SubElement(el,'geometry');ET.SubElement(geo,'cylinder',radius=str(wire_radius),length=str(wire_length))
 if kind=='visual':mat=ET.SubElement(el,'material',name='wire_steel');ET.SubElement(mat,'color',rgba='.7 .72 .75 1')
j=ET.SubElement(root,'joint',name='torch_wire_mount',type='fixed');ET.SubElement(j,'parent',link='torch_body');ET.SubElement(j,'child',link='torch_wire');ET.SubElement(j,'origin',xyz=' '.join(map(str,rim)),rpy=f'0 {np.pi/4} 0')
ET.SubElement(root,'link',name='welding_tcp');j=ET.SubElement(root,'joint',name='welding_tcp_joint',type='fixed');ET.SubElement(j,'parent',link='torch_wire');ET.SubElement(j,'child',link='welding_tcp');ET.SubElement(j,'origin',xyz=f'0 0 {wire_length}',rpy='0 0 0')
for joint in root.findall('joint'):
 if joint.get('type')=='fixed':
  axis_element=joint.find('axis')
  if axis_element is not None:joint.remove(axis_element)
ET.ElementTree(root).write(B/'iimt5_torch_resolved.urdf',encoding='utf-8',xml_declaration=True)
planner_root=copy.deepcopy(root)
for e in planner_root.findall('.//mesh'):e.set('filename',os.path.relpath(e.get('filename'),B))
ET.ElementTree(planner_root).write(B/'iimt5_torch_planner.urdf',encoding='utf-8',xml_declaration=True)
srdf=ET.Element('robot',name='iimt5_welding')
for j in root.findall('joint'):ET.SubElement(srdf,'disable_collisions',link1=j.find('parent').get('link'),link2=j.find('child').get('link'),reason='Adjacent')
ET.ElementTree(srdf).write(B/'iimt5_torch.srdf',encoding='utf-8',xml_declaration=True)
# Rebuild visual meshes from each native COLLADA material primitive. Importer ignores these colors.
arrays={};manifest=[]
for link in root.findall('link'):
 for visual in link.findall('visual'):
  mesh=visual.find('geometry/mesh')
  if mesh is None or not mesh.get('filename').endswith('.dae'):continue
  path=Path(mesh.get('filename'));dae=ET.parse(path).getroot()
  sources={}
  for src in dae.findall('.//c:source',ns):
   fa=src.find('c:float_array',ns);access=src.find('c:technique_common/c:accessor',ns)
   if fa is not None:sources[src.get('id')]=np.fromstring(fa.text,sep=' ').reshape(-1,int(access.get('stride')))
  positions={node.get('id'):node.find('c:input[@semantic="POSITION"]',ns).get('source')[1:] for node in dae.findall('.//c:vertices',ns)}
  effects={e.get('id'):list(map(float,e.findtext('.//c:diffuse/c:color',namespaces=ns).split())) for e in dae.findall('.//c:effect',ns)}
  mats={e.get('id'):effects[e.find('c:instance_effect',ns).get('url')[1:]] for e in dae.findall('.//c:library_materials/c:material',ns)}
  geometries={e.get('id'):e for e in dae.findall('.//c:geometry',ns)}
  for node in dae.findall('.//c:visual_scene//c:node',ns):
   matrix=node.find('c:matrix',ns);M=np.eye(4) if matrix is None else np.fromstring(matrix.text,sep=' ').reshape(4,4)
   for inst in node.findall('c:instance_geometry',ns):
    materials={e.get('symbol'):e.get('target')[1:] for e in inst.findall('.//c:instance_material',ns)}
    for tri in geometries[inst.get('url')[1:]].findall('c:mesh/c:triangles',ns):
     inp={e.get('semantic'):(e.get('source')[1:],int(e.get('offset'))) for e in tri.findall('c:input',ns)};stride=max(o for _,o in inp.values())+1;ind=np.fromstring(tri.findtext('c:p',namespaces=ns),sep=' ',dtype=np.int32).reshape(-1,stride);pkey,poff=inp['VERTEX'];pts=sources[positions[pkey]][:,:3]@M[:3,:3].T+M[:3,3];faces=ind[:,poff].reshape(-1,3)
     key=f'm{len(manifest):02}';arrays[key+'_points']=pts.astype(np.float32);arrays[key+'_faces']=faces
     if 'NORMAL' in inp:
      nkey,noff=inp['NORMAL'];normals=sources[nkey][ind[:,noff],:3]@M[:3,:3].T;norm=np.linalg.norm(normals,axis=1);bad=norm<1e-9;normals/=np.maximum(norm[:,None],1e-9);face_normal=np.cross(pts[faces[:,1]]-pts[faces[:,0]],pts[faces[:,2]]-pts[faces[:,0]]);face_normal/=np.maximum(np.linalg.norm(face_normal,axis=1)[:,None],1e-9);normals[bad]=np.repeat(face_normal,3,axis=0)[bad];normals[np.linalg.norm(normals,axis=1)<1e-9]=[0,0,1];arrays[key+'_normals']=normals.astype(np.float32)
     color=mats[materials[tri.get('material')]]
     manifest.append({'key':key,'link':link.get('name'),'native_component':node.get('id'),'native_material':tri.get('material'),'diffuse_linear_rgba':color,'triangles':len(faces),'dae':str(path)})
np.savez_compressed(B/'native_visuals.npz',**arrays);(B/'native_visuals.json').write_text(json.dumps(manifest,indent=2))
# Full geometry metadata in robot-flange coordinates, plus the source link transforms.
bounds={}
for name,file in [('torch_adapter','base_link_mesh.npz'),('torch_body','1_Link_mesh.npz')]:
 verts=np.load(B/file)['vertices'];points=verts@mount[:3,:3].T+mount[:3,3];bounds[name]={'min_flange_m':points.min(0).tolist(),'max_flange_m':points.max(0).tolist()}
report={'source_arm_urdf':str(arm/'urdf/iimt5.urdf'),'source_torch_urdf':str(gun/'urdf/焊枪 urdf.SLDASM.urdf'),'source_torch_has_texture':False,'source_torch_material':'plain light-gray URDF diffuse colors only; no PBR data','applied_torch_material':'steel-like metallic preview material, metallic=0.85 roughness=0.25','arm_materials':'native COLLADA per-component colors, no whole-link recoloring','flange_to_torch_adapter':mount.tolist(),'torch_adapter_to_body':np.eye(4).tolist(),'nozzle_center_in_torch_body_m':rim.tolist(),'nozzle_axis_in_torch_body':axis.tolist(),'simulated_wire_extension_m':wire_length,'flange_to_tcp':flange_tcp.tolist(),'tcp_source':'terminal STL nozzle plane center + 15 mm simulated wire, geometry-defined, not physical calibration','torch_mesh_bounds':bounds,'torch_source_mass_kg':3.64345,'robot_dof':6,'move_group':'welding_tcp','base_fixed':True}
(B/'tool_report.json').write_text(json.dumps(report,indent=2));print(json.dumps({'native_material_components':len(manifest),'flange_to_tcp':flange_tcp.tolist(),'torch_mass_kg':3.64345},indent=2))
