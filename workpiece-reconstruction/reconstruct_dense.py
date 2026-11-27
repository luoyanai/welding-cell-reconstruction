from pathlib import Path
import json
import pycolmap as p
root=Path(__file__).resolve().parent/'reconstruction'
workspace=root/'undistorted'
assert p.has_cuda, 'CUDA PyCOLMAP required'
config=workspace/'stereo/patch-match.cfg'
text=config.read_text()
if not (root/'patch_match.done').exists():
    config.write_text(text.replace('__auto__, 20','__auto__, 8'))
    opts=p.PatchMatchOptions();opts.max_image_size=1600;opts.gpu_index='0';opts.cache_size=8;opts.num_threads=8
    p.patch_match_stereo(workspace_path=workspace,options=opts)
    (root/'patch_match.done').touch()
if not (root/'fusion.done').exists():
    opts=p.StereoFusionOptions();opts.num_threads=8;opts.cache_size=8;opts.min_num_pixels=3
    p.stereo_fusion(output_path=root/'dense.ply',workspace_path=workspace,input_type='geometric',options=opts,output_type='ply')
    (root/'fusion.done').touch()
print('Dense point cloud ready:',root/'dense.ply',flush=True)
if not (root/'poisson.done').exists():
    opts=p.PoissonMeshingOptions();opts.depth=10;opts.num_threads=8
    p.poisson_meshing(input_path=root/'dense.ply',output_path=root/'mesh_raw.ply',options=opts)
    (root/'poisson.done').touch()
print('Mesh ready:',root/'mesh_raw.ply',flush=True)
