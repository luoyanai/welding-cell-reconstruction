"""Resumable COLMAP reconstruction of the phone capture; source photos are untouched."""
from pathlib import Path
import json,shutil
import pycolmap

root=Path(__file__).resolve().parent/'reconstruction'
images=root/'images';db=root/'database.db';sparse=root/'sparse';sparse.mkdir(exist_ok=True)
print('PyCOLMAP',pycolmap.__version__,flush=True)
if not (root/'features.done').exists():
    reader=pycolmap.ImageReaderOptions();reader.camera_model='SIMPLE_RADIAL'
    extraction=pycolmap.FeatureExtractionOptions();extraction.max_image_size=2000;extraction.num_threads=8;extraction.sift.max_num_features=8192
    pycolmap.extract_features(database_path=db,image_path=images,camera_mode=pycolmap.CameraMode.AUTO,reader_options=reader,extraction_options=extraction,device=pycolmap.Device.cpu)
    (root/'features.done').touch()
if not (root/'matching.done').exists():
    match=pycolmap.FeatureMatchingOptions();match.num_threads=8
    pycolmap.match_exhaustive(database_path=db,matching_options=match,device=pycolmap.Device.cpu)
    (root/'matching.done').touch()
if not (root/'mapping.done').exists():
    options=pycolmap.IncrementalPipelineOptions();options.num_threads=8
    maps=pycolmap.incremental_mapping(database_path=db,image_path=images,output_path=sparse,options=options)
    if not maps:raise RuntimeError('No reconstruction was recovered')
    best=max(maps,key=lambda k:maps[k].num_reg_images())
    rec=maps[best]
    print(rec.summary(),flush=True)
    report={'best_model':int(best),'registered_images':int(rec.num_reg_images()),'points3D':int(rec.num_points3D()),'mean_reprojection_error':float(rec.compute_mean_reprojection_error()),'registered_names':sorted(im.name for im in rec.images.values() if im.has_pose)}
    (root/'sfm_report.json').write_text(json.dumps(report,indent=2))
    rec.export_PLY(root/'sparse_preview.ply')
    (root/'mapping.done').touch()
report=json.loads((root/'sfm_report.json').read_text());model=sparse/str(report['best_model'])
dataset=root/'undistorted'
if not (root/'undistortion.done').exists():
    undistort=pycolmap.UndistortCameraOptions();undistort.max_image_size=1600
    pycolmap.undistort_images(output_path=dataset,input_path=model,image_path=images,undistort_options=undistort,num_threads=4,jpeg_quality=95)
    out_sparse=dataset/'sparse'/'0';out_sparse.mkdir(parents=True,exist_ok=True)
    for name in ['cameras.bin','images.bin','points3D.bin','rigs.bin','frames.bin']:
        src=dataset/'sparse'/name
        if src.exists():shutil.copy2(src,out_sparse/name)
    (root/'undistortion.done').touch()
print('Reconstruction ready:',report,flush=True)
