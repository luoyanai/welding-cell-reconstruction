# 工件重建

这是 `welding7` 里那件 T 形钢板的照片重建代码，从 30 张手机原图做到带纹理的米制工件。仿真里用的就是这里最后导出的 `assets/scene_metric.usdc`。

原图不在这个目录里。把和 `source_manifest.json` 同一批的 30 张 JPEG 放进 `photos/`，文件名保持 `IMG_20261027_133637.jpg` 这种形式。清单里带有每张图的 SHA256，`run.sh` 会先核对。

## 环境

这台机器上实际用过的版本写在 `requirements.txt`：

- 稀疏重建和稠密立体：`pycolmap==4.2.1`，并且是带 CUDA 的构建。`reconstruct_dense.py` 会检查 `pycolmap.has_cuda`。
- 网格、平面和纹理：`open3d==0.18.0`、`opencv-python==4.11.0.86`、`numpy==1.26.4`、`scipy==1.14.1`、`Pillow==11.3.0`。
- 最后一步 `export_textured_usd.py` 需要 OpenUSD 的 `pxr`。没有 `pxr` 时，前面的 `assets/workpiece_completed.ply`、`assets/photographic_atlas.jpg` 和 `assets/texturing.npz` 已经是工件本身。

孔中心距按 **100 mm** 写死在 `calibrate_scene.py` 里。不要改成以前那套 80 mm。

## 运行

```bash
cd workpiece-reconstruction
python3 -m pip install -r requirements.txt
./run.sh
```

顺序是：

1. `reconstruct_sfm.py`：CPU SIFT，`SIMPLE_RADIAL`，最长边 2000，每张最多 8192 个特征，穷举匹配，增量重建，再去畸变到最长边 1600。
2. `reconstruct_dense.py`：GPU PatchMatch，最长边 1600，几何一致性融合，Poisson 深度 10。
3. `finish_geometry_sfm.py`：去掉小于 150 个面的碎块，用稠密点云给网格上色。
4. `calibrate_scene.py`：用三张原图里的台面孔恢复尺度，并写出 `sfm_to_scene.npy`。
5. `apply_metric.py`：把稠密点云变到米制场景坐标，得到 `assets/dense_metric.ply`。
6. `extract_seam.py`、`regularize_workpiece.py`：拟合底板、立板和肋板，按实测边界补成三块矩形钢板。
7. `texture_scene.py`、`export_textured_usd.py`：把去畸变照片投到钢板表面并导出 USD。

这台机器上的稀疏结果记在 `reference_sfm_report.json`：30 张里 26 张注册成功，3067 个稀疏点，平均重投影误差 1.215 像素。没有注册上的是 `133701`、`133708`、`133719`、`133721`。尺度是每 SfM 单位 0.07955371883162213 米。

## 换电脑后结果会变的地方

代码里的阈值、钢板边界和孔距都已经固定。下面几项仍会让另一台电脑和这里不一样：

- `pycolmap` 不是 4.2.1，或者稠密步骤没有走 CUDA。CPU 版会在 `reconstruct_dense.py` 直接停掉。
- OpenCV 不是 4.11。孔径检测用的是灰度阈值 65 和连通域形状，换版本会改变尺度。
- 增量重建和 Open3D 的 `segment_plane` 都没有固定随机种子，线程数也写的是 8。同一版本下平面会有小幅差别；换 COLMAP 版本时相机位姿会差得更明显。
- 原图被重新压缩或旋转过。`run.sh` 用 SHA256 拦住这种情况。确认就是另一批文件时，可以 `ALLOW_PHOTO_MISMATCH=1 ./run.sh`。

`welding7/reconstruction/undistorted/` 里那两个 `run-colmap-*.sh` 是去畸变时附带生成的，参数和这条流水线不一样，不要拿去替代 `reconstruct_dense.py`。

Gaussian Splatting 没有包括进来。当时的训练入口不在这个仓库里，仿真工件用的是上面的纹理网格，不是高斯点云。
