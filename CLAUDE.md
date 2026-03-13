# PL-StVO (Point-Line Stereo Visual Odometry)

## Project Overview
Stereo visual odometry system combining point (ORB) and line segment (LSD/FLD + LBD) features for robust motion estimation (ICRA 2016, Gomez-Ojeda et al., University of Malaga).

## Build
```bash
bash build.sh
# Or manually:
cd 3rdparty/line_descriptor && mkdir build && cd build && cmake .. && make -j
cd ../../.. && mkdir build && cd build && cmake .. && make -j
```

## Dependencies
- OpenCV 3.x (feature detection, descriptors)
- Eigen3 (linear algebra, Lie group operations)
- Boost (filesystem, regex, thread)
- yaml-cpp (config parsing)
- MRPT (optional, 3D visualization only)

## Key Directories
- `src/` + `include/` — Core library source and headers
- `app/imagesStVO.cpp` — Main executable entry point
- `3rdparty/line_descriptor/` — Modified OpenCV line_descriptor module (LSD + LBD)
- `config/config/` — Algorithm config YAML files (per-dataset)
- `config/dataset_params/` — Camera intrinsics/extrinsics per dataset

## Architecture (Core Modules)
- **PinholeStereoCamera** — Stereo camera model, rectification, projection/back-projection
- **Dataset** — Image loading, sorting, frame iteration with rectification
- **StereoFrame** — Per-frame feature extraction (ORB + LSD/FLD) and stereo matching
- **StereoFrameHandler** — Frame-to-frame tracking, pose optimization (Gauss-Newton on SE(3)), outlier rejection
- **GridStructure / LineIterator / matching** — Grid-accelerated spatial matching with Bresenham line rasterization
- **auxiliar** — Lie group math (exp/log maps for SO(3)/SE(3)), covariance propagation, robust statistics (MAD, Cauchy)
- **Config** — Singleton YAML-based parameter management
- **sceneRepresentation** — MRPT-based 3D visualization (optional, `#ifdef HAS_MRPT`)

## Namespace
All core code is in `namespace StVO`.

## Run
```bash
export DATASETS_DIR=/path/to/datasets
./build/imagesStVO kitti/00 -c ../config/config_kitti.yaml -o 0 -n 1000 -s 1
```

## Documentation
- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) — 完整的算法架构文档（中文），包含系统数据流、模块详解、位姿优化公式推导、依赖关系图、配置体系说明
