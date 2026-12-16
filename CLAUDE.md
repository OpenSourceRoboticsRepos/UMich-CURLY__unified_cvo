# CLAUDE.md

## What this is

Unified CVO (Continuous Visual Odometry), the code of Zhang et al., "A New Framework for Registration of Semantic
Point Clouds from Stereo and RGB-D Cameras" (ICRA 2021) and Clark et al., "Nonparametric Continuous Sensor
Registration" (JMLR 2021). Point clouds are treated as functions in an RKHS; registration maximises the inner
product of the two functions (kernels on geometry, color/intensity features and semantic distributions) over SE(3),
with a lengthscale `ell` that decays during the optimisation. Main implementation is CUDA (`cvo::CvoGPU`); it also
provides the `cos` "function angle" overlap measure and soft data association. A multi-frame IRLS solver (Ceres) is
work in progress. Branch with demo data and docs: `multiframe` (this checkout).

## Layout

- `include/UnifiedCvo/` - public headers. `cvo/CvoGPU.hpp` (`align(...)`, `function_angle(...)`),
  `cvo/CvoParams.hpp` (YAML params), `utils/CvoPointCloud.hpp` (constructors from PCL clouds, stereo, RGB-D, lidar),
  `utils/PointSegmentedDistribution.hpp` (custom PCL point with `FEATURE_DIMENSIONS`/`NUM_CLASSES`).
- `src/cvo/` - `CvoGPU.cu`, `CvoGPU_impl.cu`, `CvoState.cu`, `SparseKernelMat.cu` (GPU core), `Cvo.cpp` (older CPU
  version, library only, no executable), `IRLS*.cpp/.cu`, `CvoFrame*.{cpp,cu}` (multi-frame), `AdaptiveCvoGPU.cu`
  (A-CVO, off by default).
- `src/utils/` - point selection from images (`CvoPixelSelector`, `StaticStereo` with libelas), lidar point
  selection, voxel maps. `src/dataset_handler/` - KITTI, TUM, TartanAir, Lyft readers.
- `src/experiments/main_*.cpp` - one executable each (see `CMakeLists.txt`): `cvo_align_gpu_two_color_pcd`,
  `cvo_align_gpu_two_pcd` (two PCD files), `cvo_align_gpu_img` / `cvo_align_gpu_semantic_img` (KITTI stereo),
  `cvo_align_gpu_rgbd` (TUM), `cvo_irls_*` (multi-frame), lidar variants.
- `cvo_params/*.yaml` - parameter sets (`cvo_outdoor_params.yaml` for the README demo). `scripts/*.bash` - batch
  runs over KITTI/TUM/TartanAir sequences (hard-coded dataset paths). `demo_data/` - `source.pcd`, `target.pcd`
  (523 / 1080 colored points) and images. `thirdparty/` - libelas, cnpy, cugicp (cuda kd-tree, Qt viewer).
- `ground_truth/`, `results/`, `devkit/`, `baselines/`, `experiment/` - evaluation material for the paper's
  KITTI/TUM tables (datasets not included).

## Build (upstream)

CUDA 10/11, gcc-9, Eigen 3.3+, Sophus 1.0.0, TBB (with `task_scheduler_init`, i.e. < 2021), Boost, PCL, OpenCV,
Ceres, yaml-cpp, OpenMP, SuiteSparse. Upstream's image: `UMich-CURLY/docker_images/cvo_gpu`.

```bash
mkdir build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j4
./build/bin/cvo_align_gpu_two_color_pcd demo_data/source.pcd demo_data/target.pcd cvo_params/cvo_outdoor_params.yaml
```

The executables write `before_align.pcd` / `after_align.pcd` to the current directory. The returned matrix maps the
target cloud into the source frame. CMake options: `UnifiedCvo_ENABLE_CUDA|ACVO|LIDAR|QT_VIEWER`.

## Docker (replication)

- `Dockerfile` - `nvidia/cuda:11.1.1-devel-ubuntu20.04` + Ubuntu packages (PCL 1.10, OpenCV 4.2, Ceres 1.14,
  yaml-cpp 0.6, TBB 2020) + Sophus 1.0.0 from source. Builds only `cvo_align_gpu_two_color_pcd` and
  `cvo_align_gpu_two_pcd`, `cvo_align_gpu_rgbd` (and their libraries) with `MAKE_JOBS` (default 3) jobs. Runs as user `cvo`.
- `docker/compat.cmake` - injected with `-DCMAKE_PROJECT_UnifiedCvo_INCLUDE`: `find_package(Qt5 Core)` (the
  CMakeLists reads `Qt5::Core` properties without finding Qt), `Ceres::ceres` alias for Ceres 1.14, and the include
  path of `docker/compat_include/opencv/cv.h` (forwarding shim; `<opencv/cv.h>` is gone in OpenCV 4).
- `docker/run_demo.sh` (default CMD; needs `--gpus all`): (1) README example (color CVO on the bundled pair), mean
  nearest-neighbour distance before/after; (2) `source.pcd` moved by a known rigid transform (~10 deg, 0.26 m) and
  registered back with geometric-only and color CVO; rotation/translation errors checked against
  `ROT_TOL_DEG` (1.0) / `TRANS_TOL_M` (0.02). Prints `[demo] RESULT: PASS|FAIL`. Outputs in `$CVO_OUT_DIR`
  (default: a `mktemp -d` directory).
- `docker/run_tum.sh <seq_dir> [MAX_FRAMES] [PARAMS]` - paper Table II setting: writes `assoc.txt` and
  `cvo_calib.txt` (fr1 intrinsics) into the (writable, mounted) TUM sequence, runs `cvo_align_gpu_rgbd` frame to
  frame with `cvo_params/cvo_rgbd_params.yaml` (Color CVO), then `docker/tum_tools.py rpe` (RMSE of RPE over 1 s,
  m/s and deg/s, like TUM `evaluate_rpe.py --delta 1 --delta_unit s`).
- `docker/cvo_demo_tools.py` - PCD reading, ground-truth cloud generation, transform parsing, error metrics.
- No CPU-only path: every executable uses `cvo::CvoGPU`.
