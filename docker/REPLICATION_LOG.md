---
venue: IROS
year: 2020
repo: yanmin-wu__EAO-SLAM
url: https://github.com/yanmin-wu/EAO-SLAM
commit: 3145e87
paper: "EAO-SLAM: Monocular Semi-Dense Object SLAM Based on Ensemble Data Association"
languages: C++ (MATLAB eval scripts, not run)
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/compat-launcher.sh, docker/patches/demo-fixes.patch, docker/demo/eao_demo.cc, docker/demo/CMakeLists.txt, docker/demo/run_demo.sh, docker/demo/evaluate.py
base_image: ubuntu:18.04
gpu_required: "no"
data: downloaded TUM RGB-D fr3_long_office_household (1.48 GB tgz); offline YOLO detections and ORB vocabulary bundled
demo: mono_tum-equivalent driver (eao_demo) runs the paper's Full demo (2585 frames) or one of the ablation modes headless in Xvfb, dumps the object map and keyframe trajectory, evaluate.py prints keyframe ATE (Sim3) vs TUM ground truth and the objects per COCO class
run_command: docker build -t osrr/yanmin-wu__eao-slam:demo . && docker run --rm --cpus=3 -v <data>:/data:ro osrr/yanmin-wu__eao-slam:demo
result: partial
result_detail: "Full (2 runs): 2557/2585 frames tracked, 192/202 KFs, loop closed, KF ATE 1.12/1.00 cm RMSE (Sim3, 21.5 m path), 37/48 objects kept; 405-frame ablation: EAO 15-16 / IoU 33 / NP 11 / NA 542 objects; RESULT: PASS; final Line3D++ 3D-line step skipped (heap corruption)"
fixes: "CMake 3.10 syntax; -include iostream/numeric via a CMake compiler launcher (std::iota, std::cout); CGAL_DONT_OVERRIDE_CMAKE_FLAGS=ON (CGAL 4.11 wiped -march=native/-fopenmp/-std=c++11/defines -> g2o ABI mismatch segfault); -march=native replaced by x86-64 and Eigen alignment capped at 16 B (Eigen 3.3+AVX segfault in Frame::operator=); patch: Shutdown() also stops the viewer (never returned), LocalMapping object functions take mMutexMapUpdate (race -> segfault in WhetherMergeTwoMapObjs), first-frame ground-truth lookup falls back to nearest pose (cv::gemm abort in Full mode), EAO_SKIP_LINE3DPP skips Line3D++ reconstruction + Summary (double free in get3DlineFromCluster); System::GetMap() for the object dump; OMP_NUM_THREADS=3"
image_size: 2.04 GB
build_minutes: 5
work_minutes: 100
date: "2026-12-17"
---

## Summary

EAO-SLAM (Wu, Zhang, Zhu, Feng, Coleman, Kerr, IROS 2020) is a monocular object SLAM built on ORB-SLAM2 and the
semi-dense mapping of *semidense-lines*. Offline YOLO detections (bundled in `data/yolo_txts.tar.gz`) are
associated with map objects by an ensemble of IoU, a non-parametric test (on object points) and a t-test (on object
centroids); object points are cleaned with an isolation forest, and objects get cuboids (size, yaw from line
alignment) or quadrics. The released code only runs the TUM RGB-D `fr3_long_office_household` sequence.

The replication builds it on Ubuntu 18.04 (OpenCV 3.2, Eigen 3.3, CGAL 4.11, Pangolin v0.5) and runs the paper's
`Full` demo and the README's ablation modes headless (viewers inside Xvfb). Getting it to run took four in-image
build fixes and a small patch for upstream bugs (viewer never stopped, a data race between Tracking and
LocalMapping, a ground-truth lookup that aborts when the initial frame has no exact timestamp match). The final
post-processing step, the Line3D++ 3D-line reconstruction of semidense-lines, still aborted with heap corruption and
is skipped by default. The object SLAM itself runs to the end. On the full sequence: 2557/2585 frames tracked,
1 loop closure, keyframe ATE 1.12 cm RMSE after Sim3 alignment, and 37 objects in the final map. The
data-association ablation on the 405-frame subset shows the paper's qualitative result: no association gives 542
objects, IoU only 33 (duplicate keyboards and monitors), NP only 11 (bottle, chair, mouse, monitor missing), and the
ensemble 15-16. The result is `partial` because the Line3D++ step was skipped and because the
paper's quantitative tables were not compared (the MATLAB eval scripts need data that is not available).

## Repository

- ORB-SLAM2 core in `src/` + `include/`; EAO additions in `src/Object.cc` (Object_2D / Object_Map, data
  association, iForest, cuboid/yaw), `src/Tracking.cc` (reads `data/yolo_txts/<ts>.txt`, step 7-10 object handling),
  `src/LocalMapping.cc` (object update/merge), `src/detect_3d_cuboid` and `src/line_detect` (from CubeSLAM).
- Semi-dense mapping, Line3D++ lines, EDLines and CARV modelling from semidense-lines
  (`ProbabilityMapping.cc`, `LineDetector.cc`, `Modeler.cc`, `src/CARV`, `Thirdparty/Line3Dpp`, prebuilt
  `Thirdparty/EDLines/*.a`, `Thirdparty/EDTest/*.a`).
- `Examples/Monocular/mono_tum <mode> <seq>`; modes `None|iForest|LineAndiForest|NA|IoU|NP|EAO` use
  `data/rgb_seq_pose.txt` (405 frames), `Full` uses `data/rgb_full_demo.txt` (2582 frames). `data/groundtruth.txt` is
  used only for the initial frame's pose (ground-plane alignment).
- `eval/*.m`: MATLAB point-cloud accuracy evaluation (needs ground-truth clouds that are not provided). Not run.
- No Dockerfile upstream. Tested upstream on Ubuntu 16.04, OpenCV 3.2/3.3, Eigen 3.2.1.

## Steps

All containers ran with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void` (CPU only, GPU not needed); builds use
`make -j3` (`JOBS=3` build-arg) and the demo sets `OMP_NUM_THREADS=3`.

1. Read README/CMake. `build.sh` builds DBoW2, g2o, Line3Dpp, then the main lib. Started the TUM download (1.48 GB,
   cvg.cit.tum.de, still online).
2. Dockerfile on `ubuntu:18.04` (apt OpenCV 3.2 has the C API that the prebuilt EDLines/EDTest libraries need),
   Pangolin v0.5 from GitHub.
   - `cmake -S/-B` is not supported by CMake 3.10 -> `mkdir build && cd build && cmake ..`.
   - `Line3Dpp/serialization.h: 'cout' is not a member of 'std'` and `box_proposal_detail.cpp: 'iota' was not
     declared` -> `-include iostream -include numeric`. Passing it in `CMAKE_CXX_FLAGS` had no effect on the main
     project: `UseCGAL.cmake` (CGAL 4.11) *replaces* `CMAKE_CXX_FLAGS`. Solved with a CMake compiler launcher
     (`docker/compat-launcher.sh`).
3. First run: `Segmentation fault` right after `New Map created`; gdb: `g2o::BaseVertex<6,SE3Quat>::push()` in the
   first global BA. Cause: CGAL had also dropped `-march=native -fopenmp -std=c++11` and the CARV defines from the main
   library, so libORB_SLAM2 (SSE, 16 B Eigen alignment) and libg2o (`-march=native`, AVX, 32 B) disagreed on the
   object layout. Fixed with `-DCGAL_DONT_OVERRIDE_CMAKE_FLAGS=ON`.
4. Next: segfault in `ORB_SLAM2::Frame::operator=`. This is the usual Eigen 3.3 + AVX problem: Eigen expects 32 B
   aligned members that `new Frame`/`Tracking` do not get. The code was tested with Eigen 3.2, which has no AVX
   alignment. The launcher now appends `-march=x86-64 -mtune=generic -DEIGEN_MAX_ALIGN_BYTES=16
   -DEIGEN_MAX_STATIC_ALIGN_BYTES=16` to every C++ compile, which also makes the image portable.
5. Tracking then ran through the 405 frames. Upstream `System::Shutdown()` waits for the viewer, but
   `mpViewer->RequestFinish()` is commented out, so `mono_tum` never returns. `docker/patches/demo-fixes.patch`
   re-enables it, applied inside the image only.
6. At shutdown: `double free or corruption (out)` in `L3DPP::Line3D::get3DlineFromCluster` (Line3D++ clustering,
   called from `ProbabilityMapping::Run` after the sequence). It happens with OMP 1 or 3 threads and with Line3Dpp at
   -O0, and gdb shows the free of a 3x18 `MatrixXd`. An ASan-instrumented libline3Dpp (LD_PRELOAD) did not report
   anything, so the corruption probably comes from the uninstrumented main library. Not fixed within the time box.
   The patch adds `EAO_SKIP_LINE3DPP` (set by default in `run_demo.sh`), which skips `RunLine3Dpp` and the
   `LineDetector::Summary()` that reads its timings (it segfaulted on the empty vector). The semi-dense point cloud,
   EDLines fitting and CARV modelling still run.
7. Intermittent segfault in `Object_Map::WhetherMergeTwoMapObjs` (`_Rb_tree_increment`). LocalMapping iterates
   `mReObj` while Tracking erases and inserts in it during data association. Tracking holds `mpMap->mMutexMapUpdate`
   for the whole `Track()`, so the patch makes the three LocalMapping object functions (`UpdateObject`,
   `MergePotentialAssObjs`, `WhetherOverlapObject`) take that lock too.
8. `docker/demo/eao_demo.cc` uses the same loop as `mono_tum`, with output to `$EAO_OUT_DIR`. After `Shutdown()` it
   writes `KeyFrameTrajectory.txt` and `objects.txt` (objects that pass the viewer's filter: at least 5 observations,
   at least 10 points, not erased). This uses `System::GetMap()`, which the patch adds. `evaluate.py` gives Umeyama
   Sim3 ATE vs `data/groundtruth.txt` and the objects with COCO names. `EAO` mode -> PASS.
9. `Full` mode: `OpenCV Error: Assertion failed (type == B.type() ...) in gemm`. The ground-truth pose is looked up by
   the timestamp truncated to 1/100 s. A frame without an exact match gets a `zeros(4,4,CV_8UC1)` pose, and when such
   a frame becomes the initial frame, the ground-plane alignment multiplies a CV_8U matrix with a float matrix. In
   Full mode the first frames even precede the ground truth. The patch falls back to the nearest ground-truth row.
   Full then completed.
10. The image sets `ENV OMP_NUM_THREADS=3`: `nproc` reports 16 under `--cpus=3`, and the oversubscribed semi-dense
    mapping made the EAO run exceed 170 s. The image runs as non-root user `eao` (uid 1000).

## Result

Full demo (`docker run --rm --cpus=3 -v <data>:/data:ro osrr/yanmin-wu__eao-slam:demo`, 5.5 min):

```
[demo] mode Full, frames 2585 from ./data/rgb_full_demo.txt
New Map created with 160 points
Loop detected!
[demo] median tracking time: 0.0453597 s, mean: 0.0459718 s
[demo] frames with a pose: 2557/2585
[demo] keyframes: 192, map points: 8408
[demo] object candidates: 400, objects kept in map: 37
[demo] ATE (Sim3-aligned keyframes, 191 matched): RMSE 0.0112 m, max 0.0218 m, GT path length 21.48 m, scale 2.559
[demo] objects in map: 37  book=6, bottle=10, cell_phone=1, chair=4, cup=3, keyboard=2, mouse=1, oven=1, refrigerator=1, remote=1, scissors=1, spoon=2, teddy_bear=1, tvmonitor=2, vase=1
[demo]   obj  0 chair        obs=667 pts= 125 center=(-0.90,+1.96,+1.24) size=(0.23,0.17,0.30)
[demo]   obj 12 teddy_bear   obs=304 pts= 278 center=(-1.02,+1.22,+1.36) size=(0.13,0.15,0.16)
[demo]   obj 15 keyboard     obs=401 pts= 134 center=(-0.52,+1.42,+1.33) size=(0.18,0.06,0.01)
[demo]   obj 18 tvmonitor    obs=471 pts= 179 center=(-0.98,+1.53,+1.41) size=(0.32,0.17,0.18)
...
[demo] RESULT: PASS
```

A second Full run with the final image and its default command (no extra `-e`) took 6 min: 2557/2585 frames
tracked, 202 keyframes, ATE 1.00 cm RMSE (max 2.23 cm), 401 candidates, 48 objects (16 bottles, 6 books, 4 chairs,
4 mice, 3 cups, 3 spoons, 2 monitors, 2 keyboards, ...), `[demo] RESULT: PASS`. The object count varies between runs
because the threads and real-time playback are nondeterministic.

Ablation modes on the 405-frame subset (`run_demo.sh <mode>`, about 1 min each):

| mode | object candidates | objects kept | classes | KF ATE RMSE |
|---|---|---|---|---|
| NA (no association) | - | 542 | book 275, keyboard 179, cell_phone 27, tvmonitor 23, ... | 1.12 cm |
| IoU only | 286 | 33 | book 11, keyboard 7, tvmonitor 5, bottle 4, mouse 4, ... | 0.86 cm |
| NP only | 1362 | 11 | book 7, keyboard 3, refrigerator 1 | 1.48 cm |
| EAO (ensemble) | 114 | 16 | book 5, keyboard 2, mouse 2, tvmonitor 2, cell_phone 2, bottle, chair, refrigerator | 0.72 cm |
| LineAndiForest | 120 | 15 | as EAO | 0.67 cm |

The scene has 2 monitors and 2 keyboards. IoU duplicates them, NP loses most classes, and EAO recovers them. This
matches the paper's qualitative data-association figure. Object sizes and centres are in SLAM units. The world frame
is set by the first frame's ground-truth pose, and the Sim3 scale to metric is about 2.2-2.6. Runs vary slightly,
because the threads and real-time playback are nondeterministic: a second EAO run gave 15 objects and 0.63 cm.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/yanmin-wu__EAO-SLAM.git
cd yanmin-wu__EAO-SLAM
wget https://cvg.cit.tum.de/rgbd/dataset/freiburg3/rgbd_dataset_freiburg3_long_office_household.tgz
mkdir -p <data> && tar xzf rgbd_dataset_freiburg3_long_office_household.tgz -C <data>
docker build -t osrr/yanmin-wu__eao-slam:demo .                         # ~5 min with 3 jobs
docker run --rm --cpus=3 -v <data>:/data:ro osrr/yanmin-wu__eao-slam:demo   # Full demo, ~6 min
docker run --rm --cpus=3 -v <data>:/data:ro osrr/yanmin-wu__eao-slam:demo ./docker/demo/run_demo.sh EAO   # or IoU, NP, NA, None, iForest, LineAndiForest
# keep outputs: add -v <out>:/out -e EAO_OUT_DIR=/out (writable by uid 1000)
# try the Line3D++ step anyway: add -e EAO_SKIP_LINE3DPP=0
```

## Limitations / notes

- The Line3D++ 3D-line reconstruction (semidense-lines post-processing, run after the sequence) aborts with heap
  corruption in this build and is skipped by default. Root cause not found: ASan on libline3Dpp alone reported nothing.
  Object SLAM, semi-dense points, EDLines fitting and CARV modelling are not affected.
- Four upstream bugs are patched in the image only (`docker/patches/demo-fixes.patch`): viewer never finished, a
  Tracking/LocalMapping race on object maps, a ground-truth lookup abort, and `Summary()` on empty timings. The
  SLAM and association algorithms are not changed, but two fixes change behaviour: LocalMapping now takes the
  map-update lock while merging objects, and the ground-truth fallback can give the initial frame a ground-truth pose up to about 60 ms
  away, where upstream would have aborted.
- `-march=native` is replaced by generic x86-64 code and Eigen's alignment is capped at 16 B. This is equivalent to
  the Eigen 3.2 that the authors used, but runtime numbers may differ slightly from a native build.
- No quantitative comparison with the paper's tables: the MATLAB evaluation (`eval/`) needs ground-truth point clouds
  that are not distributed, and the paper reports object counts and visual results rather than this ATE.
- The offline YOLO detections are bundled; online YOLO is not part of the release.
- Headless only: Pangolin and OpenCV windows render into Xvfb (Mesa llvmpipe). With X11 forwarding the interactive
  viewer works with `mono_tum` (see the Dockerfile header).

## Reviewer note (2026-12-17)

Partial is correct: the object SLAM and the README ablation modes run end to end on TUM fr3_long_office_household, but no number from the paper's tables was compared (its MATLAB evaluation needs ground-truth object point clouds that are not distributed), and the final Line3D++ 3D-line step is skipped by default because of a heap corruption whose root cause was not found. The ablation ordering (NA 542 >> IoU 33 > EAO 15-16 > NP 11 objects) is a qualitative match only. Verified in the source: src/System.cc line 318 has `//mpViewer->RequestFinish();` commented out while the shutdown loop waits on `mpViewer->isFinished()`, so Shutdown never returns; README states testing with Eigen 3.2.1, consistent with the 16-byte alignment cap. The ground-truth nearest-pose fallback and the map-update lock in LocalMapping are behaviour changes in the patch, not just build fixes.
