# Reconstruct3D — Architecture and Implementation Plan

- Status: planning artifact. No source files were changed.
- Repo: `/home/moinshaikh/CLionProjects/Reconstruct3D`
- Date: 2026-12-28
- Audience: the implementation-capable agent that will execute this plan.

## 1. Goal and non-goals

Goal: turn a recorded video (or, later, a webcam) into a camera trajectory, a sparse point cloud, and a dense mesh. The sparse tracking, triangulation, and bundle adjustment are Reconstruct3D's own code. COLMAP is the reference/baseline and, for the first dense version, the depth source. The project ends with a GUI, a reproducible command, a COLMAP comparison, and a benchmark on the Quadro T600.

Non-goals for v1:

- Lidar/depth sensors.
- Stereo rigs or multi-camera arrays. One passive camera.
- Neural MVS, learned depth, or photometric dense optimization.
- Global SLAM drift correction beyond the configured bundle-adjustment window.
- Real-time dense reconstruction on the T600. Dense is batch/on-demand.

A single camera recovers shape up to scale. Metric scale must come from a calibration target or a known object dimension. If neither is available, report the reconstruction as metric-unknown rather than silently inventing a scale.

## 2. Current repo state (verified)

- `CMakeLists.txt` currently defines one executable, `Reconstruct3D`, which contains `main.cpp`, doctest, and `include/core/types.h`. It links `colmap::colmap`, `Open3D::Open3D`, and OpenCV. It has a redundant POST_BUILD resource copy and a configure-time `file(COPY ...)` into `external/open3d/lib/resources`.
- `main.cpp` still contains a doctest `TEST_CASE` that calls `gui::Application::Initialize()` and `app.Run()`. That test must not run the GUI. The GUI also belongs in its own executable, not in the doctest binary.
- `include/core/types.h` has only `Frame`, `Keyframe`, `MapPoint`, and `MediaType`. `Keyframe` stores keypoints/descriptors and point ids; `MapPoint` has no observation list. `Snapshot`, `Observation`, `CameraModel`, `Config`, `ScaleReference`, and result/report types are not defined yet.
- `include/io` is empty; `src` has no files. The pipeline is documented, not implemented.
- There is no checked-in `gui/main.cpp` and no `Reconstruct3DGui` target in the current `CMakeLists.txt`, even though `cmake-build-debug/Reconstruct3DGui` exists from an earlier configuration. Treat that binary as stale until rebuilt from the current tree.
- Vendored Open3D is 0.20.0. Its resources are in `external/open3d/share/resources` and, after the earlier fix, `external/open3d/lib/resources`. The GUI searches relative to `libOpen3D.so`, not the executable, so the copy must land in `external/open3d/lib/resources`.
- Checked-in CMake requires 3.28. The project document mentions CMake 4.2. Reconcile this before the first clean build; use the installed CMake version unless 4.2 is actually required.
- Build type in `cmake-build-debug` is Debug. Benchmark runs should use a separate Release build.

## 3. Decisions locked by this plan

| Topic | Decision | Fallback / note |
|---|---|---|
| Delivery | GUI is the primary app. A thin headless CLI remains for benchmarks/CI. | Do not build a second full UI. CLI prints progress and writes outputs. |
| Cameras | One passive camera. No stereo rig. | Keep the code camera-model aware so a second camera is an extension, not a rewrite. |
| Scale | Checkerboard target with known square size, or a known object dimension. Estimate scale with Umeyama/Procrustes between reconstructed and known geometry. | If no reference is available, report metric scale as unknown; output shape in arbitrary units. |
| Sparse pipeline | Own code: OpenCV features/matching/geometry, Eigen transforms, Ceres bundle adjustment. | COLMAP is comparison only, not inside the real-time tracking loop. |
| Dense v1 | COLMAP dense stereo supplies depth/fused data; Open3D TSDF integrates and marching cubes extracts the mesh. | If per-pixel depth maps are unavailable, use COLMAP fused cloud plus a Open3D surface reconstruction fallback; TSDF remains the target. |
| Dense later | Own depth/MVS is a later milestone. | The architecture must isolate a `DepthSource` seam so this swap does not touch the GUI or output code. |
| Trajectory | TUM is canonical: `timestamp tx ty tz qx qy qz qw`, camera pose in world. CSV export also. | TUM is readable by Open3D/evo and keeps the output comparable to COLMAP. |
| Threading | GUI main thread never blocks. Capture, tracker, backend, and output workers feed a snapshot. | Use an atomic stop flag, sequence/version numbers, and joins on shutdown. |
| Tests | doctest for pipeline and geometry. No GUI in doctest. | GUI smoke test is manual or `xvfb-run`; it does not block CI. |
| Dependencies | Vendored Open3D 0.20.0; system or vcpkg for OpenCV/COLMAP/Ceres/Eigen; CUDA 12.6 for COLMAP dense. | Do not silently mix package managers. Choose and document one for OpenCV/COLMAP/Ceres/Eigen. |

## 4. System architecture

### 4.1 Data flow

```
Video / webcam
   -> Capture thread (VideoCapture/V4L2, bounded queue)
   -> Frame {id, timestamp, image, rect}
   -> Tracker thread:
        undistort -> detect features -> match to last keyframe
        -> essential matrix/RANSAC -> recoverPose -> keyframe decision
        -> triangulate -> write Map store (mutex)
   -> Map store: keyframes, points, observations, calibration, scale
        -> snapshot (immutable copy) -> Backend thread (Ceres BA on a window)
        -> snapshot -> Dense/Output thread (COLMAP depth / TSDF / mesh / files)
   -> GUI main thread: controls, status, 3D scene, reads snapshots
        -> Application::PostToMainThread for all GUI updates

COLMAP runs separately as reference/baseline and as the v1 dense depth source.
```

The important separation: tracking stays online and only writes the map; optimization and dense work read a snapshot and never block capture. The GUI never runs reconstruction on its own thread.

### 4.2 Threads

| Thread | Work | Writes | Rule |
|---|---|---|---|
| GUI (main) | Open3D window, controls, status, scene | Scene/UI only | Never blocks. Worker results arrive via snapshot or `Application::PostToMainThread`. |
| Capture | VideoCapture/V4L2, frame queue | Frame queue | Bounded queue. Live source drops the oldest frame when behind. |
| Tracker | Undistort through triangulation, keyframe logic | Map store | Only writer of new keyframes/points, under a mutex. |
| Backend | Ceres BA on a copy of the keyframe window | Refined poses/points | No mutex held during the solve. Use a version/epoch to discard stale writes. |
| Dense/Output | COLMAP depth, TSDF, mesh, PLY/OBJ/TUM/report | Files | Reads a snapshot. Runs at the end or on demand. |

### 4.3 Map store and snapshot contract

- `Map`: keyframes, map points, observations/tracks, calibration, scale reference.
- `Snapshot`: immutable copy of the data a reader needs. Readers (GUI, dense, output) hold a `shared_ptr<const Snapshot>` and do not take the writer mutex after the copy.
- Writers: tracker adds keyframes/points; backend writes refined poses/points. Both mutate the map under a lock.
- Use copy-on-write or a short `std::shared_mutex` critical section for the snapshot copy. Avoid holding the mutex during Ceres or dense work.
- Every map write gets a sequence number. A late backend result from an older window must not overwrite newer tracking state.
- `Keyframe` should carry its pose and observations. `MapPoint` should carry position, color, and the observations that see it (keyframe id, pixel, optionally valid flag). The current `pointIds` alone is not enough for BA and residual computation.
- Snapshot should include calibration, image size, scale/reference info, and enough metadata for the GUI and exporters.

### 4.4 Data model (proposed)

```text
Frame       { id, timestamp, image, rect, valid_mask? }
Keyframe    { id, T_wc, keypoints, descriptors, observations }
MapPoint    { id, position, color, observations }
Observation { keyframe_id, pixel (u,v), maybe depth/valid }
CameraModel { K, distortion, image_size, model_name, board/target info }
Snapshot    { version, keyframes, points, calibration, scale, metadata }
Config      { input path, calibration path, feature type, thresholds, window size,
              dense settings, output paths, scale reference }
ReconstructionResult { sparse cloud, mesh, trajectory, report, timings }
```

The exact structs can evolve, but the split between mutable map and immutable snapshot is the contract.

## 5. Pipeline, step by step

| # | Input -> Output | When | Library | Math / notes |
|---|---|---|---|---|
| 1 | `camera_params.yml` -> K, distortion, undistortion maps | Startup / calibration | OpenCV `FileStorage`, `calibrateCamera`, `initUndistortRectifyMap` | Checkerboard 9x6, 25 mm squares in the current plan. Reprojection RMS is the quality gate. |
| 2 | Video/webcam -> `Frame` | Per frame | OpenCV `VideoCapture` (FFmpeg/V4L2) | Timestamp, frame id, bounded queue. Live drops oldest when behind. |
| 3 | Frame + maps -> corrected image | Per frame | OpenCV `remap` | Undistort to a consistent pinhole representation. Keep a valid mask/borders; undistorted edges are less reliable. |
| 4 | Image -> keypoints, descriptors | Per frame / keyframe | OpenCV SIFT or ORB | SIFT for accuracy, ORB for speed behind a config flag. |
| 5 | Two descriptor sets -> matched pixel pairs | Per frame/keyframe | OpenCV BFMatcher/FLANN; Hamming for ORB, L2 for SIFT | Lowe ratio test; optional geometric verification. |
| 6 | Matches + K -> E, R, t direction | Per pair/keyframe | OpenCV `findEssentialMat` (five-point + RANSAC), `recoverPose` | Epipolar constraint `x'^T E x = 0`, `E = [t]x R`. Four pose candidates; keep cheirality-consistent one. Translation is unscaled. |
| 7 | Motion/parallax -> keyframe or not | Per frame | Own rule | Motion angle and parallax since last keyframe. Tune on the clip; log thresholds. |
| 8 | Matches + two poses -> 3D points | Per keyframe pair | OpenCV `triangulatePoints` (DLT) | Solve `A X = 0` with SVD; check points in front of both cameras and low reprojection error. |
| 9 | New keyframes/poses/points -> updated map | Per keyframe | Own map store, mutex | Tracker and backend are the only writers. Snapshot for readers. |
| 10 | Keyframe window copy -> refined poses/points | Batched / window | Ceres 2.2.0 + Eigen, SuiteSparse | Bundle adjustment; Levenberg–Marquardt with Schur complement. |
| 11 | Keyframes + depth -> TSDF volume, mesh | Batch / on demand | Open3D 0.20.0 `TSDFVolume`, marching cubes | Depth source is COLMAP in v1; own MVS later. |
| 12 | Map snapshot + mesh -> PLY/OBJ, trajectory, viewer | End / on demand | Open3D io + GUI, OpenCV `FileStorage` | Snapshot-based, so drawing never blocks tracking. TUM trajectory. |

### 5.1 Calibration

- Use a planar target with known 3D coordinates in meters. The current plan is a 9x6 checkerboard with 25 mm squares.
- `calibrateCamera` estimates K, distortion, and board poses. Reject bad views; report RMS reprojection error and per-view errors.
- Save K, distortion model, image size, board size, square size, and RMS to `camera_params.yml` via `FileStorage`.
- Decide one representation: either keep distorted images and use the distortion model, or undistort and use the new rectified K. The current plan says undistort. If undistorting, apply the new K/valid mask consistently to tracking, COLMAP input, and dense depth; do not mix distorted and undistorted intrinsics.
- Check: reload the YAML, undistort a known image, and verify the calibration round trip and reasonable RMS.

### 5.2 Capture and undistortion

- `VideoCapture` for files; V4L2 backend for webcams. A live source uses a bounded queue and drops the oldest frame when tracking lags.
- Read timestamps from the container when available; otherwise synthesize from FPS. The trajectory uses the same timestamps.
- Undistort with `initUndistortRectifyMap` + `remap`. Store the maps per resolution to avoid recomputation. Track valid pixels/edges; do not treat undistorted border pixels as trustworthy.

### 5.3 Features, matching, motion, keyframes

- SIFT: float descriptors, L2, better accuracy for a first reconstruction. ORB: Hamming, faster, more sensitive to scale/rotation/blur. Make the choice configurable; default SIFT for the benchmark, ORB for a speed test.
- Matching: brute-force or FLANN depending on descriptor type. Ratio test rejects ambiguous matches. Add a simple geometric check (e.g., essential matrix inliers) before triangulation.
- Essential matrix: five-point RANSAC. `recoverPose` returns R, t, and inliers. Use a RANSAC threshold and confidence appropriate to the resolution; log inlier count. Translation direction is recovered, but its scale is not.
- Keyframe rule: create a keyframe on sufficient rotation/translation or parallax since the last keyframe, and when the map/track quality needs a new view. Starting values are tunable; log the actual motion/parallax so the rule can be evaluated. Avoid a rule that creates a keyframe every frame or never.

### 5.4 Triangulation and map points

- Triangulate inliers with the two camera projections. Use DLT/SVD or `cv::triangulatePoints`.
- Discard points behind either camera (cheirality), with high reprojection error, or with insufficient parallax.
- Store each point with its observations (keyframe id, pixel). Later observations can be added as tracking proceeds; BA uses all available observations.
- A track should survive bad frames. Use a minimum view count and temporal consistency, not just the first pair.

### 5.5 Bundle adjustment (heaviest sparse math)

For every observation of point `j` in camera `i`:

```text
x_ij = pi(K, R_i, t_i, X_j)          # projection, including distortion if used
e_ij = observed_ij - x_ij            # 2 residuals per observation
minimize  sum_ij rho(||e_ij||^2)     # rho: robust loss, e.g. Huber/Cauchy
```

Levenberg–Marquardt solves, per iteration:

```text
(J^T J + lambda I) delta = -J^T e
```

`J` is large but sparse: each residual touches one camera and one point. Ceres uses a Schur complement to eliminate the 3D point blocks and solve the smaller camera system with a sparse Cholesky/SuiteSparse solver. Parameterize poses as rotation (quaternion/Eigen) plus translation; points as 3-vectors. Fix the gauge (for example, hold the first camera fixed) to remove the similarity ambiguity; scale is fixed separately by the calibration target or reported unknown.

Practical design:

- Optimize a sliding window of recent keyframes plus the points observed by them, then run a global refinement at the end.
- Use a robust loss to down-weight outliers from matching/undistortion.
- Record mean/median reprojection error before and after, inlier count, iterations, convergence status, and runtime.
- Check: synthetic cameras/points with known poses should recover them; noisy real data should reduce training reprojection error without exploding the window.

### 5.6 Dense reconstruction and mesh (heaviest per-pixel math)

The dense step is the bottleneck: cost scales with pixels x depth hypotheses x views x window size. COLMAP's PatchMatch-style MVS is the practical v1 choice on the T600.

- v1 depth source: COLMAP dense stereo (`patch_match_stereo`, fusion, and mesh steps or the equivalent commands for the installed version). Use reduced resolution and monitor VRAM; the T600 has about 4 GB.
- Feed depth/maps into Open3D `TSDFVolume`. The TSDF update is a weighted average of signed distances:

```text
D_new = (W*D + w*d) / (W+w)
W_new = W + w
```

with a truncation band and weight per observation. Then extract the mesh with marching cubes. Optional smoothing/cleanup.
- If COLMAP does not expose per-pixel depth maps in a usable form, use the fused point cloud and an Open3D surface reconstruction fallback. Keep this behind a `DepthSource` seam so own MVS can replace it later.
- Own dense later: PatchMatch-style multi-view cost or a variational energy. The per-pixel cost is often `cost(d) = 1 - NCC(patch_A, warp(patch_B, d))`, followed by cross-view consistency. Variational methods minimize a data term plus a smoothness term. This is out of scope for v1.
- Check: mesh covers the static scene, has no obvious holes/floaters, and is visually aligned with the point cloud. Record voxel size, depth range, resolution, runtime, and GPU memory.

### 5.7 Scale and metric output

- A monocular reconstruction is up to scale. Use the calibration target's known 3D geometry (or a known object dimension) to estimate a similarity transform between reconstructed and model points with Umeyama/Procrustes; the scale factor is the metric scale.
- Apply the scale to points, mesh, and trajectory consistently. If the target is not visible/identified, output metric-unknown and require an explicit scale input for a metric result.
- Report the method and the reference measurement in the README/results. Do not claim metric scale without a reference.

### 5.8 Output and GUI

- Outputs: sparse PLY, dense mesh PLY/OBJ, camera trajectory TUM (and CSV), and a report (JSON/CSV) with runtime, frame/keyframe/point/mesh counts, reprojection error before/after, scale/reference, settings, and environment notes.
- Open3D io writes PLY/OBJ. OpenCV `FileStorage` can write calibration/report metadata; use a clear schema.
- GUI: Open3D `visualization::gui` window with a `SceneWidget`/Open3DScene for point cloud, mesh, and camera path (`LineSet` or equivalent). Side panel controls; bottom status/progress.
- The GUI reads snapshots and never blocks. Worker completion is marshalled to the main thread. Export actions run on a worker and post completion.

## 6. Library usage by module

| Problem | Library | Own code |
|---|---|---|
| Camera calibration | OpenCV `calibrateCamera`, `FileStorage` | Calibration target model, YAML schema, quality checks |
| Frame source | OpenCV `VideoCapture` (FFmpeg/V4L2) | Capture class, bounded queue, live drop-oldest logic |
| Undistortion | OpenCV `initUndistortRectifyMap`, `remap` | Calibration loader, valid mask, resolution handling |
| Features | OpenCV SIFT/ORB | Feature policy, filtering, keyframe feature storage |
| Matching | OpenCV BFMatcher/FLANN | Ratio test, outlier filtering, match bookkeeping |
| Motion | OpenCV `findEssentialMat`, `recoverPose` | Keyframe rule, RANSAC threshold policy, inlier diagnostics |
| Triangulation | OpenCV `triangulatePoints` | Cheirality/reprojection/visibility filters, track management |
| Poses/transforms | Eigen 5.x | Transform helpers, snapshots, scale/Procrustes |
| Bundle adjustment | Ceres 2.2.0 + Eigen, SuiteSparse | Residuals, parameter blocks, robust loss, window/gauge, metrics |
| Dense depth (v1) | COLMAP (CUDA) | Workspace preparation, invocation, depth/map handoff |
| TSDF/mesh | Open3D 0.20.0 | Integration settings, truncation, mesh cleanup, DepthSource seam |
| GUI/viewer | Open3D `visualization::gui`/`rendering` | Layout, controls, threading, scene updates, export actions |
| File output | Open3D io, OpenCV `FileStorage` | PLY/OBJ/TUM/CSV/JSON writers, report schema |
| Tests | doctest | Unit/integration tests, synthetic two-view/BA/TSDF cases |
| Build | CMake, vcpkg (optional), CUDA 12.6 | Targets, resource copy, version pins, build/run commands |

Heavy work, ranked:

1. Dense MVS / TSDF-heavy processing: GPU, highest per-pixel cost. v1 uses COLMAP; TSDF in Open3D.
2. Bundle adjustment: CPU, Ceres, large sparse Jacobians; high cost but windowed.
3. Matching/RANSAC/essential matrix: CPU, OpenCV; moderate, scales with features/iterations.
4. Triangulation, pose recovery, TSDF averaging per item: cheap per item, heavy in total over many points/voxels.

## 7. GUI design

- Window: ~1280x800 or larger. Left/top: 3D `SceneWidget` with `Open3DScene`. Right: control panel. Bottom: status label/progress.
- Controls: open video/image sequence; calibration file; feature type (SIFT/ORB); keyframe threshold slider (or numeric); Run; Stop; toggle points/mesh/trajectory; export PLY/OBJ/TUM; clear/reset. Use Open3D `gui::Button`, `Label`, `Slider`, `Checkbox`, `Combobox`, and file dialog widgets; verify exact names against the 0.20 examples because APIs drift.
- Run starts a worker (capture/tracking/dense) with a copy of the config. The GUI stays responsive. Progress/status come from a thread-safe status object or snapshot. All scene/UI updates happen on the main thread, via `Application::PostToMainThread`.
- Stop sets an atomic flag; workers check it and exit; the GUI joins threads with a timeout and reports if a thread does not stop cleanly.
- Viewer contents: sparse cloud, dense mesh, camera path, optional original frames/keypoints. Use materials/shaders appropriate for the data. Update geometry on the main thread; do not call rendering APIs from workers.
- Resource path: copy `external/open3d/share/resources` to `external/open3d/lib/resources` at configure time. Open3D 0.20 searches relative to the library (`lib/resources`, etc.), not the executable. Add a startup check/log for the resource directory and a clear error if it is missing.
- Separate executables: `Reconstruct3DGui` for the app; `Reconstruct3DTest` for doctest. Remove the GUI `TEST_CASE` from `main.cpp`/the test binary. A GUI smoke test may use `xvfb-run` in CI, but it must not be part of the normal pipeline test target.
- Current mismatch: the checked-in CMake has no GUI target and `gui/main.cpp` is absent. Create them, rebuild from source, and verify the window opens before building features on top.

## 8. Build and dependencies

- C++20, CMake >= 3.28 as checked in; reconcile with the documented CMake 4.2. Use one build type per purpose: Debug for tests, Release for benchmarks.
- Vendored Open3D 0.20.0; set `Open3D_DIR` to `external/open3d/lib/cmake/Open3D`. Copy resources to `external/open3d/lib/resources` at configure time.
- OpenCV via `find_package(OpenCV CONFIG)`; COLMAP via `find_package(colmap CONFIG)`; Ceres/Eigen via COLMAP/vcpkg/system. CUDA 12.6 and nvcc for COLMAP dense; T600 compute capability 7.5.
- Do not silently mix vcpkg and system packages. If vcpkg is adopted, use a manifest and pin versions; otherwise document the system packages and versions actually used.
- Proposed targets: `Reconstruct3DCore` (library, no GUI), `Reconstruct3DTest` (doctest), `Reconstruct3DGui` (app), optional `Reconstruct3DCli` (headless), and `camera_calib` (calibration tool).
- Proposed source layout: `include/core`, `include/calibration`, `include/tracking`, `include/optimization`, `include/dense`, `include/io`, matching `src`, plus `gui/main.cpp` and `tests/`. Keep types in `include/core/types.h` or split as the code grows.
- Build commands: configure, build the GUI and test targets separately, run tests, run the GUI, run the headless benchmark. Clean rebuild when targets/resources change; the current build directory contains stale artifacts.

## 9. Milestones

Each milestone ends with a doctest and a check on a short clip where applicable.

1. **Cleanup and GUI skeleton.** Remove the GUI doctest case, create `gui/main.cpp` and `Reconstruct3DGui`, add a proper test target, fix the resource copy, verify the window opens and `echo $DISPLAY` is available. Check: GUI launches without the resource error; doctest passes without opening a window; clean build works.
2. **Calibration.** Build `camera_calib` or a calibration path; run on the checkerboard; write `camera_params.yml`; check RMS, reload, and undistort/valid mask. Check: calibration loads back, RMS is acceptable, and the representation (distorted vs undistorted) is consistent.
3. **Two-view motion and triangulation.** Match two frames, estimate E/R/t, recover pose, triangulate inliers, filter cheirality/reprojection. Check: high inlier count, rotation close to known/expected motion, most points in front of both cameras; export a debug PLY. Use synthetic two-view data first, then a real clip.
4. **Tracking loop.** Implement steps 3-9, map store, keyframe rule, and sparse output. Check: run on a 30-frame clip; camera path is smooth, point count is reasonable, no crashes, and the map can be exported. Measure drift and failures.
5. **Bundle adjustment.** Add Ceres residuals, window, robust loss, gauge, and metrics. Check: mean/median reprojection error decreases after refinement on the test set; convergence and runtime are recorded; synthetic recovery passes.
6. **GUI viewer with real data.** Load sparse/mesh/trajectory snapshots, add controls, background thread, progress, export. Check: window stays responsive while running; Run/Stop/export work; no GUI in doctest; resources load.
7. **Dense and mesh.** COLMAP dense on the clip, depth/fused handoff, Open3D TSDF, marching cubes, mesh cleanup. Check: mesh covers the static scene, aligns with the cloud, and runtime/VRAM are recorded. Monitor `nvidia-smi`; if depth maps are unavailable, use the documented fallback and note it.
8. **COLMAP baseline.** Run COLMAP automatic reconstruction on the same clip; compare path, points, and mesh; use the same output formats and metrics. Check: a reproducible comparison table and a written explanation of differences (scale, settings, depth source, sparsity).
9. **Benchmark and README.** Record runtime/memory on the T600 with exact resolution/fps/settings; write the README with architecture, build, usage, results, comparison, limitations (single camera/scale, dense source, hardware), and a short demo. Check: one command produces the outputs; the README is reproducible; the demo shows the GUI and results.

## 10. Validation plan

- Unit/synthetic:
  - Calibration round trip: known K/distortion, synthetic images, calibration recovers reasonable parameters; YAML reload.
  - Two-view: known R/t/points, `recoverPose` and triangulation recover geometry; cheirality rejects behind-camera points.
  - BA: synthetic noisy observations; error decreases and parameters recover; gauge/scale behavior is explicit.
  - TSDF: synthetic depth maps of a plane/box; check signed distances and extracted surface approximately.
  - Snapshot/thread test: writer/reader stress, stale backend result discarded, stop/join clean.
- Integration:
  - Extract ~30 frames from a short clip with ffmpeg; run the own pipeline and COLMAP on the same frames.
  - Check camera path smoothness, point/mesh counts, reprojection error before/after BA, mesh coverage, and scale.
  - During dense, watch `nvidia-smi` to confirm GPU use and stay within ~4 GB.
  - Compare against COLMAP with the same metrics and settings; report differences honestly.
- GUI:
  - Launch, open inputs, Run, observe progress, Stop, export, reopen. Check no frozen UI and no resource error.
  - Use `xvfb-run` for an automated smoke check if CI has no display; do not put `app.Run()` in doctest.
- Performance:
  - Record, do not invent targets: per-frame tracking time, BA time, dense time, peak memory, GPU memory, output sizes. Run at 640x480 or 960x540 and a short clip first; state the settings.

## 11. Risks and failure modes

| Risk | Mitigation |
|---|---|
| GUI in doctest / no display in CI | Separate GUI executable; doctest has no `app.Run()`; use `xvfb-run` for a separate smoke test. |
| Open3D resource path regression | Configure-time copy to `external/open3d/lib/resources`; startup check/log; document that the executable is not the search root. |
| Stale binary/current CMake mismatch | Clean rebuild; verify `gui/main.cpp` and the GUI target exist; compare build targets before running. |
| Scale ambiguity | Checkerboard/known object; Umeyama scale; report metric-unknown otherwise. Never silently assume units. |
| Dense depth/VRAM limits | COLMAP dense at reduced resolution; monitor `nvidia-smi`; fallback to fused cloud/surface reconstruction; own MVS later. |
| Thread races/stale updates | Immutable snapshots, sequence/version numbers, copy-on-write, no mutex during Ceres/dense, clean stop/join. |
| Undistortion borders/representation mismatch | Valid mask/crop, one consistent K/distortion representation, consistent inputs to tracking/COLMAP/dense. |
| Ceres gauge/window/convergence | Fix the first camera/gauge, configurable window, robust loss, convergence checks, before/after metrics. |
| Open3D API/version drift | Pin 0.20.0; check headers/examples; verify GUI class names before using them. |
| Data quality: motion blur, low texture, dynamic objects, insufficient parallax | Static scene for the first demo; log/inspect matches and inliers; tune thresholds; document limitations. |
| Build/package mixing | One package manager per dependency set; pin versions; document the exact build. |

## 12. Open questions and kickoff inputs

Resolved by this plan: GUI primary, one camera, sparse own/COLMAP baseline, dense COLMAP v1, TUM trajectory, GUI separate from tests, scale via reference with unknown fallback.

Still needed from the user or an explicit fixture:

1. **Clip**: path, duration, resolution, FPS, frame count, and whether the scene is static. Recommended first run: 10-30 s, 30+ frames, 640x480 or 960x540, static room/object, sufficient camera motion/parallax. A real clip is required for the end-to-end milestone; the plan can be built and unit-tested with synthetic data before it arrives.
2. **Calibration target**: printed 9x6 checkerboard with 25 mm squares, or another known-size target. If none, use a known object dimension; if neither, the first result is metric-unknown. Confirm the target size and whether it will be visible in the clip.
3. **Live webcam**: stretch goal. Recorded video first; webcam mode reuses the tracker with a bounded queue and a lower-resolution path.
4. **Dense depth**: v1 uses COLMAP; confirm this is acceptable versus building own MVS first. The `DepthSource` seam keeps the option open.
5. **CLI**: GUI primary plus a minimal headless CLI for benchmarks/CI. Confirm no separate full CLI UI is wanted.
6. **Mesh quality/time**: target voxel size/depth range and how much smoothing/cleanup is acceptable on a 4 GB card. Record the tradeoff rather than optimizing one blindly.

## 13. First tasks for the implementation agent

1. Inspect and clean the build: create `gui/main.cpp`, add `Reconstruct3DGui`, separate the doctest target, remove the GUI test case, keep the configure-time resource copy, and verify a clean GUI launch. Confirm the current source/build mismatch before trusting the old binary.
2. Extend the data model with `Observation`, `Snapshot`, `CameraModel`, `Config`, `ScaleReference`, and result/report types. Define the map-write/snapshot contract and the `DepthSource` seam.
3. Implement calibration and synthetic two-view/essential-matrix/triangulation tests first. These are fast, deterministic, and expose representation bugs before the video loop.
4. Implement the tracking loop and map store; run on a short clip; inspect the path and sparse cloud. Add BA only after the loop is stable.
5. Add Ceres BA with metrics and gauge; verify before/after reprojection error on synthetic and real data.
6. Integrate the GUI with real snapshots, then dense/mesh, then the COLMAP comparison and benchmark. Keep milestones independently testable.

## 14. Definition of done

- `Reconstruct3DGui` (or a documented headless equivalent) runs from a short clip and calibration file and produces a sparse point cloud, a mesh, a camera trajectory, and a report.
- The report includes runtime, counts, reprojection error before/after BA, scale/reference or an explicit metric-unknown status, and settings.
- doctest passes without opening a GUI; the GUI launches without the Open3D resource error and stays responsive during Run/Stop.
- COLMAP is run on the same clip and the comparison is documented; the T600 usage is verified during dense with `nvidia-smi`.
- The README includes architecture, build, usage, results, the COLMAP comparison, benchmark table, demo, and limitations (single camera/scale, dense depth source, 4 GB VRAM, resolution/settings).
- The project states clearly what is own code versus COLMAP/OpenCV/Open3D/Ceres, so the result is honest and explainable.

## Appendix: Figma board content recorded for consistency

- Architecture widget: frames -> tracker/triangulator -> map store; BA/dense/output read the map; COLMAP outside the pipeline as reference.
- Desktop GUI box (replacing the old CLI box): window, controls, background worker, Open3D `visualization::gui`, snapshot updates.
- Controls sticky: open video/sequence, calibration file, feature type, keyframe threshold, Run/Stop, toggles for points/mesh/trajectory, export, progress/status.
- Library map: left side (capture/tracking) OpenCV + Eigen + own logic; right side (optimization/mapping/display) Ceres + Open3D + own logic; COLMAP reference/dense.
- Problem-to-library sticky: calibration, frames, undistortion, features, matching, motion, keyframe, triangulation, map store, BA, dense depth, TSDF/mesh, GUI/output, tests, build.
- Why two sides sticky: real-time tracking vs batch optimization/dense; snapshots keep the GUI responsive and avoid blocking capture.
