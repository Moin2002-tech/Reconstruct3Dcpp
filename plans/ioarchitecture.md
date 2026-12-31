# Reconstruct3D I/O Layer — Technical Discussion & Implementation Roadmap

## Executive Summary

Reconstruct3D is a monocular dense reconstruction pipeline (C++20, OpenCV + COLMAP + Open3D 0.20.0 + Ceres/Eigen). The `include/io` and `src/io` directories exist but are empty — this is greenfield work. Open3D 0.20.0 already ships readers/writers for PLY, OBJ, STL, XYZ, and point-cloud formats, which heavily influences the design. The existing architecture (from `plans/1798456625397-reconstruct3d-architecture-plan.md`) already locks in key decisions: GUI primary + thin CLI, immutable `Snapshot`-based reads, `Dense/Output` worker thread, TUM trajectory, and output via Open3D io / OpenCV `FileStorage`.

This discussion establishes the design foundation before any code is written.

---

## 1. Data Formats

### 1.1 Current Project Context

The architecture plan (Section 5.8) already specifies:
- **Sparse point cloud:** PLY
- **Dense mesh:** PLY / OBJ
- **Camera trajectory:** TUM (`timestamp tx ty tz qx qy qz qw`) + CSV
- **Report:** JSON / CSV
- **Calibration:** OpenCV YAML (`camera_params.yml`)
- **Input video:** any FFmpeg-supported container via `cv::VideoCapture`

Open3D 0.20.0 natively reads/writes: PLY, OBJ, STL, XYZ, RGBD images, and its own voxel/point-cloud formats. This is the default I/O engine and should be leveraged rather than reimplemented.

### 1.2 Recommended Format Matrix

| Direction | Format | Role | Reader | Writer | Notes |
|-----------|--------|------|--------|--------|-------|
| **Input** | Video (MP4/AVI/etc.) | Source frames | OpenCV `VideoCapture` | N/A | FFmpeg backend; timestamps from container or synthesized FPS |
| **Input** | Image sequence | Source frames | OpenCV `imread` / directory scan | N/A | Alternative to video; useful for dataset reproducibility |
| **Input** | Calibration YAML | K, distortion, board | OpenCV `FileStorage` | N/A | `camera_params.yml` |
| **Input** | PLY / OBJ | Prior mesh / reference geometry | Open3D `io::CreatePointCloudFromFile` / `CreateTriangleMeshFromFile` | N/A | For scale reference or alignment |
| **Output** | PLY | Sparse point cloud, dense mesh | Open3D | Open3D | Canonical 3D interchange; supports color + normals |
| **Output** | OBJ | Dense mesh (textured) | Open3D | Open3D | Wider tooling support (Blender, MeshLab) |
| **Output** | STL | Dense mesh (3D printing / CAD) | Open3D | Open3D | Triangle-only, no color; useful for export |
| **Output** | TUM | Camera trajectory | Custom parser | Custom text writer | Canonical SLAM format; evo-compatible |
| **Output** | CSV | Trajectory, report metrics | Custom parser | Custom text writer | Spreadsheet-friendly |
| **Output** | JSON | Reconstruction report | Custom parser | nlohmann/json or manual | Structured metadata (runtime, counts, errors, scale) |
| **Output** | YAML | Calibration re-export | OpenCV `FileStorage` | OpenCV `FileStorage` | Round-trip calibration |

### 1.3 Format Decision Rationale

**PLY as the primary interchange format.** PLY is the best fit for this project because:
- Open3D has mature, well-tested PLY readers/writers.
- PLY supports vertex color (map points carry `cv::Vec3b color`), face lists (meshes), and arbitrary properties.
- It is the de facto standard in the 3D reconstruction / SfM community (COLMAP, MeshLab, CloudCompare all use it).

**OBJ as secondary mesh export.** OBJ is preferable when users need textured meshes or want to open results in Blender/Maya. Open3D supports it natively.

**STL as tertiary / special-purpose.** STL is triangle-only with no color or normals. Include it only for 3D-printing / CAD workflows where OBJ/PLY are unsuitable. Do not make it a primary format.

**Custom formats: not recommended for v1.** A custom binary format (e.g., `.r3d`) adds serialization complexity, versioning, and tooling burden with no clear benefit. Revisit only if there is a demonstrated need for fast checkpointing of large maps (see Section 3).

**Input vs. output asymmetry.** Input is dominated by video/images + calibration YAML. Output is dominated by PLY/OBJ + TUM + report. The I/O layer should not be symmetric; optimize each direction independently.

---

## 2. Storage Strategy

### 2.1 Options Compared

| Strategy | Pros | Cons | Fit for Reconstruct3D |
|----------|------|------|----------------------|
| **Local filesystem** | Low latency, zero cost, simple permissions model, works offline, trivial debugging | Single machine, no built-in redundancy, no remote access | **Primary for v1** |
| **Cloud object storage (AWS S3)** | Durable, scalable, accessible from multiple machines | Network latency, cost, credentials management, dependency on AWS SDK, offline-unfriendly | v2+ (optional backend) |
| **Database (PostgreSQL/PostGIS)** | Structured queries, ACID, concurrent access | Overkill for blob-like mesh/point-cloud data, schema migration, operational complexity | Not recommended for v1; possible for metadata/catalog in v2 |

### 2.2 Recommended Strategy: Local-First with Pluggable Backend

**v1: Local filesystem only.** The `Config.output_dir` already exists in `types.h`. Outputs land in a user-specified directory. Inputs are local video/image paths. This matches the single-camera, single-machine scope in the architecture plan.

**v2+: Pluggable storage backend.** Define an abstract `StorageBackend` interface (Section 5) with a `LocalFileSystem` implementation. Add `S3Storage` later behind the same interface. Do not add the AWS SDK dependency in v1 — keep `CMakeLists.txt` clean.

**Database:** Not recommended for storing meshes/point clouds. A relational DB is appropriate only for a future catalog/index of reconstruction runs (metadata, timestamps, metrics). That is outside v1 scope.

### 2.3 Directory Layout Convention

For a run with output dir `/tmp/run_001`:

```
output_dir/
├── sparse_cloud.ply          # Sparse point cloud (PLY)
├── dense_mesh.ply            # Dense mesh (PLY)
├── dense_mesh.obj            # Dense mesh (OBJ, optional)
├── trajectory.tum            # Camera trajectory (TUM)
├── trajectory.csv            # Camera trajectory (CSV)
├── report.json               # Reconstruction report (JSON)
├── calibration.yml           # Copied/validated calibration
└── logs/
    └── run.log               # Per-run log
```

---

## 3. Concurrency & Performance

### 3.1 Existing Threading Model (from Architecture Plan)

The plan already defines four worker threads plus GUI main:

| Thread | Role | I/O Relevance |
|--------|------|---------------|
| GUI (main) | Window, controls, scene | Never blocks; reads snapshots |
| Capture | Video frame acquisition | Reads video file / camera |
| Tracker | Features, matching, triangulation | Writes Map store |
| Backend | Ceres bundle adjustment | Reads/writes map (no mutex during solve) |
| Dense/Output | COLMAP depth, TSDF, mesh, **files** | **Reads snapshot; writes all output files** |

The Dense/Output thread is the natural home for all file I/O. It reads an immutable `shared_ptr<const Snapshot>` and writes PLY/OBJ/TUM/report without blocking capture or tracking.

### 3.2 I/O Concurrency Design

**Principle: All blocking I/O happens off the GUI thread and off the tracking thread.**

1. **Snapshot-based reads.** The output worker holds `shared_ptr<const Snapshot>`. It serializes point cloud, mesh, trajectory, and report from this copy. No mutex is held during file writes.

2. **Asynchronous export.** The GUI exposes an "Export" action. Clicking it posts a task to the output worker (or a dedicated I/O thread pool) and returns immediately. The GUI shows a progress/status label; completion is marshalled back via `Application::PostToMainThread`.

3. **Thread pool for bulk I/O.** Large datasets (high-resolution meshes, long trajectories) benefit from parallel writes:
   - Sparse cloud PLY and dense mesh PLY/OBJ can be written concurrently (independent files).
   - Trajectory TUM/CSV and report JSON are small; write on the same thread.
   - Use a fixed-size `std::thread` pool (2–4 workers) with a task queue (`std::condition_variable` + `std::mutex`), or Open3D's own threading if it exposes parallel io.

4. **Streaming for very large point clouds.** Open3D's `io::WritePointCloud` writes the entire cloud in one call. For clouds exceeding available RAM, consider:
   - Writing in chunks to a custom streaming PLY writer (PLY supports incremental appends if the header is written up front with known counts).
   - Downsampling before export (voxel grid) — a user-facing option.

5. **Backpressure.** The output worker should not start a new export while a previous one is in flight. Use an `std::atomic<bool> export_in_progress` flag; reject or queue duplicate export requests.

### 3.3 Performance Budget (T600, 4 GB VRAM)

| Operation | Expected Cost | Mitigation |
|-----------|---------------|------------|
| Sparse cloud PLY write (10k–100k points) | < 100 ms | Trivial; no optimization needed |
| Dense mesh PLY/OBJ write (1M–10M triangles) | 100 ms – 2 s | Off GUI thread; optional mesh decimation before export |
| Trajectory TUM/CSV (hundreds of samples) | < 10 ms | Trivial |
| Report JSON | < 10 ms | Trivial |
| Video input decode | Dominates capture | Already handled by capture thread + bounded queue |

I/O is not the bottleneck; dense MVS/TSDF is. The I/O layer must simply not add latency to the critical path.

---

## 4. Error Handling

### 4.1 Error Categories and Protocols

| Error Category | Examples | Detection | Protocol |
|----------------|----------|-----------|----------|
| **Corrupted / unsupported file** | Truncated PLY, invalid OBJ, unreadable video, bad calibration YAML | Open3D/OpenCV return bool or throw; validate after load | Return `std::expected<T, IoError>` (C++23) or `std::optional<T>` + error code. Log, skip, continue; do not crash. |
| **Permission issues** | Read-only output dir, no write permission, missing input file | `std::filesystem` checks before write; catch `std::filesystem::filesystem_error` | Pre-flight validation at export start; report specific path + errno to user via GUI status. |
| **Incomplete data transfer** | Network copy interrupted (future S3), partial write | Compare expected vs. actual byte count; checksum (optional) | Atomic write pattern: write to `.tmp` file, then `std::filesystem::rename` (atomic on same filesystem). |
| **Disk full** | `std::ofstream` failbit, write returns short | Check stream state after each write; check free space pre-flight | Abort export, clean up partial `.tmp` files, report to GUI. |
| **Open3D/OpenCV exceptions** | Malformed PLY header, unsupported codec | Wrap calls in `try/catch` | Translate exceptions into `IoError` enum; never let exceptions cross thread boundaries uncaught. |

### 4.2 Error Type Design

```cpp
enum class IoError {
    ok,
    file_not_found,
    permission_denied,
    unsupported_format,
    corrupted_file,
    disk_full,
    write_failed,
    read_failed,
    invalid_calibration,
    export_in_progress,
};
```

Use a result type (`std::expected` if C++23 available, otherwise a custom `Result<T, IoError>` or `std::optional` + out-param error). Every public I/O function returns this; callers (GUI, output worker) inspect and display.

### 4.3 Atomic Write Pattern (Critical for Incomplete Transfers)

For every output file:
1. Write to `<filename>.tmp.<pid>` in the same directory.
2. `fsync` (or `std::ofstream::flush` + OS sync) to ensure durability.
3. `std::filesystem::rename(tmp, final)` — atomic on POSIX, near-atomic on Windows.

If the process crashes mid-write, only a `.tmp` file remains; the final file is never corrupt. On startup, optionally clean stray `.tmp` files.

### 4.4 Pre-flight Validation

Before starting an export, validate:
- Output directory exists and is writable (`std::filesystem::create_directories` + test write).
- Required inputs exist (snapshot non-empty, mesh/point cloud not null).
- Sufficient disk space (estimate from mesh triangle count × bytes per triangle).

Fail fast with a clear `IoError` rather than failing halfway through a large mesh write.

---

## 5. Architecture — Abstracted I/O Layer

### 5.1 Design Goals

1. **Modularity:** Adding a new format (e.g., glTF, 3MF, custom binary) requires adding one class, not modifying existing code.
2. **Testability:** Format readers/writers are injectable/mockable for unit tests.
3. **Decoupling:** The GUI and pipeline depend on abstractions, not concrete Open3D/OpenCV calls.
4. **Snapshot-friendly:** Readers/writers operate on domain types (`PointCloud`, `TriangleMesh`, `TrajectorySample`), not Open3D types directly (anti-corruption layer).

### 5.2 Layered Architecture

```
┌─────────────────────────────────────────────────────────┐
│  GUI / CLI (application layer)                          │
│   - Export button, progress, status                     │
└─────────────────────┬───────────────────────────────────┘
                      │ I/O service requests
┌─────────────────────▼───────────────────────────────────┐
│  IoService (orchestrator)                               │
│   - Queues export tasks, manages thread pool            │
│   - Atomic-write, pre-flight validation, error mapping  │
└─────────────────────┬───────────────────────────────────┘
                      │ format-agnostic
┌─────────────────────▼───────────────────────────────────┐
│  Format Abstractions (domain types)                     │
│  IPointCloudWriter  IPointCloudReader                   │
│  IMeshWriter        IMeshReader                         │
│  ITrajectoryWriter  ITrajectoryReader                   │
│  IReportWriter      ICalibrationReader                  │
└─────────────────────┬───────────────────────────────────┘
                      │ format-specific
┌─────────────────────▼───────────────────────────────────┐
│  Concrete Implementations                               │
│  PlyPointCloudWriter  (Open3D io)                       │
│  ObjMeshWriter        (Open3D io)                       │
│  StlMeshWriter        (Open3D io)                       │
│  TumTrajectoryWriter  (custom text)                     │
│  JsonReportWriter     (nlohmann/json or manual)         │
│  YamlCalibrationReader (OpenCV FileStorage)             │
└─────────────────────────────────────────────────────────┘
```

### 5.3 Interface Sketch (Conceptual — No Code Written)

```cpp
// Domain types live in include/core or a new include/io/types.h
struct IoResult { IoError error; std::string message; };

struct PointCloudExport { /* Eigen points + colors */ };
struct MeshExport { /* vertices, normals, faces, colors */ };
struct TrajectoryExport { std::vector<TrajectorySample> samples; };
struct ReportExport { /* runtime, counts, errors, scale, settings */ };

// Writer interfaces
class IPointCloudWriter { public: virtual IoResult write(const PointCloudExport&, const std::filesystem::path&) = 0; virtual ~IPointCloudWriter() = default; };
class IMeshWriter       { public: virtual IoResult write(const MeshExport&,       const std::filesystem::path&) = 0; virtual ~IMeshWriter() = default; };
class ITrajectoryWriter { public: virtual IoResult write(const TrajectoryExport&, const std::filesystem::path&) = 0; virtual ~ITrajectoryWriter() = default; };
class IReportWriter     { public: virtual IoResult write(const ReportExport&,     const std::filesystem::path&) = 0; virtual ~IReportWriter() = default; };

// Registry: maps file extension -> writer factory
class WriterRegistry {
    std::unordered_map<std::string, std::function<std::unique_ptr<IMeshWriter>()>> mesh_writers;
    // ... register(".ply", []{ return std::make_unique<PlyMeshWriter>(); });
};
```

### 5.4 Registration / Extension Mechanism

Use a `WriterRegistry` singleton (or dependency-injected container) keyed by file extension. To add a new format:
1. Implement the interface (e.g., `GltfMeshWriter`).
2. Register it: `registry.register_mesh_writer(".gltf", []{ return std::make_unique<GltfMeshWriter>(); });`
3. No changes to `IoService`, GUI, or pipeline.

Format auto-detection by extension; explicit format override possible via a `Format` enum.

### 5.5 Anti-Corruption Layer

Concrete writers translate between domain types and Open3D types:
- `PlyMeshWriter` converts `MeshExport` → `open3d::geometry::TriangleMesh` → `open3d::io::WriteTriangleMesh`.
- `TumTrajectoryWriter` formats `TrajectorySample` directly to text (no Open3D dependency).

This keeps Open3D/OpenCV contained in the I/O layer; the rest of the codebase never sees `open3d::io` or `cv::FileStorage` except via well-defined boundaries.

---

## 6. Implementation Roadmap (Milestones)

These are sequential, testable milestones. No code is written in this response; this is the plan for when implementation begins.

### Milestone 1 — I/O Foundation & Types (Week 1)
- Create `include/io/types.h` with domain export types (`PointCloudExport`, `MeshExport`, `TrajectoryExport`, `ReportExport`, `IoError`).
- Define writer/reader interfaces (`IPointCloudWriter`, `IMeshWriter`, `ITrajectoryWriter`, `IReportWriter`).
- Implement `WriterRegistry` (extension → factory mapping).
- Unit test: registry lookup, unknown-extension error.
- **Exit criteria:** Compiles; registry returns correct writer for `.ply`, `.obj`, `.stl`, `.tum`.

### Milestone 2 — PLY/OBJ Mesh + Point Cloud Writers (Week 1–2)
- Implement `PlyPointCloudWriter`, `ObjMeshWriter`, `PlyMeshWriter`, `StlMeshWriter` backed by Open3D io.
- Wrap Open3D calls in `try/catch`; translate to `IoError`.
- Atomic write pattern (`.tmp` + `rename`).
- Unit test: write a synthetic mesh/point cloud, read it back, compare vertex/face counts.
- **Exit criteria:** Round-trip PLY/OBJ/STL preserves geometry within floating-point tolerance.

### Milestone 3 — Trajectory + Report Writers (Week 2)
- Implement `TumTrajectoryWriter` and `CsvTrajectoryWriter` (plain text, no Open3D).
- Implement `JsonReportWriter` (nlohmann/json or manual serialization).
- Unit test: TUM output parses by evo/Open3D trajectory loader; JSON report is valid.
- **Exit criteria:** `trajectory.tum` loads in Open3D; `report.json` parses.

### Milestone 4 — Input: Calibration YAML + Video/Image Sequence (Week 2–3)
- `YamlCalibrationReader`: OpenCV `FileStorage` → `CameraModel`; validate K, distortion, image size; round-trip test.
- Input video via existing `cv::VideoCapture` (no new code; document contract).
- Optional image-sequence reader (directory scan + `cv::imread`).
- **Exit criteria:** Calibration YAML loads and reloads; invalid YAML returns `IoError::invalid_calibration`.

### Milestone 5 — IoService & Async Export (Week 3)
- `IoService`: owns `WriterRegistry` + thread pool; `export_mesh()`, `export_point_cloud()`, `export_trajectory()`, `export_report()`.
- Pre-flight validation (dir writable, inputs non-empty, disk space estimate).
- Atomic writes; `export_in_progress` guard; completion callback / future.
- GUI integration: export button posts to `IoService`; status updated via `Application::PostToMainThread`.
- **Exit criteria:** GUI stays responsive during a large mesh export; export completes and files appear atomically.

### Milestone 6 — Error Handling & Edge Cases (Week 3–4)
- Inject failures: read-only dir, missing input, corrupted PLY, disk-full simulation.
- Verify `IoError` is returned (not thrown across threads) and displayed in GUI.
- Verify `.tmp` cleanup on failure; no partial final files.
- **Exit criteria:** All error categories produce a graceful, user-visible error; no crashes.

### Milestone 7 — Pluggable Backend Hook (Week 4, optional v2)
- `StorageBackend` interface (`read`, `write`, `exists`, `list`).
- `LocalFileSystemBackend` implementation.
- `IoService` uses `StorageBackend` instead of direct `std::filesystem`.
- Skeleton `S3StorageBackend` (not implemented; interface only).
- **Exit criteria:** Swapping the backend requires no changes to writers or GUI.

---

## 7. CMake / Build Integration

Add to `CMakeLists.txt` (when implementation begins):

```cmake
# I/O library target
add_library(Reconstruct3DIO
    include/io/types.h
    include/io/iowriter.h          # interfaces
    include/io/registry.h          # WriterRegistry
    include/io/ioservice.h         # IoService
    src/io/ply_writer.cpp
    src/io/obj_writer.cpp
    src/io/stl_writer.cpp
    src/io/tum_writer.cpp
    src/io/report_writer.cpp
    src/io/calibration_reader.cpp
    src/io/ioservice.cpp
)
target_link_libraries(Reconstruct3DIO PRIVATE Open3D::Open3D ${OpenCV_LIBS})
# nlohmann/json if JSON report is desired
```

Link `Reconstruct3DIO` into both `Reconstruct3DGui` and the headless CLI so both can export.

---

## 8. Open Questions for the User

Before implementation begins, these decisions should be confirmed:

1. **JSON library:** Use nlohmann/json (header-only, easy to add) vs. manual JSON serialization vs. OpenCV `FileStorage` for the report? (Recommendation: nlohmann/json for structured report; keep it optional.)
2. **STL priority:** Is STL a required output, or can it be deferred to v2? (PLY/OBJ cover 95% of use cases; STL is 3D-printing niche.)
3. **Cloud storage:** Is S3 support needed in v1, or is the local-first + pluggable interface sufficient? (Recommendation: local-first v1, interface-ready v2.)
4. **Custom binary format:** Is there a need for fast checkpointing of large maps (`.r3d`), or is PLY sufficient for all interchange? (Recommendation: skip custom binary in v1.)

---

## Summary

The I/O layer should be **local-filesystem-first**, **PLY/OBJ-centric**, **asynchronous**, and **interface-driven**. Open3D 0.20.0 provides the heavy lifting for PLY/OBJ/STL; the project only needs to add trajectory (TUM/CSV), report (JSON), calibration (YAML), and an abstraction layer (`WriterRegistry` + `IoService`) that keeps the GUI responsive and makes adding new formats a matter of registering one class. Error handling uses atomic writes, pre-flight validation, and a result type so that corrupted files, permission issues, and incomplete transfers never crash the reconstruction pipeline.

I am read-only in this session, so no files have been created or modified. When you are ready to implement, switch to an implementation-capable agent and begin with Milestone 1 (I/O foundation & types).
