# Reconstruct3D — GUI Architecture & Implementation Guide

Status: design artifact. No files changed by this document.
Audience: implementer wiring `gui/main.cpp` to the I/O layer.

---

## 1. Scope

Point-cloud processing GUI for the Reconstruct3D monocular reconstruction
pipeline. The GUI must expose:

1. **Capture options** — "Capture from Camera" and "Media" input.
2. **Visualization** — a dedicated 3D display area for real-time processing and
   visualization of generated point clouds (plus mesh and camera path).
3. **Export** — save generated point clouds / meshes in Open3D-compatible
   formats.

Non-goals for the GUI itself: it never runs reconstruction on its own thread,
and it does not reimplement I/O (the `Reconstruct3DIO` / `IoService` layer owns
that).

Deliverable format recommendations (see §7): `.PLY`, `.OBJ`, `.LAS`/`.LASZ`,
plus `.TUM`/`.CSV` trajectory and `.JSON` report for completeness.

---

## 2. Repo state relevant to the GUI

- `CMakeLists.txt` builds one executable `Reconstruct3D` from `src/gui/main.cpp`
  and links `Reconstruct3DIO`, optionally `colmap::colmap`.
- `Reconstruct3DIO` provides `IoService` (`export_point_cloud`,
  `export_mesh`, `export_trajectory`, `export_report`) returning
  `std::future<Result<void>>`; `Result` is a non-throwing value type with
  `IoError` + message.
- I/O domain types live in `include/io/types.h`
  (`PointCloudExport`, `MeshExport`, `TrajectoryExport`, `ReportExport`).
- Vendored Open3D 0.20.0; resources copied to
  `external/open3d/lib/resources` at configure time.
- Plan §7 and §9 define the GUI target `Reconstruct3DGui` (separate from the
  doctest binary). The current single-target build is a simplification; split
  when the GUI is fleshed out.

Recommended build target for the GUI app (once splitting):

```cmake
add_executable(Reconstruct3DGui src/gui/main.cpp)
target_link_libraries(Reconstruct3DGui PRIVATE Reconstruct3DIO)
```

Keep GUI out of `io_tests`/doctest entirely.

---

## 3. Component hierarchy

```
Reconstruct3DGui
└─ gui::Application
   ├─ Menubar (gui::Menu)
   │  ├─ File
   │  │  ├─ Capture from Camera            (id 101)
   │  │  ├─ Media input...                 (id 102)
   │  │  ├─ Export point cloud (PLY)...    (id 103)
   │  │  ├─ Export mesh (OBJ)...            (id 104)
   │  │  └─ Quit                           (id 105)
   │  └─ View
   │     ├─ Reset view                     (id 201)
   │     └─ Toggle axes                    (id 202)
   │
   └─ Window ("Reconstruct3D", 1280x800)
      └─ gui::Horiz mainLayout
         ├─ gui::SceneWidget (+ Open3DScene)   ← center, geometry 1.0
         │  └─ geometries: "cloud", "mesh", "path"
         └─ gui::Vert panel                    ← right, fixed width
            ├─ gui::Combobox source (Media / Camera)
            ├─ gui::Combobox feature (SIFT / ORB)
            ├─ gui::Slider threshold (0..1)
            ├─ gui::Checkbox showCloud / showMesh / showPath
            ├─ gui::Button Run
            ├─ gui::Button Stop (disabled until running)
            ├─ gui::Button Export point cloud (PLY)
            ├─ gui::Label status
            └─ gui::Label progress / detail
```

Open3D GUI has no built-in docking/splitter; layout is composed from
`gui::Horiz` / `gui::Vert` / `gui::Grid`. The `SceneWidget` must be the flexible
child (weight) and the control panel a fixed-width sibling so content never
occludes the panel and vice versa. (No overlapping dropdowns: Open3D renders
menus as separate popups; one menu open at a time is the default behavior.)

Widget classes available in 0.20 (verify exact names/signatures against the
vendored headers — APIs drift): `Button`, `Label`, `Slider`, `Checkbox`,
`Combobox`, `SceneWidget`, `Menu`, `Window`, `Vert`, `Horiz`, `Grid`, and
file-dialog helpers.

---

## 4. State management

Two separate state domains; never mix mutable pipeline state into UI state.

### 4.1 Pipeline state (owned by workers, immutable for readers)
- `Map` (mutable): keyframes, points, observations, calibration, scale.
- `Snapshot` (immutable copy): published to readers; version/epoch increments
  each write. Readers hold `std::shared_ptr<const Snapshot>`.
- Backend/Dense results carry an epoch; stale results from older windows are
  discarded so they cannot overwrite newer tracking state.

### 4.2 UI state (owned by GUI)
- Current source mode, feature type, keyframe threshold, visibility toggles.
- `AppState { Idle, Running, Exporting, Done, Error }`.
- Which geometry is currently loaded (cloud/mesh/path) and the last export
  path/result.

Rules:
- GUI never owns the map. It receives snapshots and results.
- All scene/rendering calls happen on the main thread via
  `Application::PostToMainThread`.
- Workers publish snapshots/results; GUI polls the latest or receives a
  callback. A bounded queue / "latest wins" policy keeps the UI responsive.
- Busy guards: one export in flight (`exporting_` flag) — `IoService` also
  rejects concurrent exports; UI disables export buttons while in flight.
- Stop sets an atomic stop flag; workers check it; GUI joins with a timeout and
  surfaces a partial/clean-stop message.

### 4.3 Threading model (matches plan §4.2)
| Thread | Writes to UI? | Notes |
|---|---|---|
| GUI main | yes (scene/labels) | never blocks; never calls core |
| Capture | no | bounded queue, drops oldest when behind |
| Tracker | no (publishes snapshots) | only writer of new map data under lock |
| Backend (Ceres) | no | epoch-guarded writes |
| Dense/Output | no | reads snapshot, writes files / result |
| IoService worker(s) | no (completes future) | used by export actions |

---

## 5. Interaction patterns (UI ↔ business logic)

1. **Command/intent layer.** UI emits intents (`Run(config)`, `Stop`,
   `Export(format, path)`, `SetSource`, `SetVisibility`) through a small
   `GuiController`/service. UI does not call pipeline functions directly.
2. **Async request → future/callback.** `IoService::export_*` returns a future;
   GUI disables controls, waits (or uses a completion callback), then re-enables
   and updates status via `PostToMainThread`.
3. **Snapshot subscription.** GUI subscribes to the latest snapshot; on change
   copies the pointer, marshals to the main thread, and updates geometry
   (`UpdateGeometry` for "cloud"/"mesh"/"path") and labels.
4. **Error channel.** All core I/O returns `Result`/error — no exceptions across
   threads. GUI maps `IoError`/message to the status label and optionally a
   dialog.
5. **No cross-thread rendering.** Workers build plain data; the GUI converts to
   Open3D geometry on the main thread.
6. **Menu/panel parity.** Menus and panel buttons call the same handlers
   (e.g., Export), so behavior and layout stay consistent and non-overlapping.
7. **Config snapshot at Run.** UI changes mid-run do not affect the in-flight
   job; a new Run requires a reset.

Example export flow (mirrors `IoService` API):

```cpp
reconstruct3d::io::IoService io;
auto fut = io.export_point_cloud(cloudExport, outDir / "cloud.ply");
auto res = fut.get();              // Result<void>
if (!res) { /* status->SetText(res.message()); */ }
```

---

## 6. Implementation strategy (code)

Current `gui/main.cpp` is a skeleton with menubar, `SceneWidget`, status, and a
hand-rolled export placeholder. Incremental implementation:

### Step A — wiring export to real data
Replace placeholder `PointCloudExport`/`MeshExport` with the latest snapshot's
geometry:

```cpp
struct Snapshot {
    std::vector<Eigen::Vector3d> points;          // + colors/normals
    std::vector<Eigen::Vector3d> vertices;
    std::vector<std::array<int,3>> triangles;
    std::vector<TrajectorySample> trajectory;
    // calibration, scale, version...
};
```

Map snapshot → `io::PointCloudExport` / `io::MeshExport`, then call
`ioService.export_point_cloud/cloud.ply` or `export_mesh/mesh.obj`. Keep a
`std::future<Result<void>>` and handle `has_value()` / `message()`.

### Step B — live visualization
- On each new snapshot: convert points (+ colors) to an Open3D
  `PointCloud` and call
  `scene->GetScene()->UpdateGeometry("cloud", ...)` (or `RemoveGeometry` +
  `AddGeometry` when the point count changes drastically).
- Mesh: convert to `open3d::geometry::TriangleMesh`, update "mesh".
- Trajectory: build `open3d::geometry::LineSet` from samples, update "path".
- All on the main thread. Guard against updates while a modal export runs if
  the UI decides to freeze.

### Step C — Run/Stop
- `Run` builds a `Config` copy (source, calibration path, feature, threshold,
  dense settings, output paths) and starts the pipeline on a worker; GUI stays
  responsive. Publish snapshots → GUI updates scene.
- `Stop` sets the atomic flag; workers exit; GUI joins with a timeout and
  reports if a thread does not stop cleanly. Re-enable `Run`, disable `Stop`.

### Step D — capture sources
- "Media input...": open a file dialog (or `cv::VideoCapture` path from config),
  load frames/sequence, set source mode.
- "Capture from Camera": initialize a live capture (V4L2/webcam) with a bounded
  queue; drop oldest when behind. UI shows live status/frames as available.
- Both reuse the same tracker pipeline; only the frame source differs.

### Step E — layout polish
- Replace the placeholder `Horiz` with a robust composition: `SceneWidget`
  flexible + `Vert` panel fixed width; if a split view is needed, nested
  `Horiz`/`Vert`/`Grid`. Ensure the status/progress are always visible.
- Menus: keep the single menubar; Open3D opens one popup at a time (no overlap).

### Step F — build/separation
- Create the `Reconstruct3DGui` target (or keep `Reconstruct3D` if single-target
  is acceptable) with `Reconstruct3DIO` linkage.
- Remove any GUI `app.Run()` from doctest; keep `io_tests` headless. Optional
  `xvfb-run` smoke test.
- Keep the configure-time resource copy (`external/open3d/share/resources` →
  `external/open3d/lib/resources`) and add a startup check/log.

---

## 7. File formats: Open3D compatibility & engine integration

Open3D 0.20 reads/writes PLY, OBJ, STL, XYZ, and related point cloud/mesh
formats. The `Reconstruct3DIO` registry already wires PLY/OBJ/STL writers and a
trajectory writer; add LAS via the appropriate path if needed (see below).

| Format | Type | Open3D | Unreal Engine | Unity | Notes |
|---|---|---|---|---|---|
| **.PLY** | Point cloud / mesh | Native (read/write, color+normals) | Import via plugins/fbx conversions; common for point clouds | Native import (point cloud / mesh) | Canonical interchange; best default for point clouds. |
| **.OBJ** | Mesh (textured) | Native | Imported (mesh; textures via MTL) | Imported widely | Great for dense meshes; text, widely supported. |
| **.STL** | Mesh (triangles only) | Native | Imported | Imported | No color/normals; 3D printing/CAD niche. |
| **.LAS / .LASZ** | LiDAR point cloud | Not first-class in stock Open3D; needs plugin/conversion | Imported via LiDAR/point-cloud plugins | Imported via plugins (e.g., point cloud importers) | Industry GIS/LiDAR format; large-scale. If required, convert to PLY/OBJ through a converter or add a dedicated reader/writer; do not assume stock Open3D support. |
| **.TUM** | Trajectory | Parsed by custom/Open3D trajectory helpers | Engine-specific; convert | Engine-specific; convert | Canonical camera trajectory (`timestamp tx ty tz qx qy qz qw`). |
| **.CSV** | Trajectory/report | Custom | n/a | n/a | Spreadsheet-friendly; companion to TUM. |
| **.JSON** | Report/metadata | Custom | n/a | n/a | Runtime, counts, reprojection error, scale/status. |

Recommendations:
- **Default exports:** `.PLY` (point cloud), `.OBJ` (mesh), `.TUM` (trajectory).
- **Unreal/Unity mesh:** `.OBJ` (or `.FBX` if a converter is added; OBJ is the
  Open3D-native mesh path).
- **LiDAR/LAS:** only if the product requires GIS-scale data; add an explicit
  import/conversion step (LAS is not a stock Open3D format) and document it.
- Always export the trajectory and report alongside geometry so results are
  reproducible and comparable (and to COLMAP, per plan §9 milestone 8).

Export mapping (menu/UI → writer):
- "Export point cloud (PLY)" → `ioService.export_point_cloud` → `.ply`
- "Export mesh (OBJ)" → `ioService.export_mesh` → `.obj`
- (add) trajectory → `export_trajectory` → `.tum`/`.csv`
- (add) report → `export_report` → `.json`

---

## 8. Build / runtime checks

1. Clean build: `cmake -S . -B build && cmake --build build --target Reconstruct3DGui`.
2. GUI opens without Open3D resource errors (resources present).
3. Run/Stop keep the UI responsive; export completes and writes files atomically
   (IoService atomic-write/tmp-rename behavior).
4. doctest passes without opening a window.
5. Optional `xvfb-run` GUI smoke test in CI (not part of the pipeline test
   target).

---

## 9. Milestones

1. GUI skeleton: menubar (Capture/Media/Export/Quit, View), `SceneWidget`,
   status; build target verified.
2. Side/control panel (source, feature, threshold, toggles, Run/Stop, Export)
   with layout that never overlaps the 3D view.
3. Snapshot-driven visualization (cloud/mesh/path updates on main thread).
4. Async export wired to `IoService` with PLY/OBJ (and trajectory/report),
   progress + error surfacing; busy guards.
5. Run/Stop pipeline integration; capture sources (camera/media); graceful stop.
6. Dense/mesh integration and responsiveness under load; format matrix validated.

---

## 10. Risks

- Open3D 0.20 GUI API drift → pin versions, verify class names/signatures
  against vendored headers before use.
- Resource path → configure copy + startup check (Open3D resolves relative to
  the library, not the exe).
- Thread races/stale updates → immutable snapshots + epoch/sequence guards.
- Export concurrency → single in-flight export (`IoService` guard + UI disable).
- LAS/LiDAR not stock Open3D → document conversion/import requirement.
- Doctest must not open a GUI; keep GUI out of the test target.


---

## 11. Implemented 3D Visualization System (Viewport / Outliner / World Partition / Blueprint Graph)

`src/gui/main.cpp` now implements a single non-overlapping layout:
one menubar (Open3D renders one popup at a time, so menus never overlap),
a stretchable 3D viewport, and a fixed-width right panel.

### 11.1 Viewport
- `gui::SceneWidget` + `rendering::Open3DScene` with three geometry slots:
  `cloud` (PointCloud, `defaultUnlit`), `mesh` (TriangleMesh, `defaultLit`),
  and `path` (LineSet, `unlitColor`).
- The SceneWidget is the stretch child of a `Horiz` layout, so it fills the
  remaining space and never overlaps the panel. Mouse navigation/rotate/zoom
  is handled by the SceneWidget's default interactors.
- Visibility toggles and the Outliner drive `RemoveGeometry`/`AddGeometry` on
  the main thread only. No rendering calls occur off-thread.

### 11.2 Outliner (World Outliner)
- `gui::TreeView` rooted at `Scene`, with `CheckableTextTreeCell` children:
  `Point cloud`, `Mesh`, `Camera path`. Toggling a cell sets the corresponding
  checkbox and refreshes visibility (single source of truth: the checkboxes).
- Hierarchical (parent/child) via `TreeView::AddItem`; extensible with more
  actors (e.g., imported meshes) by adding items under the root.

### 11.3 World Partition Grid
- `gui::VGrid` (8 columns x 4 rows) of `gui::Checkbox` tiles representing
  loaded/unloaded map tiles. Tooltips show tile coordinates. Toggling a tile
  is the load/unload signal for the spatial manager (plumbing point; actual
  streaming hooks in the pipeline).
- `View > Toggle world partition grid` hides/shows the grid widget.

### 11.4 Blueprint Event Graph
- `gui::TreeView` listing graph nodes plus an `Add node` button that appends
  a node (functional node/connection list).
- Limitation: this Open3D 0.20 build exposes no ImGui or 2D drawing primitives
  in the public widget API, so a true drag-and-drop node canvas is not
  implementable without a custom widget/ImGui integration. The list view is
  the v1 approximation; replace with a custom `gui::Widget` that overrides
  `Draw`/`Mouse` (or embed ImGui via `ImguiFilamentBridge`) when a real canvas
  is required.

### 11.5 Export buttons
- PLY point cloud, OBJ mesh, TUM trajectory, JSON report all wired to
  `IoService` (`export_point_cloud`/`export_mesh`/`export_trajectory`/
  `export_report`), with an in-flight guard and `PostToMainThread` status
  updates. Geometry payloads are placeholders; wire them to the latest
  `Snapshot` before production use.


---

## 12. UI Redesign — Spaced, Hierarchical Sections

The right panel was refactored from a flat stack of widgets into titled,
collapsible sections (`gui::CollapsableVert`) with an 8px panel spacing and
6px horizontal spacing inside rows. This removes the crowded/overlapping look:

- **Input** — source + feature combobox side by side (Horiz, 6px gap), then a
  "Keyframe threshold" label and the slider beneath it (label precedes control,
  establishing hierarchy).
- **Display** — three visibility checkboxes stacked with default spacing.
- **Actions** — Run/Stop and the four export buttons, then status/progress.
- **Outliner**, **World Partition Grid**, **Blueprint Event Graph** — each in
  its own collapsible section so long lists never push other controls off-screen;
  users can collapse what they are not using.

Layout invariants: viewport is the stretch child, the panel is a fixed 380px
sibling, and sections are separate widgets (no shared container that lets
controls overlap). Menubar remains a single menubar with one popup at a time.


---

## 13. UE5-Style Docked Layout (final)

To eliminate the persistent slider/checkbox overlap and clutter, the UI was
restructured into a docked, UE5-inspired layout with real padding:

- **Center** — viewport (`SceneWidget`) is the stretch child and fills all
  remaining space; it never overlaps docks.
- **Left dock (fixed 260px)** — Outliner (`TreeView` of actors) in its own
  collapsible section.
- **Right dock (fixed 380px)** — a `gui::TabControl` with five tabs:
  Input, Display, Actions, World Partition, Blueprint. Only one tab's controls
  are visible at a time, so sliders, checkboxes, buttons and trees cannot
  crowd or overlap each other. Each tab body is a `Vert` with `Margins` and
  spacing (derived from `font_size`), giving consistent padding and hierarchy.
- **Bottom status bar** — horizontal strip with a stretch spacer, status label
  and progress label.

The single menubar (one popup at a time) remains. All layout uses the theme's
font size for margins/spacing so padding scales with DPI.
