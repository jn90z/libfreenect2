# ComponentFinder engineering architecture and implementation backlog

Maintainer: Joseph Niksa. This branch is a PCB reverse-engineering application; the upstream Kinect v2 driver remains a separate reusable dependency. Development is offline-first. The [root README](../README.md) is the authoritative current phase checklist and handoff; keep this detailed backlog synchronized with completed scope. Use only authorized, local model data. Do not include customer boards, photographs, CAD assets or project files in Git.

## System boundaries and decisions

| Layer | Responsibility | Implementation now |
| --- | --- | --- |
| Acquisition | Timestamped color, IR and metric depth; ownership and lifetime | Existing libfreenect2 + KinectV2Viewer, PLY snapshots and recording/replay |
| Calibration | Intrinsics, distortion, fixture fiducials and per-frame pose | Versioned depth-camera profiles and synchronized viewer bundles; geometry-only pose tracking; opt-in offline OpenCV detector verified in Linux CI; experimental direct live CLI pending physical validation |
| Registered scan | Bounded frame processing, coverage and observed geometry | Native C++17 scan session and CLI |
| Reconstruction | Robust tracking, volumetric fusion, mesh and visibility | Opt-in Open3D CPU source integration (synthetic geometry validated); registered cloud is NOT fused mesh |
| PCB interpretation | Board plane, outlines, component instances, silkscreen association | Manual image observations; automated segmentation planned |
| Reference library | Model metadata, geometry search, learned crops | Local SQLite catalog, CAD inventory, basic dimension matching |
| Review and BOM | Evidence, operator selection, verified vs unknown MPN | Existing ComponentFinder GUI and CSV export |
| Private workspace | Scan inputs, per-project outputs, database and authorized CAD references | Local folders; not transmitted automatically |

Prefer reuse over writing new general-purpose computer vision or reconstruction algorithms. Keep the driver independent of CAD, GUI, OpenCV and Open3D. Integrate optional backends at the application layer behind narrow interfaces. Evaluate native Windows build size, startup latency, reproducible dependency versions, runtime licenses and CPU-only operation before adding a dependency to the standard portable ZIP.

### Scan-first execution contract

The maintainer has chosen a sequential automatic workflow: **acquire → finalize measured model → analyze → review/export**. Capture owns sensor/frame lifetime, calibrated pose tracking, coarse preview/coverage, image quality and durable keyframe admission. It does not schedule OCR, component recognition, CAD/model matching, SQL candidate searches, library import/indexing or network lookups. These activities belong to independent post-capture jobs, with their own CPU/GPU and memory limits. Fiducial detection is a required geometric tracking task, not a part lookup.

A stop/finalize boundary must drain admitted evidence and create a versioned, immutable acquisition snapshot. Refine pose and geometry, fuse observed surfaces, stitch macro views and validate measurement uncertainty against that snapshot. Component segmentation/OCR and candidate search may start only after the relevant measured model and image mappings are finalized, with no acquisition running for the same project. Use cached local descriptors and batch candidate queries; reuse equivalent measured component clusters where justified, but do not equate appearance with manufacturer/MPN. The BOM remains dynamic during analysis and operator review, not during camera movement. Existing manual projects are independent of automatic capture, and may continue to be reviewed offline.

If the final model has insufficient evidence, resume a targeted capture into a new revision; preserve earlier evidence and explicit confirmations, mark affected derived measurements/candidates stale, and require appropriate re-verification. Separate capture coverage, model quality, and BOM verification status; no stage can guarantee unseen geometry or exact identity. This is a scheduling and data-lifecycle contract, not a new implementation claim. The current observed-cloud worker already avoids component lookups.

### Module guide

- `examples/component_finder/project.h`: inspection identities, observations, scale, validation and BOM export.
- `examples/component_finder/catalog.h`: SQLite migrations, package models, approved crops and CAD reference inventory.
- `examples/component_finder/model_library.h`: candidate geometry evidence and ranking, no manufacturer inference from dimensions.
- `examples/component_finder/scan_session.h`: coordinate transform, coverage grid, bounded registered sample cloud.
- `examples/component_finder/fixture_profile.h`: versioned fixture geometry, board-plane and independent ROI offsets.
- `examples/component_finder/pose_tracking.h`: measured multi-marker rigid pose fitting, residual gate, coarse direction-based view IDs and tracking state.
- `examples/component_finder/scan_io.h`: versioned manifest, strict Kinect viewer PLY adapter, CSV/BMP/PLY/JSON adapters.
- `examples/component_finder/ComponentFinderScan.cpp`: native offline scan command line. Runs without Kinect hardware for recorded/synthetic data.
- `examples/component_finder/ComponentFinder.cpp`: operator inspection and CAD candidate review GUI.
- `examples/KinectV2Viewer.cpp`: existing native live/replay UI; frozen measurement panel now displays XYZ anchor coordinates in meters.
- `tests/component_scan_test.cpp`: portable regression tests for metric transforms, invalid pose, multi-view coverage and file adapters.

## Coordinate system and evidence contract

Camera-space samples use meters, +X right, +Y down, +Z forward (factory Kinect depth-camera frame). The fixture-space origin is on the chosen PCB surface, +X and +Y follow two orthogonal marker baselines, +Z points outward toward the camera. Internal coverage calculations use millimeters; exported registered PLY uses meters. Frame alignment must be a rigid transform, not a rescaling to force known dimensions to agree. Three anchors must correspond to known physical gauge points. Legacy manifests require the board reference plane; version 2 manifests can apply a measured constant offset from the gauge plane to the board reference plane.

The first scan module records measured samples only, within a rectangular ROI and a height interval. A coarse grid records distinct viewpoint IDs per cell, operator-assigned for older manifests and derived from coarse camera directions for CFSCAN 3. Repeated frames using the same ID do not increase view count. Red = no samples; amber = observed but insufficient distinct views; green = configured view-count target satisfied. Green is **not** proof of true surface completeness, measurement accuracy or identity. Occluded regions remain unknown. Side A and side B must be separate manifests until a calibrated flip transform is implemented. Returned PLY is a registered downsampled cloud of observed points, not a reconstructed mesh.

Data limits are explicit (500,000 coverage cells, 1,000,000 points per frame/voxels, 256 input frames, 64 viewpoint IDs). The current in-memory prototype is bounded but not optimized for full-size high-resolution scans; future storage must stream keyframes and use chunked spatial indexing. Do not choose a voxel size finer than the actual measurement uncertainty and interpret it as physical resolution.

## Implementation backlog and acceptance gates

### P0 — portable, deterministic vertical slice
- [x] Preserve Kinect RGB/depth capture and replay; expose measured XYZ for manual anchor selection.
- [x] Validate fixture dimensions and two known orthogonal baselines; reject reversed or inconsistent poses.
- [x] Process actual viewer-exported colored PLY snapshots without hardware present.
- [x] Register multiple frames in fixture space, retain measured samples and report planar coverage.
- [x] Export CSV cell evidence, BMP heatmap, PLY registered points and a completion summary.
- [x] Keep all scan data local; refuse existing output directory.
- [x] Add synthetic coordinate, coverage and malformed-input tests.
- [ ] Hardware baseline: scan known gauge/cartesian target with Kinect, compare observed geometry and repeatability at several distances and material types. Record real uncertainty, not theoretical precision.
- [ ] Validate physical stencil-frame surface flatness and known marker spacing; record board-plane offsets.

### P1 — calibrated acquisition and persistent session
- [x] Implement opt-in OpenCV 4.6.0 ArUco detector and pass Linux synthetic detector-to-pose test.
- [ ] Add ChArUco calibration, dictionary metadata and live/image reprojection checks.
- [x] Define durable fixture geometry profiles: measured ROI/baselines, optional aligned marker IDs and dimensions, board-plane offset, profile ID/revision and output snapshot.
- [x] Add persistent rectified-depth camera profiles (intrinsics, raw lens distortion provenance, sensor identity, calibration date/version and pixel-center convention). Unknown factory calibration date and legacy replay serial are explicit.
- [x] Export same-retained-frame viewer bundles and test rectified pixel-to-metric pose input conversion without OpenCV. Windows build and Linux detector CI passed; physical export accuracy remains pending.
- [ ] Measure the actual 29 x 59 inch fixture usable ROI and validate detector residuals, accuracy and viewing distance.
- [x] Add immutable registered-frame input, monotonic host/session identity, raw device timestamps and sequence numbers, fixed per-session camera profile and tracking state.
- [x] Implement finalized registered-keyframe archive replay through the same bounded interface; synthetic detector test proves identical registered PLY and coverage. Linux replay source build/help passed; actual camera-data parity remains to validate.
- [x] Implement experimental direct Kinect CLI and locally test bounded latest-candidate worker with superseded frames and graceful stop. Linux build and help smoke test passed; physical capture pending.
- [x] Persist all admitted worker frames to a private lossless registered-keyframe archive with CRC and disk limits; finalization marker at stop.
- [ ] Attach worker to ComponentFinder GUI, add separately bounded explicit full-resolution/macro evidence persistence and track complete source sequence gaps/health.
- [x] Capture-local versioned keyframe archive, camera/fixture snapshots, completion metadata and sensor-free replay; separate evidence from catalog.
- [ ] Add per-project scan revisions, resume and recovery/checkpointing; recover incomplete archives without presenting them as finalized.
- [x] Derive coarse session viewpoint IDs from fitted marker poses and apply residual/degeneracy checks; report tracking loss and reacquisition during replay.
- [x] Add voxel-local angular viewing direction clusters to the offline measured consensus; synthetic long-board test passed.
- [x] Add bounded projective mesh-centroid incidence and occlusion/depth-conflict diagnostics against selected raw-depth frames (core tests passed).
- [ ] Validate full-surface visibility, calibrated uncertainty and live relocalization from synchronized images; coarse global viewpoint IDs are not proof of independent per-cell geometry.
- [ ] Gate: live and replay paths produce equivalent processing from the same calibrated frames; invalid poses cannot update coverage.

### P2 — guided acquisition and post-capture reconstruction
- [x] Validate official pinned Open3D C++ CPU SDK on synthetic geometry with two known poses; add reproducible checksum-pinned CI acquisition and mesh tests.
- [x] Verify full CLI and CPU geometry regression in Linux CI on the verified baseline.
- [x] Add bounded spatial/view keyframe selection with deterministic quality tie-breaks, verified archive reread and selection audit; core tests and selected-mesh CLI passed on verified baseline.
- [x] Add bounded per-triangle proximity/support assessment and color-coded centroid PLY; dependency-free and full CLI regression passed on verified baseline.
- [x] Add offline coarse rescan region prioritization, metric targets and CSV/BMP reports; local and rescan CLI regression passed on verified baseline.
- [x] Implement bounded overlapping planar TSDF tiles, rectangular audit index and actual SDK long-plane/empty-tile regression.
- [x] Conservative frustum admission and seam-strip presence diagnostics; local actual SDK replay-equivalence regression passed.
- [x] Bounded bidirectional independent halo section distance and normal diagnostics; actual SDK synthetic regression passed.
- [x] Project localized seam discrepancy and one-sided samples into ranked rescan cells, with distinct reasons, counts and actions (local tests passed).
- [x] Unique single-marker recovery with redundant current observations, tighter inlier gates and exclusion telemetry; core worker tests passed.
- [ ] Verify updated visibility mesh CLI CI, validate seam accuracy/weld quality physically and Windows packaging/redistribution; refine tracking with proven RGB-D odometry or known fiducial pose.
- [x] Freeze a versioned registered-frame archive after acquisition stops, with a completion marker required by replay.
- [x] Add a separate post-capture consensus job using equal-view weighted voxel centroids with explicit support/disagreement gates and hard memory-count cap. Core and optional detector-to-consensus CI passed on the verified baseline.
- [ ] Add cancellable post-capture measured mesh/model finalization and validated identification readiness.
- [ ] Integrate post-capture TSDF or equivalent volumetric fusion, refine alignment, reconstruct observed surfaces, generate textured meshes and preserve unknown/occluded cells. Keep reference CAD geometry separate from measured mesh.
- [ ] Track viewing directions, frame quality, depth confidence, surface normals, reprojection residuals and expected observable surface coverage. Use next-best-view suggestions and a configurable stop condition based on improvement plateau.
- [ ] Add native live preview, coverage overlay, scan rescan requests and separate geometry/BOM completeness indicators; never claim complete hidden geometry.
- [ ] Gate: real sample board mesh and calibrated reference geometry agree within measured uncertainty; repeated identical frames cannot falsely certify completeness.

### P3 — post-capture PCB interpretation and high-resolution imagery
- [ ] Segment board plane and outline in fixture coordinates; support rectangular, irregular and panelized boards, mounting holes and both sides.
- [ ] Acquire calibrated overhead/macro images; rectify and stitch in physical coordinates, estimate distortion and scale uncertainty. Use multi-resolution patches for fine SMD identification.
- [ ] Detect parts via height, silhouette, image features, terminal patterns, and OCR. Handle flush/low components, occlusion, reflective surfaces and unlabeled parts.
- [ ] Associate observations by board-local coordinate and physical instance ID; allow correction, split/merge and top/bottom transforms.
- [ ] Gate: measured 0402/0603/0805/1206 sample set and known connector pitch; measure false detections and quantify uncertainty under different lighting/angles.

### P4 — post-capture CAD matching, local intelligence and engineering handoff
- [ ] Add STEP/IGES tessellation adapter (evaluate Open CASCADE) and DXF outline parser; preserve units, mounting orientation and model provenance. Keep the installed DipTrace library in place; no duplication or distribution.
- [ ] Generate searchable descriptors (body bounds, pin pitch/count, silhouette, visible surface geometry and visual marks). Rank class/package first, exact model later. Distinguish unknown from conflicting evidence and avoid fabricated confidence probabilities.
- [ ] Add local Tesseract OCR initial backend; rotate/contrast crops and correlate silkscreen to nearby physical objects, never treat a reference prefix as proof.
- [ ] Add confirmed model/crop learning, duplicate-instance grouping based on distinct physical location and verified identity; differences in markings and package remain separate candidates.
- [ ] Export reviewed BOM/coordinate files and reconstructed engineering model with unknowns clearly labeled. Add DipTrace/Plex import evaluation.
- [ ] Gate: compare generated BOM against known ground truth on multiple representative boards; log per-class accuracy and operator correction workflow.

### Dependency and attribution notes

- [OpenKinect/libfreenect2](https://github.com/OpenKinect/libfreenect2): existing capture and registration foundation; preserve the project's license and citation notices.
- [OpenCV](https://github.com/opencv/opencv): proposed calibration and image processing.
- [Open3D](https://github.com/isl-org/Open3D): experimental optional reconstruction source backend (local synthetic geometry validated); [RGB-D integration tutorial](https://www.open3d.org/docs/release/tutorial/pipelines/rgbd_integration.html).
- [COLMAP](https://colmap.github.io/): possible separate photogrammetry backend for high-resolution still images.
- [Open CASCADE](https://dev.opencascade.org/): proposed CAD import/tessellation; review licensing and transitive dependencies before distribution.
- [Tesseract](https://github.com/tesseract-ocr/tesseract): proposed local OCR.
- [DipTrace model library](https://diptrace.com/download/libraries-and-3d-models/): operator-provided CAD references, not shipped by this repository.

The experimental OpenCV observer is an opt-in separate target. These dependencies are not included or required by the P0 scan CLI or standard Windows package. Credit upstream research and software, retain all applicable license notices, and keep authorized third-party data private.

## Practical test workflow (manual alignment)

1. In the Kinect viewer start capture or play a recording. Enter Measure on a suitable frame; choose three known orthogonal reference points in the same plane as the desired board ROI. Read the XYZ values in meters (A and B; selecting a third point starts a new pair). Write them down before leaving frozen measurement mode. The precision of displayed values does not establish sensor accuracy.
2. While the frame is frozen, save its colored point cloud (PLY). For another viewing position repeat the procedure and use a distinct view ID only if the actual view differs. If the fixture has shifted, derive new camera-space anchors. Baseline tolerance, ROI, cell size and height interval must reflect actual setup and Kinect limitations.
3. Create a UTF-8 text manifest with this structure (fictional example, not actual gauge measurements):

```text
CFSCAN 1
top 200 100 10 200 100 10 5 80 5 2 0.95
"capture01.ply" 0 0 0 1 0.2 0 1 0 -0.1 1
"capture02.ply" 1 0.1 0 1 0.3 0 1 0.1 -0.1 1
```

Second line fields, in order: side, ROI width mm, ROI height mm, grid cell mm, X baseline mm, Y baseline mm, baseline tolerance mm, height below plane mm, height above plane mm, voxel size mm, required distinct views per cell, planar coverage target fraction. Each frame line is quoted local PLY path (relative to manifest or absolute; use forward slashes or escaped backslashes), viewpoint ID 0–63, origin XYZ meters, X marker XYZ meters, Y marker XYZ meters. Same view ID may be reused for multiple frames. The anchor cross product must point toward the camera; reverse incorrectly ordered markers rather than mirroring the output.

4. With the portable ZIP extracted, run:

```powershell
.\ComponentFinderScan.exe 'C:\PrivateScans\board.cfscan' 'C:\PrivateScans\board-result'
```

Alternatively use `Start-ComponentFinder.ps1 -ScanManifest <manifest> -ScanOutput <new-output-folder>`. Choose a new output directory whose parent already exists. The tool reports increasing coverage after each accepted frame. Open `coverage.bmp` to inspect missing areas, `coverage.csv` for cell metrics, `registered.ply` in a local 3D viewer, and `summary.json` for status. A PLY export from this command is fixture-space output, not a Kinect camera-space input. If the command fails during writing, the new output folder may contain partial files; absence of a successful return means the output is not accepted. No original files are overwritten.

This first slice is deliberately a replayable registration foundation (manual anchors or externally measured marker correspondences). It does not yet produce a board mesh, automatically register live views, measure tiny SMD packages from Kinect depth, or fill the ComponentFinder BOM from the scan. Those are later acceptance gates, not claimed functionality.

## Performance, GPU and resource ownership

The normal Windows build remains CPU-compatible; GPU selection must not be required for opening stored projects, exporting a BOM or processing a scan. The Kinect driver already implements selectable CPU/OpenCL/CUDA depth backends conditional on compilation. CUDA and OpenCL are disabled in default CI. The Modern build workflow now has an explicitly requested `opencl_preview` input for a separate experimental Windows package with the existing OpenCL depth backend enabled. It installs the OpenCL SDK/loader using vcpkg, includes the loader DLL and its notice, audits imports, and checks that both CPU and OpenCL are listed. This workflow does not establish that any specific laptop GPU works: vendor drivers/ICD, actual camera streams and thermals require physical testing. CUDA remains disabled; do not assume that a graphics adapter implies availability of a compute backend.

The viewer attempts CPU fallback if an explicitly selected non-CPU backend fails initialization, before opening the device or recording. Failed allocation remains an error. The actual backend and fallback are shown in stream status; this does not automatically repair a GPU failure during a running stream. In a later live scan worker, pause and checkpoint on device loss, release GPU resources, and restart using a known-good backend after an explicit diagnostic.

### Implemented bounded work and telemetry

- `examples/preview_budget.h` implements a simple hysteresis controller for point-cloud **display** density. After eight consecutive preview-build durations above 30 ms, it raises sampling stride one step (2,3,4,6,8); after thirty consecutive durations below 18 ms, it restores detail one step. No raw depth, registered color, measurement, PLY snapshot or recording is reduced by this controller. Timing measures the conversion/registration/cloud preview worker, not full sensor cadence or UI render latency; it is a feedback signal, not an FPS guarantee. It cannot fix slow stages unrelated to cloud sampling.
- `PreviewBuilder` uses recycled buffers and reports preview-build milliseconds and actual sampling stride. Existing one-pending-frame listener and preview publication remain in place. Do not queue every preview when the UI is slow.
- `Session` increments observed and reviewed cell counters only on transitions, so coverage queries are constant-time rather than scanning the entire grid on every frame. All measured samples still update coverage and height ranges, independent of the bound on retained voxel samples.
- The CLI accepts `--max-voxels N` (1–1,000,000, default maximum). This is a deterministic bound on retained sample count, not a guarantee of process RAM. Re-observing an existing voxel at the cap does not falsely mark the cloud truncated; losing a new voxel does, and prevents the planar target from being marked met. No synthetic geometry is added to compensate. `summary.json` records the configured budget and sample counts. `performance.csv` records input/ROI point counts, frame read and registration wall time in milliseconds, retained voxels and truncation. Offline processing evaluates every input frame; never silently discard evidence to meet a real-time display target.
- `ComponentFinderScan.exe --hardware` reports logical CPU concurrency hint, Windows physical memory and DXGI adapter inventory (hardware/software, dedicated/shared memory capacities). This is a local inventory only. It does not measure GPU utilization, currently free VRAM, thermal state, or compute-runtime support. Non-Windows inventory currently exposes CPU concurrency only.

### Proposed real-time pipeline and performance gates

Keep separate ownership and execution schedules for acquisition, UI/render, lightweight registration, and disk persistence. Full reconstruction and component recognition are explicitly post-capture jobs; do not run OCR, SQL candidate queries, mesh extraction or CAD lookup during the live capture stage. The renderer consumes the latest immutable scene snapshot, while acquisition owns a bounded capture ring and workers consume eligible keyframes. Prefer intentional backpressure: old preview frames may be replaced; rejected or skipped analysis frames must have counters and reasons; retained evidence and explicitly requested recordings must never be silently discarded. Never run a second reconstruction task just because a newer frame arrived while the first is busy.

| Stage | Initial engineering target, not measured guarantee |
| --- | --- |
| UI and render | 30 FPS minimum target; 60 FPS ideal at 16.7 ms budget |
| Kinect capture | Native camera cadence; separate timing from rendering |
| Pose tracking | Per usable frame; drop/reject stale poses rather than fusing them |
| Reconstruction | Bounded keyframes; tune by measured GPU/CPU latency |
| OCR/CAD search | Lower-priority background tasks, cancellable, deadline-aware |
| Disk writes | Bounded batches, free-space checks, explicit recording failure |

- [x] Expose local CPU/GPU inventory; add non-GPU smoke tests.
- [x] Bound registered preview cloud and separate measurement from display quality.
- [x] Add adaptive preview hysteresis and scan timing telemetry with regression tests.
- [x] Add opt-in Windows OpenCL build configuration and startup CPU fallback. GPU package and actual device execution remain unverified until specifically built/tested.
- [ ] Choose Open3D build with CPU and supported GPU backend; verify GPU device/runtime using a small compute operation, not adapter name. The [Open3D tensor reconstruction docs](https://www.open3d.org/docs/latest/tutorial/t_reconstruction_system/index.html) describe CPU/CUDA/SYCL support conditional on backend build. Don't assume all GPU platforms are equivalent.
- [ ] Benchmark CPU vs available GPU backends on representative engineering laptops, recording sustained median/p95 stage latency, drop rates, process RAM, GPU memory budget/usage, power and thermal behavior. Test plugged in and on battery if operators use both. Use actual laptop measurements before setting heat or memory thresholds.
- [ ] Implement a bounded live worker scheduler with cancellable jobs, coherent scene publication and explicit overload decisions; reserve CPU headroom for OS/UI rather than automatically using all logical threads. Cap retained keyframes, mesh sizes and disk usage. Add adjustable Quiet/Balanced/Performance modes with defaults driven by physical benchmarks.
- [ ] Prefer GPU-native buffers/resident volumes, reuse scratch memory, batch transfers and avoid per-frame CPU/GPU copies where supported. Only read back what the UI or export needs. GPU memory pressure should reduce optional preview quality or pause fusion, not silently degrade core evidence.
- [ ] Test fault injection (missing GPU runtime, allocation exhaustion, unplug/reconnect, cancellation, thermal throttling, battery change, disk full, stale camera pose), long-duration soak and UI responsiveness before claiming reliability.

### Operator examples

```powershell
.\Start-ComponentFinder.ps1 -Hardware
.\Start-ComponentFinder.ps1 -ScanManifest 'C:\PrivateScans\board.cfscan' -ScanOutput 'C:\PrivateScans\result' -MaxVoxels 250000
```

Keep standard releases CPU-compatible. For an experimental Windows OpenCL artifact, open GitHub Actions > Modern build > Run workflow, select component-finder and enable opencl_preview. The driver loader is bundled; vendor GPU runtime must already be present. Choose CL or CL KDE in the viewer when available and verify actual backend in status. Return to CPU if camera or driver behavior is unreliable. Do not install or modify system drivers automatically.

### Reusable measured fixture profiles (CFSCAN 2)

Keep fixture profiles in the local workstation/project data directory. The
following is a **synthetic example**, not dimensions of the real stencil frame:

```text
CFFIXTURE 1
bench-a 1 1.6
20 20 10 100 100 1 5 100 2 2 0.75
3
10 0 0 10
11 100 0 10
12 0 100 10
```

Save as `bench-a.cffixture`. The second line is profile ID, positive integer
revision, and measured board-plane offset in mm (positive toward the camera).
The next line is the eleven fixture fields from CFSCAN 1, without the side
prefix. The next line is marker count (0 for a manual-only gauge, otherwise
3–64). Each row gives marker ID, center X and Y in mm, and square edge length
in mm. Markers must be aligned with the fixture axes; first three centers must
be the origin, positive X baseline and positive Y baseline respectively.
Additional markers may be outside the ROI. These IDs are layout metadata for
future detection; no marker dictionary or camera calibration is inferred.

```text
CFSCAN 2
top "bench-a.cffixture"
"view-a.ply" 0 0 0 1 .1 0 1 0 -.1 1
```

The profile path is relative to the manifest, or absolute. CFFIXTURE 1 remains readable; CFFIXTURE 2 adds independent ROI origin offsets (see below). Frame rows retain
the same format, but anchors refer to the measured **gauge plane** rather than
the PCB surface. The rigid plane normal shifts all three anchors toward the
board by the measured offset, without changing depth scale. This assumes
parallel planes; board warpage, tilted fixtures and flipped-board thickness
must be measured separately. An invalid pose/offset fails closed. The program
writes a complete profile snapshot as `fixture.cffixture` and records its ID,
revision and offset in the final JSON. Legacy CFSCAN 1 remains supported.
Do not change a physical fixture without incrementing its revision.

### Bounded CPU/disk overlap

The offline command accepts `--prefetch` (PowerShell: `-Prefetch`) to overlap
one future PLY decode with current registration. Serial remains the default
until measured on the engineering laptops. At most two decoded frame buffers
are resident; the input point limit applies to each. The C++17 future propagates
the decoder's errors and joins before its captured state is destroyed; the
main thread alone owns the mutable scan Session. No frame is silently skipped
or reordered, and all validation still precedes output creation. Stage timings
are per-stage elapsed times, not additive wall time when overlap is enabled.
This is not yet the live capture mailbox, renderer or GPU reconstruction
scheduler. A later live pipeline needs separate bounded lossy preview and
non-lossy evidence queues, explicit cancellation, and measured resource caps.

### Freehand registration foundation (CFFIXTURE 2 / CFSCAN 3)

CFFIXTURE 2 adds two numbers to the identity row, after board-plane offset:
`roi_x_mm roi_y_mm`. These locate the lower-left ROI corner independently
of the gauge origin, using signed millimeters in the gauge frame. Old profiles
default both to zero. This lets the gauge stay outside the actual board area,
e.g. markers fixed to a frame around a scanning mat. All new snapshots use
version 2. Revise the profile whenever physically measured geometry changes.

CFSCAN 3 is for **identified, measured 3D marker centers**, not raw camera images:

```text
CFSCAN 3
top "bench-a.cffixture"
"view-a.ply" 3 10 0 0 1 11 .1 0 1 12 0 -.1 1
"tracking-lost.ply" 0
"view-b.ply" 3 10 .6 0 1 11 .7 0 1 12 .6 -.1 1
```

Each row contains PLY path, number of observations, then repeated marker
ID, X, Y, Z in depth-camera meters. The XYZ must come from the same
camera coordinate frame and exposure as the PLY. Up to 64 markers may
be supplied; absent markers are omitted, not assigned zero positions.
A valid marker layout is mandatory. A future OpenCV/depth registration
adapter will produce these inputs from synchronized imagery; this replay
format presently requires an external source of measured correspondences.

The engine fits a rigid frame to all known versus measured centers using
planar orthogonal Procrustes (3x2 polar factor), with no metric rescaling.
It rejects unknown/duplicate IDs, poor spatial span, reflected orientation,
inconsistent dimensions or residuals. Maximum residual must not exceed the
fixture baseline tolerance, and RMS must not exceed 75% of that tolerance. The all-observation fit
is still the first choice; only on failure does the bounded single-marker
recovery described below run.
The tolerance is a physical measurement gate, not an estimate of absolute
accuracy; validate actual thresholds against physical ground truth. An invalid
observation set never reuses the previous pose. Malformed row syntax fails
the manifest; a syntactically valid but unreliable pose is explicitly skipped
without reading its PLY. At least one valid pose and usable ROI are required.

Tracking state is acquired, tracking, lost, reacquired or unavailable.
Reacquisition is absolute from the fixed gauge, not SLAM/ICP or motion
prediction. A session assigns distinct viewpoint IDs greedily from the
camera position relative to the ROI center: directions within 20 degrees of
an existing direction reuse its ID, including zoom along the same ray. At the
64-ID cap it conservatively reuses the nearest ID. This is a coarse global
coverage heuristic, not proof of independent viewpoints at every surface point.

`pose_events.csv` records every input row's one-based index, marker count,
tracking state, view ID and fit residuals when accepted; appended used marker
count, excluded ID and excluded residual. Rejected rows have
blank fit fields. Coverage and geometry only use accepted rows. File decoding
errors for accepted poses are still fatal and no output is created. Serial and
prefetched replay preserve input order. The native tracking core is reusable
for live acquisition, but real-time detector, camera intrinsics, synchronized
RGB/depth registration, temporal tracking, SLAM and GPU fusion remain TODOs.

### Camera profiles and synchronized frame bundles (Phase 2)

`CFCAMERA 1` records rectified-depth projection and raw distortion provenance.
Example numbers below are synthetic; **use the factory profile automatically
exported from your actual viewer frame**, not these example intrinsics:

```text
CFCAMERA 1
"synthetic-camera" 1 factory unknown
rectified-depth 512 424 400 400 256 212 0.5
0 0 0 0 0
```

Identity row: quoted sensor ID, positive revision, source (`factory` or
`measured`), date YYYY-MM-DD (factory date may be unknown). A legacy replay
does not carry a sensor serial and exports "unknown". Optical row: domain,
width, height, fx, fy, cx, cy in pixels and pixel-center offset. The final row
uses Brown-Conrady coefficient order k1 k2 p1 p2 k3. The Kinect driver uses
half-pixel centers; projection to meters follows its existing
`Registration::getPointXYZ` convention:
x=(u+0.5-cx)*z/fx; y=(v+0.5-cy)*z/fy, z=depth_mm/1000.
The profile retains factory distortion for provenance, not to reapply it to
already undistorted depth. Measured profiles require an explicit valid date;
there is no calibration optimizer yet.

KinectV2Viewer's Snapshot menu includes **ComponentFinder frame bundle (new
folder)**. It writes `camera.cfcamera`, `registered.bmp`, `undistorted.pfm`,
`cloud.ply` and last `complete.txt` (CFBUNDLE 1), all derived from one
retained preview frame set. Never substitute raw PFM or full-resolution RGB
for registered 512x424 color/depth. Frame sets use existing driver registration;
this does not prove hardware exposure synchronization or eliminate motion
artifacts. Use frozen measurement mode if desired. The export refuses existing
destinations. Discard incomplete bundles; the completion marker is not a
cryptographic integrity check. Keep all data private.

#### Optional offline ArUco observer

Use an OpenCV 4.6.0 development installation with contrib ArUco, then
configure `-DCOMPONENT_FINDER_OPENCV=ON`. The optional target is
`ComponentFinderObserve`; Linux CI requests the pinned API version and runs
a generated synthetic marker-to-pose self-test. No OpenCV dependency or DLL is
added to the standard Windows ZIP, and Windows packaging of the observer is
not yet verified. See the [OpenCV 4.6 ArUco API](https://docs.opencv.org/4.6.0/d9/d6a/group__aruco.html).

Print markers from **DICT_4X4_1000** matching the measured fixture IDs; IDs of
unrelated markers are ignored. The initial detector uses registered color at
the depth sensor resolution, subpixel-refined corners and perspective-correct
diagonal intersection for square center. A 3x3 depth neighborhood must lie
inside the marker, have at least five valid samples, and have no more than
30 mm spread (initial provisional gate). Edges shorter than eight pixels and
degenerate/out-of-bounds quadrilaterals are rejected. Median depth is unprojected
using the profile; metric pose residual and geometric validity gates still
apply in the scan engine. This approach can fail under foreshortening,
registration artifacts and reflective/missing depth; do not interpret residuals
as certified absolute accuracy. Larger markers and controlled lighting may
be needed for Kinect's 512x424 registered image.

Run the optional executable against a measured fixture and a complete bundle:

```text
ComponentFinderObserve bench.cffixture view-a.cfbundle
```

It emits one quoted CFSCAN 3 row (absolute local PLY path and measured marker
centers in meters) to stdout, with gate status on stderr. Build a CFSCAN 3
manifest with the fixture header and one row per ordered bundle. A pose-invalid
row remains explicit; the scan engine skips it rather than using stale pose.
The optional observer is an offline single-frame adapter, not the live
tracking scheduler, ChArUco calibration optimizer, RGB-D odometry or fusion
engine. Local dependency-free camera/decoder/marker conversion tests passed;
OpenCV compilation and synthetic detection passed Linux CI on d02f11d; physical data validation remains pending.

### Continuous registered-frame acquisition worker (Phase 2)

With the optional OpenCV 4.6.0 build enabled, the new
`ComponentFinderLive` source-build target opens a powered Kinect v2
directly through libfreenect2. It does not invoke KinectV2Viewer or require
Protonect. The original standard Windows portable ZIP remains dependency-light;
the optional CLI is not installed until OpenCV Windows dependencies/notices
are verified. The CLI is not the final GUI or a volumetric reconstruction.

```text
ComponentFinderLive bench.cffixture new-result-folder --seconds 60 --hz 5 --side top
```

The measured fixture must have at least three DICT_4X4_1000 markers. A single
Kinect can be selected automatically; with multiple devices specify
`--serial ID`. Default CPU depth; `--backend cl|clkde|cuda|cudakde` requests a
compiled optional backend with CPU fallback if initialization fails.
No automatic device-loss recovery is claimed. Defaults: 60 seconds, max five
analysis candidates per second, max one million retained voxels. Limits:
1–600 seconds, 1–10 candidates/s, 1–1,000,000 voxels. Ctrl+C requests a
graceful stop; an approximately five-second valid-frame timeout stops
capture and exports any existing geometry with explicit timeout and nonzero
exit. Device open/worker errors are failures; no successful summary is emitted
for a worker exception. No output overwrites.

**Ownership and resources.** Driver listener uses one pending set. Capture
producer consumes frame groups, validates format/status, rate limits
registration and copies only registered RGB and undistorted depth from a
single group into an owned frame. It reuses registration/filter scratch
buffers. Each group includes monotonic received index and host elapsed
microseconds plus raw color/depth sequence/timestamp ticks; grouping is
not proof of exact sensor exposure synchronization. Camera identity and
calibration are fixed for the session. The analysis worker has one immutable
pending candidate and one in-flight candidate; a newer candidate can
supersede the pending one before analysis. Counters distinguish rate
skipped, invalid, superseded, processed, pose rejected and integrated frames.
Received counters count groups delivered to this CLI, not all raw device
frames; source-level sequence gaps remain a separate TODO. The producer
never blocks waiting for analysis. Only the worker mutates PoseTracker and
Session; it constructs full metric samples after the detector accepts a
fresh pose, using the driver's half-pixel float projection convention.
No stale pose is reused, including after dropped candidates. A graceful stop
drains the pending candidate and joins; destructor cancellation discards
pending work and joins in-flight analysis. The immutable frame interface and
fake detector tests are dependency-free.

**Outputs.** `camera.cfcamera`, `fixture.cffixture`, `coverage.csv`,
`coverage.bmp`, `registered.ply`, `live_frames.csv` (processed-frame
identity, pose state/residuals and timing), `live_stats.json` (stop reason,
actual backend, received/skip/drop/reject/integration counters), and
`summary.json` written last. A no-geometry run returns nonzero with
diagnostics. All outputs remain local. The cap of 6000 submissions bounds
telemetry history; retained geometry and coverage already have explicit
caps. The prototype now retains every admitted registered candidate in a private archive (see below), but has
no separate full-resolution evidence queue, does not resume, and cannot certify
surface/BOM completion. Live and recorded data parity, source sequence
health, actual CPU/GPU performance, physical pose stability, and Windows
observer/live packaging remain open. Local synthetic worker regression
tests cover pose loss/recovery, repeated/out-of-order identities, bounded
queue supersession, draining and injected detector failure; new CLI
compilation and help smoke test are enabled in Linux CI.

### Lossless acquisition archive and ordered post-stop replay (CFARCHIVE 1)

The experimental ComponentFinderLive now writes a private `evidence` directory
inside its fresh output folder. A candidate is admitted when the analysis worker
takes ownership, not when capture publishes to the replaceable slot. Every
admitted frame (even a later rejected pose) is saved **before** marker detection
and integration. Superseded candidates are counted and never archived or
integrated. Archive writes run on the analysis worker, not the USB callback;
disk throughput can reduce the admission rate. This is not a full raw recording,
and the archive does not retain native 1920x1080 RGB or macro imagery yet.

Each `frame-N.cfk` contains 8-byte CFKEYFR1 magic, 32-byte fixed identity
(session index, host microseconds, color/depth sequences and device ticks),
512x424 float32 undistorted depth followed by packed uint32 registered RGB, and
a CRC32 over header and payload. All fields are little endian; the binary32
depth bit patterns, including invalid values, and all color bits round-trip
unchanged. Each frame is 1,736,748 bytes (~1.66 MiB). Camera and fixture snapshots
are protected by CRC32 in the final `complete.txt` (`CFARCHIVE 1`, side, stop
reason, frame count, payload bytes, camera checksum, fixture checksum).
CRC32 detects accidental corruption, not tampering. Frame files and the final
marker are written to temporary files, closed, then renamed within the same
directory. No power-loss/fsync guarantee or interrupted archive recovery is
claimed. The reader rejects incomplete markers, altered profiles, inconsistent
counts, missing/truncated/extended frames, checksum errors and nonmonotonic
identity. No overwrite or resume is supported.

Capture accepts `--archive-mib` (16–16384, default 2048 MiB payload budget).
The actual frame limit is the smaller of the configured budget, available disk
space less a 256 MiB reserve and 6000 frames. Reaching it stops capture with
`archive_limit` and discards any not-yet-admitted pending candidate explicitly.
A per-frame free-space test protects the reserve; unexpected storage failures
abort without a completion marker rather than claiming a successful scan.
Metadata/filesystem overhead and derived output files are outside the payload
budget. At five admitted frames/s, maximum evidence generation is about
8.3 MiB/s; observed throughput and actual resource use need physical testing.

`ComponentFinderReplay <result/evidence> <new-output-folder>` is a separate
optional OpenCV source-build tool that needs no sensor. It reads and validates
one keyframe at a time, using a blocking order-preserving admission method on
the same worker; no replay frame can be superseded. Geometry, coverage, tracking
events and replay telemetry are rederived with no modification to the input
archive. A timeout-finalized archive is explicitly partial and can be analyzed,
but not assumed complete. No output directory is created until all frames have
been read and the worker has successfully drained. The replay does not yet
perform final pose refinement, dense fusion, calibrated high-resolution imagery,
component detection or part lookup. It is an observed-cloud parity baseline and
a source for later reconstruction. Synthetic dependency-free tests verify
bit-exact frames, CRC/profile corruption rejection, incomplete archive
rejection, storage failure propagation, hard frame limit and byte-identical
coverage/registered PLY between capture and ordered replay. Native OpenCV replay build/help passed Linux CI; real hardware capture remains pending.

### Post-capture measured surface consensus (Phase 3 intermediate)

`ComponentFinderFinalize <result/evidence> <new-output-folder>` is a separate
experimental OpenCV-enabled source-build target. It reads only finalized
CFARCHIVE 1 data through the checksummed reader, re-detects fixture markers,
rigidly registers accepted poses, then accumulates measured points inside the
fixture ROI. Pose-rejected frames are not integrated. The sensor, preview
worker, OCR, CAD matching and catalog are not involved. Read and validate all
archived frames before creating the derived result directory.

For each spatial voxel, hold one streaming centroid, color mean, sample count
and Welford within-view squared deviation per voxel-local direction cluster. Each direction
contributes equally to the derived centroid/color regardless of sample count
or repeated frames; samples within a direction are averaged. Across-direction
centroid RMS and maximum deviation from their mean, and within-direction RMS,
remain separate metrics. These describe local agreement at the chosen voxel
scale, **not absolute accuracy, independent calibrated uncertainty, or
proof of true surface completeness**. The offline direction policy uses
actual camera-to-voxel rays, not global session view IDs. Voxel boundaries can split
a real surface, and points inside one voxel can represent multiple surfaces;
no pose optimization, robust outlier removal beyond the support gates, or
interpolation of missing regions is claimed.

Default voxel size comes from the fixture profile, minimum views defaults to
max(2, fixture.min_views), maximum centroid deviation defaults to half the
voxel size. Options: `--voxel-mm 0.5..100`, `--min-views 2..64`,
`--max-spread-mm N` (0 < N <= 100), `--max-pairs N` (1–2,000,000;
default 1,000,000). These are provisional engineering thresholds, not sensor
precision. Limit is the number of voxel/direction entries, not guaranteed
RAM. Exhaustion fails the entire job rather than truncating silently. Storage
is a bounded map, and CSV/PLY exports stream without constructing another
full-sized point cloud.

Outputs:

- `consensus.ply`: derived centroid and equal-direction mean RGB of only
  voxels satisfying distinct-view count and maximum centroid deviation.
  Coordinates in meters. No faces or inferred hidden geometry.
- `voxel_evidence.csv`: all observed voxel aggregates with counts, centroid
  in mm, between/within-view spread and supported/insufficient/disagreement
  state, with appended maximum local representative angle in degrees
  (blank for a single view). Absent voxels are unknown, not free space.
- `consensus_frames.csv`: per input frame marker count, pose state/residuals
  and accepted ROI point count.
- `camera.cfcamera`, `fixture.cffixture`, `source.txt`: local input calibration
  snapshots and source archive path; preserve the input archive separately.
- `model_state.json` (written last, schema 2): view policy and separation
  angle, input/frame counts, thresholds, support
  statistics, capture stop reason, `geometry_complete=false`,
  `ready_for_automatic_identification=false`, `bom_complete=false`. An empty
  supported surface returns nonzero with diagnostic exports. A failed budget,
  corrupt input or other processing error cannot publish a normal model state.

Dependency-free tests prove equal-direction weighting under repeated frames,
support/disagreement, within-view variance, invalid-pose/ROI exclusion and
fail-closed budget. Optional OpenCV synthetic integration test generates two
translated fixture-marker keyframes and validates detector → archive →
consensus result; CI passed on the verified baseline. Physical metrology and uncertainty validation,
pose refinement, a proven volumetric fusion/mesh backend and genuine measured
model readiness remain open. The optional finalizer remains outside the
standard Windows ZIP until OpenCV packaging is validated.


### Experimental CPU TSDF integration (Phase 3)

The optional source target `ComponentFinderMesh` reuses the offline archive
finalizer with an additional [Open3D 0.18.0](https://github.com/isl-org/Open3D/tree/v0.18.0)
CPU `UniformTSDFVolume` (MIT upstream; see its license and dependency notices
before redistribution). It does not change the normal portable build or start
during capture. The standard Ubuntu 24.04 runner lacks the desired SDK package;
the ComponentFinder branch Linux CI now downloads the official versioned
CPU C++11 ABI SDK, checks the observed SHA-256 before unpacking, and builds
the mesh CLI plus synthetic geometry test separately from normal driver tests.
The checksum was calculated locally from the upstream release asset (GitHub
release metadata did not publish an independent digest). No SDK is redistributed.

- The native adapter passes optical-axis depth in meters, packed RGB converted
  to three channels, and a row-major world-to-camera rigid transform. The
  principal point is shifted by the camera profile's half-pixel offset because
  the backend projects integer pixel centers. Invalid depth and points outside
  the measured fixture ROI become zero depth. No stale or rejected pose is used.
- The uniform cubic grid uses the explicitly requested voxel size, one-voxel
  border, three-voxel signed-distance truncation and a hard 8-million voxel
  limit. At most 256 spatially selected ROI-bearing frames are integrated.
  Oversized uniform volumes use the bounded tiled path described below, or fail rather than silently reducing voxel fidelity; larger
  archives are selected within the explicit frame budget, with omissions reported. These are
  count caps, not measured peak-memory or runtime guarantees.
- The mesh is clipped by dropping triangles with any vertex outside the ROI.
  No hole filling, watertight closure, CAD insertion or texture refinement is
  performed. Mesh vertices are in fixture-local meters, with RGB vertex colors.
- TSDF integrates selected frames only; all pose-valid observations still
  contribute to consensus. Overlapping selected views can bias TSDF.
  It requires independently supported consensus voxels
  somewhere in the ROI, not per triangle. Preserve `consensus.ply`,
  `voxel_evidence.csv`, and `consensus_frames.csv` separately and never interpret
  interpolated triangles as independently confirmed surface measurements.
- The state JSON records the mesh backend, filename, units, integrated-frame,
  volume-voxel and triangle counts. Mesh verified, geometry complete, and
  automatic-identification readiness are all false.

The adapter is tested independently of the SDK. The actual Open3D 0.18.0
backend was also compiled and executed locally, using g++ C++17 with strict
warnings, its official CPU SDK and local Debian libc++ runtime. The deterministic
geometry test ray-casts two planar surfaces (0 mm and 20 mm), with translated
and rotated camera poses and a 5 mm fusion grid. It requires at least 20 base and
10 raised interior vertices, checks every vertex is within the fixture ROI,
bounds interior height error to one voxel, and rejects empty/invalid-pose
updates. Result: 1,448 vertices, 2,638 triangles; 96 base and 32 raised interior
vertices, maximum height error 0.053793 mm. The boundary band and unrendered
sidewalls are deliberately excluded from the height-error check. This is a
noise-free software regression, not a physical metrology result.

The full archive-to-mesh test with OpenCV and Open3D passed in Linux CI
on the verified baseline. The updated selection CLI test also passed on the verified baseline. The audit-enabled CLI also passed; the rescan-enabled CLI also passed; the tile-enabled CLI also passed on the verified baseline; admission/seam-strip diagnostics CLI passed on verified baseline; geometric seam CLI passed on verified baseline; localized rescan CLI passed on verified baseline; tracking update CLI passed on verified baseline; local-direction finalizer CLI passed on verified baseline; visibility mesh CLI pending.
Remaining work: verify updated CLI/Windows SDK, compare mesh
coordinates against physically calibrated truth, profile CPU and peak memory,
validate tile seams and improve spatially diverse keyframe selection, refine poses, attach
per-surface support, and enable a separate validated measured-model handoff.
GPU integration is deferred until the CPU path has a measured baseline.


### Post-capture keyframe selection

During the ordered archive validation and consensus pass, each pose-accepted
candidate contributes a fixed 1,024-bit planar footprint, current pose,
coarse view ID, marker RMS, ROI sample count, archive ordinal, frame index
and CRC. The footprint grid uses approximately 25 mm cells, with each axis
capped at 32 cells. A cell denotes at least one valid projected sample,
not complete geometry. The selector greedily prioritizes previously
unrepresented cells, then previously unrepresented cell/view pairs,
full-marker fit before a recovered marker fit, smaller inlier marker RMS,
larger ROI sample count, and earlier archive ordinal. It stops
when no new pair can be contributed or 256 frames are selected. The
chosen frames are reread in chronological archive order, CRC and identity
checked against the first pass, and integrated with their original accepted
poses. No image arrays are retained in the selection candidate list. No
archive changes or data deletion are performed.

The optional mesh result includes `mesh_keyframes.csv`: candidate ordinal,
sensor frame index, direction, marker residual, sample and cell counts,
greedy rank (zero if omitted), selection flag and appended recovered_marker_fit flag. The state JSON includes
the grid size, candidate count, observed/selected cells and observed/selected
cell-view pairs, plus `mesh_selection_budget_limited` when some observed
pairs are not included. All pose-valid original frames still contribute to
the separate measured consensus. Existing archive and consensus formats
remain unchanged; CRC guards accidental changes, not malicious edits.

This first selection policy ignores height, occlusion, texture and detail
within cells. Repeated frames may still improve depth noise; they are not
deleted, and selection must be refined/validated against physical targets.
The selected/observed ratios describe the coarse recorded footprint only:
they cannot certify measured geometry, completeness, or identity. A 300+
duplicate-frame regression verifies that distant regions and alternate
views are not crowded out; the updated synthetic archive CLI exercises
three captured frames, including an identical view, and expects two mesh
integrations and three consensus contributions.


### Mesh surface evidence audit

The TSDF surface is a derived product. Compare it to the separately
calculated voxel consensus (which includes all accepted keyframes, not just
the selected TSDF frames). This is cross-checking two algorithms on shared
observations, not independent metrology.

The bounded lookup indexes one record per observed consensus voxel. It uses
a fixture-sized dense index (at most 8 million 32-bit slots) and at most
2 million compact observation records. For each triangle, examine its three
vertices, three edge midpoints and centroid. For each location, find the
nearest measured voxel centroid within one voxel length in 3D (meters
converted to mm); at most 27 neighboring cells are searched. The closest
centroid, not the closest supported centroid, determines the status. Ties
prefer the less favorable status. The face label is the worst of its seven
sample labels, in the following order:

| Label | Color | Interpretation |
| --- | --- | --- |
| near_multiview_consensus | Green | All seven locations near consensus meeting its voxel-local view and spread gates |
| insufficient_views | Amber | Some locations have too few distinct viewing directions |
| no_nearby_evidence | Gray | Some locations have no nearby recorded centroid, or a degenerate face has no area |
| view_disagreement | Red | At least one nearest centroid has conflicting coarse-view observations |

The audit never removes or recolors the original experimental mesh.
`mesh_evidence.csv` records zero-based triangle index, centroid in mm,
triangle area, seven sample label counts, maximum distance among matched
samples, minimum matched view count and face label. Missing match metrics
are blank, not zero. `mesh_evidence.ply` is a separate binary colored
centroid cloud in meters, one point per face; it is not a surface mesh.
The state JSON reports the radius, seven locations per face, counts and
surface areas by status. Areas are reconstructed mesh areas, not board
coverage or completeness. The 2-million-triangle audit cap fails the job
before result publication. Outputs stream instead of buffering all faces.

This proximity heuristic cannot establish visibility, source accuracy,
surface orientation agreement, independence of observations, or complete
geometry between sampled locations. A nearby centroid may be on a different
surface. Thresholds are provisional; no probability/confidence percentage
is inferred. The model readiness flags remain false. The dependency-free
tests cover height separation, signed height voxels, a competing closer
conflicting centroid, a bridge across missing evidence, area/count reports,
and output limits. The audit-enabled end-to-end CLI passed on the verified baseline; the rescan CLI also passed; the tile-enabled CLI also passed on the verified baseline; admission/seam-strip diagnostics CLI passed on verified baseline; geometric seam CLI passed on verified baseline; localized rescan CLI passed on verified baseline; tracking update CLI passed on verified baseline; local-direction finalizer CLI passed on verified baseline; visibility mesh CLI pending.


### Offline rescan region guidance

The mesh finalizer now produces a schematic fixture-coordinate navigation
map, using the same roughly 25 mm grid (at most 32 cells per axis) as spatial
keyframe selection. All measured consensus voxel centroids and audited
triangle centroids are assigned to their planar cells. Keep separate counts
for each evidence classification; do not replace all-frame evidence with
mesh-only coverage. A cell gets one principal reason by this provisional
priority (highest first):

| Reason | BMP color | Suggested action |
| --- | --- | --- |
| view_disagreement | Red | Check fixture stability/calibration and reacquire from distinct angles |
| seam_geometry_disagreement | Orange | Check registration and acquire overlapping views |
| unobserved_roi | Dark gray | Check if the board actually occupies the area; capture if present |
| mesh_missing_evidence | Purple | Reimage the region from multiple angles |
| seam_one_sided_section | Cyan | Inspect the boundary and capture overlapping views if needed |
| observed_without_mesh | Blue | Review reconstruction and acquire more data if needed |
| insufficient_views | Amber | Capture another distinct viewing direction |
| no_local_flag | Green | Review only, not verified |

Even one contradictory voxel or face flags its cell conservatively. A cell
with mesh but no measured centroid remains unobserved unless a higher-priority
seam disagreement is present (separate counts preserve both). A cell with measured
voxels but no face centroid gets a reconstruction-review flag rather than
an automatic demand to rescan. Every flagged cell is assigned once to a
four-neighbor connected region of the same reason. Regions sort by reason
priority, descending cell count, then first row-major member. The target
is the center of the actual member cell closest to the region's mean
position, not necessarily the bounding rectangle center. The bounding box
may enclose unrelated cells; use the per-cell membership to locate the
actual region.

- `rescan_cells.csv`: metric cell bounds, voxel and face counts, region
  rank and principal reason; appended distance, normal and unopposed seam
  sample counts; rank zero means no local flag.
- `rescan_regions.csv`: priority rank, reason, cell count, metric bounding
  box, member-cell target coordinates, and suggested action.
- `rescan_map.bmp`: schematic color grid, origin at bottom left in fixture
  coordinates. Cell aspect ratio may differ from physical grid pitch.
- State JSON adds filenames, region count, seam-disagreement/unopposed cell counts and grid dimensions; readiness
  flags remain false.

Face audit streams observations directly to the map, without retaining a
second face array or rereading CSV. At most 1,024 cells and 1,024 connected
regions are held. No customer data leaves the workstation. This report
does not infer the board outline, camera visibility, exact next camera pose,
or required standoff; a grayscale unobserved cell may be empty mat.
Green means merely no local flag at this coarse resolution. Hidden or
occluded surfaces can be entirely absent from both mesh and consensus.
No automatic stop, scan revision merging or live guidance is implemented.
Physical validation and finer per-surface visibility remain open.


### Bounded tiled TSDF reconstruction

When the original uniform cubic grid fits the 8-million-voxel cap, retain
that path (one tile). Otherwise partition the fixture XY rectangle into
voxel-aligned half-open cores. Core edge in voxels is the larger of the
shorter XY dimension and Z-span, clamped to 16–192 voxels. Each core has a
four-voxel halo on all sides; Z retains the entire configured height
span. Tile volume resolution is the largest core dimension plus eight and
is capped at 200 cubed. Vertical tiling is not implemented; excessive height
or tile count fails without silently relaxing the voxel pitch.

Admitted selected, checksum-verified frames are reread in archive order
for each tile; the existing metric ROI depth mask and world-to-camera
pose remain unchanged. Only one uniform CPU TSDF volume is alive at a
time. Remove faces outside the fixture and retain overlapping tile faces
only if the triangle centroid belongs to that tile's half-open core.
Concatenate the resulting meshes in fixture coordinates and recompute
normals. Empty tiles remain empty. Halo context reduces intentional
seam strips, but duplicate/misaligned seam vertices, cracks or overlap
can remain; no geometric welding or watertightness claim. The shape
is still experimental. Project all eight corners of the entire cubic
volume (not just the core) using the selected metric pose and corrected
pinhole intrinsics. Cull only when every corner is outside the same
frustum plane, with a two-pixel guard and floating-point epsilon. Do
not cull using observed surface footprints: free-space TSDF evidence may
extend toward the camera. The single-tile path still integrates all selected
frames. Admission is planned before archive rereads; a tile without an
admitted frame does not allocate a volume, and every selected frame must
be represented by at least one tile.

Limits: 64 tiles, 8M voxels per tile, 256 distinct selected frames,
2.048 billion potential voxel/frame visits (sum of tile voxels
times their admitted frame counts), 2M combined mesh triangles and an 8M-slot rectangular
evidence lookup. These are deterministic count limits, not measured peak
RAM, IO or wall-clock guarantees. The combined mesh and measured consensus
remain in RAM. An oversized job fails with a diagnostic rather than
coarsening implicitly. The rectangular audit index no longer rejects a
long narrow fixture merely because its enclosing cube is too large.

For a 1,219.2 x 50 mm fixture, 105 mm height span, 3 mm voxel pitch, the
planner creates 12 tiles: peak 79,507 voxels, total 954,084. This is a
planning count, not a measured memory benchmark. The actual official
Open3D 0.18.0 SDK test uses a 1,100 x 100 mm analytic plane and 5 mm pitch:
11 tiles, 8,322 triangles, reconstructed heights within one voxel,
triangles on both sides of every tested centerline seam band, and an
unobserved end tile stays empty when input depth is masked. The original
small-board stepped-plane regression also passed. These are synthetic
geometry checks; physical seam alignment remains unvalidated.

`mesh_tiles.csv` records tile bounds, volume count, frame integration
passes and owned triangle counts. State JSON retains `mesh_voxels` as
peak per-tile volume voxel count (unchanged for one tile), adds total tile
voxels, tile count and tile frame passes; `mesh_frames` remains the unique
selected-frame count. Added culled-frame counts and elapsed milliseconds
per tile, total reconstruction elapsed milliseconds and potential voxel/frame
visits. Timings include per-tile replay and extraction, but exclude the
earlier consensus/selection pass, output writing and later evidence audit.
`mesh_seams.csv` reports every shared core edge, adjacent tile IDs and
triangle centroid counts in a one-voxel strip on each side, with
both_present, one_sided or both_empty state. This diagnostic does not prove
geometric correspondence, absence of cracks or watertightness.
`mesh_seams_validated` and geometry readiness remain false.

Actual CPU SDK regression: two complementary close views of the analytic
1.1 m board used 14 instead of 22 tile/frame integrations. Triangle indices
and counts matched full replay; vertex positions agreed within 1 nm.
This is a synthetic replay equivalence test, not physical accuracy or
a sustained laptop speed benchmark. Admission-enabled full CLI CI passed on the verified baseline.


### Independent halo geometric seam diagnostics

At extraction time, after ROI filtering but before centroid ownership
cropping, intersect each local tile mesh with each adjacent core's exact
shared plane. Keep nonzero triangle-plane line segments clipped to the
shared along-edge interval, in fixture millimeters, plus oriented unit
face normals. Point tangencies contribute no line. Coplanar triangles are
counted separately because their intersection is an area; such a seam
cannot be certified by a line-only comparison. No extra TSDF volume is
kept alive and the published mesh remains unchanged.

Compare endpoints and midpoint of each section segment with the nearest
opposite segment, in both directions; report sample-count-weighted RMS
and maximum Euclidean separation, and the maximum oriented normal angle
for samples within the distance threshold. On numerical distance ties
prefer the most aligned normal. The provisional diagnostic limits are
half the voxel pitch and 30 degrees, not physical metrology requirements.
These are sampled, not exact continuous Hausdorff distances, and depend
on triangle tessellation. A nearby wrong surface may match; a real
geometric edge may disagree. Do not weld, fill, or alter the mesh.

Bound the entire job to 200,000 retained section segments, 20 million
triangle/seam visits and 20 million point/segment comparisons. For each
seam, reserve the full comparison cost before scoring; on exhaustion
report budget_limited with blank metrics, never a deceptively partial
score. The exhaustive comparison avoids assumptions about matching
triangle topology. It can be replaced by a bounded spatial index later.

The additive `mesh_seam_geometry.csv` reports tile IDs, axis and shared
interval; segment and coplanar counts; sample and disagreement counts;
RMS and maximum separation (mm), maximum oriented normal angle
(degrees), diagnostic limits and state. States are consistent_samples,
disagreement, one_sided, both_empty, coplanar_ambiguous and budget_limited.
Missing metrics remain blank. State JSON links the CSV and counts
disagreement and budget-limited seams. The older mesh_seams.csv is
unchanged. `mesh_seams_validated` remains false; no readiness gate changes.

Independent core tests detect 3 mm separation, reversed normals, missing
and coplanar sections, x/y clipping and budget exhaustion. The pinned
Open3D CPU SDK synthetic 1.1 m plane test reports consistent samples at
all ten seams (numerical near-zero separation), and full and frustum-culled
replay produce matching seam diagnostics. Empty end seams are not scored.
Physical discontinuities and camera drift are not validated by this
synthetic test. Geometric seam CLI CI passed on the verified baseline.


### Localized seam rescan hints

Retain only failed section sample locations in fixture millimeters:
distance disagreement (normal not scored), oriented normal disagreement,
or visible section samples where the opposing section is absent. For
one-sided hints require neither section to be coplanar or budget-limited.
A budget-limited comparison never contributes partial locations. Fully
empty and coplanar-only seams retain their audit labels, not invented
rescan locations. At most three samples per retained segment, bounded by
the prior 200,000 segment cap (600,000 issue samples).

Project each actual sample across the shared plane by one voxel in each
direction, clipped to the fixture, and mark intersected coarse grid
cells along that narrow cross-seam line. Do not mark the whole along-edge
interval. Repeated samples are counts, not independent physical defects;
a sample can increment more than one cell. The three added columns in
rescan_cells.csv preserve the previous column order. Principal reasons
are now ranked as shown above; measured-view disagreement still wins,
and lower-priority seam hints remain visible in separate counts even
when an independent reason wins. Two JSON cell counts report any
distance/normal or unopposed sample coverage, not mutually exclusive
principal reasons. Region and BMP formats are unchanged with additional
reason names/colors. Fixture/view disagreement and missing coverage
are not erased. This is offline guidance, not certified geometry or
automated recapture.

Core tests exercise actual section -> rescan transfer with a localized
3 mm offset and aligned sections elsewhere, reversed normals, both axes,
one-sided observations, independent evidence priority, group membership,
exports and budget/coplanar exclusions. The pinned Open3D analytic
1.1 m plane has no flagged samples at its ten aligned seams. Physical
validation, live navigation and rescan archive revision merging remain
pending. Localized-rescan CLI CI passed on the verified baseline.


### Redundant current-frame marker recovery

The strict metric Procrustes fit remains the first path; malformed,
duplicate and unknown observations are rejected, never repaired. With
5–64 valid observed markers, a failed strict fit can test each possible
single-marker omission, at most 64 extra bounded fits. All inliers must
pass the same layout span, handedness and rigid no-rescale checks, with
maximum residual ≤ 75% and RMS ≤ 50% of fixture baseline tolerance.
The excluded observation must differ by at least twice the tolerance
and three times the maximum inlier residual. Calculate its residual
using the board-relative pose with the calibrated gauge-to-ROI and
board-plane offset reversed. Exactly one candidate may pass; a second
plausible exclusion rejects the whole frame. Three/four-marker fits
retain the strict behavior. No previous pose, multiple exclusion,
prediction or automatic tolerance increase is permitted.

Pose residuals are inlier residuals when recovered; record
`used_markers,excluded_marker_id,excluded_error_mm` as appended fields in
pose_events.csv, live_frames.csv, replay_frames.csv and
consensus_frames.csv. Full fits leave exclusion blank; rejected fits
leave all three blank. The observer emits all observations unchanged
and reports recovery on stderr. The mesh candidate CSV appends
recovered_marker_fit, and equivalent spatial/view coverage favors the
full fit before comparing residuals. Recovered frames may contribute
unique coverage. Finalizer state includes single_marker_recovered_frames.
No capture archive format or readiness flag changes.

Synthetic core tests cover exact clean data, a tilted shifted fixture
with a 30 mm outlier, insufficient redundancy, malformed IDs, invalid
coordinates, two inconsistent observations, competing exclusions and
loss/reacquisition. Worker tests show a recovered frame integrates and
a rejected one cannot change the retained model. The optional OpenCV
detector self-test adds five printed synthetic marker images with one
incorrect depth patch; detector/CLI CI passed on the verified baseline. Physical thresholds require calibration tests; a
consistent but biased fit can still pass. This is not markerless SLAM,
temporal odometry, or a demonstration of physical metric accuracy.


### Voxel-local angular evidence (offline consensus, schema 2)

The camera optical center is transformed into fixture millimeters by the
same accepted rigid pose used for the depth samples. For every observed
voxel, normalize its center-to-camera ray. Assign it to the most aligned
fixed representative if within 20 degrees; otherwise append a local
direction cluster, at most 64 per voxel. The first accepted ray of
each cluster stays fixed, preventing gradual representative drift.
At the cap, reuse the closest representative. Compute this assignment
once per observed voxel per frame; pixels in a voxel share the
assignment. The validated session-wide view ID remains available
for capture telemetry and coarse TSDF keyframe selection but does not
establish local consensus support. The ordered archive makes the greedy
clustering deterministic; different ordering can change the clustering.
Local view representatives are separated, not a proof of independent
measurement errors or normal incidence.

Equal cluster weighting and centroid spread gates are unchanged.
A bounded ordered voxel map holds vectors of view accumulators (the
existing explicit pair budget now counts local clusters); vector
allocation overhead and capacity are not a measured RAM guarantee.
Cache minimum representative dot product when creating clusters so
reporting their maximum angle adds no quadratic export pass.
Exhaustion invalidates the job, as before. CSV columns are appended,
not reordered. Model state schema increments to 2 because existing
view_count and downstream evidence labels now mean local direction
clusters rather than global session labels. It records
consensus_view_policy=voxel_local_fixed_ray_clusters and
consensus_view_separation_deg=20. Older derived outputs can be
regenerated from their unchanged source archive.

A 1.2 m synthetic board at 500 mm standoff with 200 mm lateral
camera travel has two separated views of the near patch but one
cluster at the distant patch under the same global label. Other tests
verify changed global labels and nearly collinear zoom cannot create
support; equal weighting, local disagreement, map labels and budget
failure still work. This only measures angular diversity at observed
voxels; it does not determine occluded geometry, board outlines,
surface normals, incidence or a complete model. Local-direction finalizer/mesh
CLI CI passed; physical thresholds and resource usage remain unverified.


### Projective mesh visibility diagnostic

After mesh reconstruction, replay a bounded subset of the same
checksum-verified selected archive frames. For each extracted triangle
centroid (fixture mm), transform by the accepted rigid pose to camera
coordinates and project with corrected integer-center Kinect intrinsics.
Use the raw registered optical-axis depth, not ROI-masked TSDF depth, so
even an occluder outside the ROI can hide the candidate. A full 3x3
pixel neighborhood is required, with at least five valid depth samples.
If its spread exceeds twice the provisional tolerance, record a depth
edge rather than averaging across an occlusion. Otherwise use median
depth and compare with expected camera Z. A nearer depth suggests
occlusion; a farther depth suggests conflict with the candidate
surface; absent/invalid depth, outside image and degenerate triangles
are separate states. These are point samples, not full triangle
visibility or proof of free space.

When depth agrees within max(5 mm, voxel pitch), compare the oriented
triangle normal with the centroid-to-camera ray. Angle <=60 degrees
is a front match, 60–90 degrees a grazing match, and a nonpositive
dot product a backface match (possibly mesh winding disagreement).
Report all outcomes independently for every face and best front
incidence if defined. These are provisional diagnostic limits, not a
calibrated Kinect uncertainty model. Do not use depth-match counts as
independent angular evidence: all tested frames are reconstruction
sources. No geometry, evidence label, readiness or rescan-map changes.

Limit the entire audit to 20 million face/frame tests and <=256
mesh-selected frames; when necessary uniformly sample the ordered
selected-frame list, keeping end indices when two or more fit (midpoint
when one fits). Every audited frame scores every triangle, not only a
prefix. Frame buffer is released after each pass; per-face state is
nine uint16 counters and a float (bounded by 2M triangle cap, not
measured RAM). `mesh_visibility_frames.csv` records actual archive
ordinals and frame IDs; `mesh_visibility.csv` records face-indexed
counts and best front angle in degrees (blank if unavailable). State
JSON schema 2 receives additive fields for sampled/available frames,
budget-limited status, diagnostic thresholds, mutually exclusive
front/grazing/backface/unmatched categories in that priority order,
and nonexclusive conflict/occluded counts. A matched face can also be
occluded or contradicted in another tested frame. Omitted frames are
not treated as observations.

Core synthetic tests cover front/grazing/backface, invalid/mixed
depth, nearer and farther surfaces, out-of-frame, degeneracy, invalid
pose, CSV and explicit work subsampling. The actual pinned Open3D plane
regression verified raw-depth agreement for all 8,322 extracted triangle
centroids and no depth conflicts in the analytic plane.
Full mesh CLI CI and physical validation remain pending; future work
will localize conflicting observations in revision-safe rescan guidance.
