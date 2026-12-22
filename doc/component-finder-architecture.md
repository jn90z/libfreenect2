# ComponentFinder engineering architecture and implementation backlog

Maintainer: Joseph Niksa. This branch is a PCB reverse-engineering application; the upstream Kinect v2 driver remains a separate reusable dependency. Development is offline-first. Use only authorized, local model data. Do not include customer boards, photographs, CAD assets or project files in Git.

## System boundaries and decisions

| Layer | Responsibility | Implementation now |
| --- | --- | --- |
| Acquisition | Timestamped color, IR and metric depth; ownership and lifetime | Existing libfreenect2 + KinectV2Viewer, PLY snapshots and recording/replay |
| Calibration | Intrinsics, distortion, fixture fiducials and per-frame pose | Existing factory calibration; manual three-anchor rigid fixture pose in scan core |
| Registered scan | Bounded frame processing, coverage and observed geometry | Native C++17 scan session and CLI |
| Reconstruction | Robust tracking, volumetric fusion, mesh and visibility | Planned Open3D adapter; existing registered cloud is NOT fused mesh |
| PCB interpretation | Board plane, outlines, component instances, silkscreen association | Manual image observations; automated segmentation planned |
| Reference library | Model metadata, geometry search, learned crops | Local SQLite catalog, CAD inventory, basic dimension matching |
| Review and BOM | Evidence, operator selection, verified vs unknown MPN | Existing ComponentFinder GUI and CSV export |
| Private workspace | Scan inputs, per-project outputs, database and authorized CAD references | Local folders; not transmitted automatically |

Prefer reuse over writing new general-purpose computer vision or reconstruction algorithms. Keep the driver independent of CAD, GUI, OpenCV and Open3D. Integrate optional backends at the application layer behind narrow interfaces. Evaluate native Windows build size, startup latency, reproducible dependency versions, runtime licenses and CPU-only operation before adding a dependency to the standard portable ZIP.

### Module guide

- `examples/component_finder/project.h`: inspection identities, observations, scale, validation and BOM export.
- `examples/component_finder/catalog.h`: SQLite migrations, package models, approved crops and CAD reference inventory.
- `examples/component_finder/model_library.h`: candidate geometry evidence and ranking, no manufacturer inference from dimensions.
- `examples/component_finder/scan_session.h`: fixture profile, coordinate transform, coverage grid, bounded registered sample cloud.
- `examples/component_finder/scan_io.h`: versioned manifest, strict Kinect viewer PLY adapter, CSV/BMP/PLY/JSON adapters.
- `examples/component_finder/ComponentFinderScan.cpp`: native offline scan command line. Runs without Kinect hardware for recorded/synthetic data.
- `examples/component_finder/ComponentFinder.cpp`: operator inspection and CAD candidate review GUI.
- `examples/KinectV2Viewer.cpp`: existing native live/replay UI; frozen measurement panel now displays XYZ anchor coordinates in meters.
- `tests/component_scan_test.cpp`: portable regression tests for metric transforms, invalid pose, multi-view coverage and file adapters.

## Coordinate system and evidence contract

Camera-space samples use meters, +X right, +Y down, +Z forward (factory Kinect depth-camera frame). The fixture-space origin is on the chosen PCB surface, +X and +Y follow two orthogonal marker baselines, +Z points outward toward the camera. Internal coverage calculations use millimeters; exported registered PLY uses meters. Frame alignment must be a rigid transform, not a rescaling to force known dimensions to agree. Three anchors must correspond to known physical gauge points and the board reference plane (not an uncompensated mat below the board).

The first scan module records measured samples only, within a rectangular ROI and a height interval. A coarse grid records distinct operator-assigned viewpoint IDs per cell. Repeated frames using the same ID do not increase view count. Red = no samples; amber = observed but insufficient distinct views; green = configured view-count target satisfied. Green is **not** proof of true surface completeness, measurement accuracy or identity. Occluded regions remain unknown. Side A and side B must be separate manifests until a calibrated flip transform is implemented. Returned PLY is a registered downsampled cloud of observed points, not a reconstructed mesh.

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
- [ ] Add OpenCV adapter for ArUco/ChArUco detection, camera intrinsics and distortion; solve fixture pose using known marker coordinates, reprojection checks, and pose confidence.
- [ ] Define durable fixture profiles (initial 29 x 59 inch frame is a physical design concept, usable ROI must be measured). Record marker identifiers, orientations, known dimensions, board-plane offset and per-camera calibration version.
- [ ] Add capture interface with typed timestamps, intrinsics, distortion, source frame identity, registration status, immutable frame buffers and replay source; retain existing Kinect code.
- [ ] Attach direct RGB/depth capture worker to ComponentFinder rather than invoking separate viewer. Bound queues, report frame drops and allow cancellation.
- [ ] Add project-local scan session manifest, keyframe store and resume support; keep per-project media separate from learned SQLite catalog.
- [ ] Automatically derive viewpoint bins from measured camera pose and direction, quality-gate repeated views; distinguish coverage, observed geometry and uncertainty.
- [ ] Gate: live and replay paths produce equivalent processing from the same calibrated frames; invalid poses cannot update coverage.

### P2 — reconstruction and guided scanning
- [ ] Evaluate Open3D C++ optional backend with pinned prebuilt binaries/packages. Use RGB-D odometry or known fiducial pose; do not duplicate the underlying reconstruction algorithms.
- [ ] Integrate TSDF or equivalent volumetric fusion, reconstruct observed surfaces, generate textured meshes and preserve unknown/occluded cells. Keep reference CAD geometry separate from measured mesh.
- [ ] Track viewing directions, frame quality, depth confidence, surface normals, reprojection residuals and expected observable surface coverage. Use next-best-view suggestions and a configurable stop condition based on improvement plateau.
- [ ] Add native live preview, coverage overlay, scan rescan requests and separate geometry/BOM completeness indicators; never claim complete hidden geometry.
- [ ] Gate: real sample board mesh and calibrated reference geometry agree within measured uncertainty; repeated identical frames cannot falsely certify completeness.

### P3 — PCB interpretation and high-resolution imagery
- [ ] Segment board plane and outline in fixture coordinates; support rectangular, irregular and panelized boards, mounting holes and both sides.
- [ ] Acquire calibrated overhead/macro images; rectify and stitch in physical coordinates, estimate distortion and scale uncertainty. Use multi-resolution patches for fine SMD identification.
- [ ] Detect parts via height, silhouette, image features, terminal patterns, and OCR. Handle flush/low components, occlusion, reflective surfaces and unlabeled parts.
- [ ] Associate observations by board-local coordinate and physical instance ID; allow correction, split/merge and top/bottom transforms.
- [ ] Gate: measured 0402/0603/0805/1206 sample set and known connector pitch; measure false detections and quantify uncertainty under different lighting/angles.

### P4 — CAD matching, local intelligence and engineering handoff
- [ ] Add STEP/IGES tessellation adapter (evaluate Open CASCADE) and DXF outline parser; preserve units, mounting orientation and model provenance. Keep the installed DipTrace library in place; no duplication or distribution.
- [ ] Generate searchable descriptors (body bounds, pin pitch/count, silhouette, visible surface geometry and visual marks). Rank class/package first, exact model later. Distinguish unknown from conflicting evidence and avoid fabricated confidence probabilities.
- [ ] Add local Tesseract OCR initial backend; rotate/contrast crops and correlate silkscreen to nearby physical objects, never treat a reference prefix as proof.
- [ ] Add confirmed model/crop learning, duplicate-instance grouping based on distinct physical location and verified identity; differences in markings and package remain separate candidates.
- [ ] Export reviewed BOM/coordinate files and reconstructed engineering model with unknowns clearly labeled. Add DipTrace/Plex import evaluation.
- [ ] Gate: compare generated BOM against known ground truth on multiple representative boards; log per-class accuracy and operator correction workflow.

### Dependency and attribution notes

- [OpenKinect/libfreenect2](https://github.com/OpenKinect/libfreenect2): existing capture and registration foundation; preserve the project's license and citation notices.
- [OpenCV](https://github.com/opencv/opencv): proposed calibration and image processing.
- [Open3D](https://github.com/isl-org/Open3D): proposed optional reconstruction backend; [RGB-D integration tutorial](https://www.open3d.org/docs/release/tutorial/pipelines/rgbd_integration.html).
- [COLMAP](https://colmap.github.io/): possible separate photogrammetry backend for high-resolution still images.
- [Open CASCADE](https://dev.opencascade.org/): proposed CAD import/tessellation; review licensing and transitive dependencies before distribution.
- [Tesseract](https://github.com/tesseract-ocr/tesseract): proposed local OCR.
- [DipTrace model library](https://diptrace.com/download/libraries-and-3d-models/): operator-provided CAD references, not shipped by this repository.

These listed future dependencies are not included or required by the P0 scan CLI. Credit upstream research and software, retain all applicable license notices, and keep authorized third-party data private.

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

This first slice is deliberately a replayable, manual-registration foundation. It does not yet produce a board mesh, automatically register live views, measure tiny SMD packages from Kinect depth, or fill the ComponentFinder BOM from the scan. Those are later acceptance gates, not claimed functionality.
