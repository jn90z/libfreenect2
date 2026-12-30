# ComponentFinder — PCB reverse-engineering workstation

**Branch:** `component-finder` · **Maintainer:** Joseph Niksa ([@jn90z](https://github.com/jn90z)) · **Status:** Development preview

ComponentFinder is an offline-first native Windows engineering workstation for starting a preliminary BOM from a physical assembled circuit board. The intended workflow is freehand scanning with Kinect v2 for coarse 3D geometry, calibrated high-resolution/macro imagery for small components and markings, then finalized measured reconstruction, comparison with an authorized local CAD/component database, and an interactive BOM that improves during post-scan analysis and operator review.

This is an independent development branch of the modernized [OpenKinect/libfreenect2](https://github.com/OpenKinect/libfreenect2) fork. The existing Kinect capture viewer is preserved. The default branch is not changed by ComponentFinder development.

## Current development checkpoint

**Last change:** Added a bounded projective mesh visibility audit. Reproject each extracted triangle centroid into checksum-verified raw archived depth images, classify front-facing/grazing/back-facing depth matches, nearer occluders, farther-depth conflicts, missing/mixed depth and out-of-frame/degenerate geometry. Preserve every class as counts rather than overwriting conflicting evidence. Uniform archive-order frame sampling enforces a 20 million face/frame-test cap; explicitly report omitted frames. Added `mesh_visibility.csv` and audited-frame provenance. Actual pinned Open3D 1.1 m synthetic plane: all 8,322 triangle centroids depth-matched. This is a diagnostic against reconstruction source images, not independent physical validation or full-face coverage.

**Last verified code baseline:** [`050a64d`](https://github.com/jn90z/libfreenect2/commit/050a64d7f1c765eb462b711e31fde2e872c12bc0) — Windows and Linux CI passed, including the voxel-local angular evidence, finalizer and mesh CLI.

| Validation | Status |
| --- | --- |
| Windows and Linux CI (verified baseline) | Passed |
| Core projective visibility, consensus, evidence and rescan regressions (current code) | Passed locally with C++17 strict warnings |
| Actual Open3D plane visibility and reconstruction geometry (current code) | Passed locally on pinned CPU SDK |
| Updated full mesh CLI | New CI pending |
| Physical Kinect, marker tolerances, macro camera and surface accuracy | Pending |
| Laptop GPU and sustained resource benchmarking | Pending |

[Verified CI run](https://github.com/jn90z/libfreenect2/actions/runs/52638709767) · [ComponentFinder-preview-x64 artifact](https://github.com/jn90z/libfreenect2/actions/runs/52638709767/artifacts/18195120770) · [All builds](https://github.com/jn90z/libfreenect2/actions/workflows/modern-build.yml)

The verified Actions artifact was 2,822,118 bytes (~2.69 MiB compressed, not installed size). Artifacts expire; use the workflow list to find a newer successful run. This is not a stable release. Passing synthetic and CI tests does not establish measurement accuracy or physical compatibility.

**Next implementation target:** Verify the projective-visibility CLI CI, connect localized depth conflicts and grazing-only hints to operator review/rescan guidance, and add revision-safe targeted replay/rescan capture. Continue pose/measurement confidence, measured resource benchmarks, physical metrology, native high-resolution/macro evidence and GUI review. No automatic identification until the measured-model quality gate is implemented and validated.

## Processing policy — scan first, identify later

| Stage | Runs while capturing? | Output and gate |
| --- | --- | --- |
| Acquire and guide | Yes | Calibrated, timestamped RGB/depth/macro evidence; lightweight registered preview, pose and quality feedback; operator stops when observable coverage and image quality are sufficient |
| Finalize measured model | No | Refine registration, fuse selected keyframes, rectify/stitch macro imagery, align board faces, quantify uncertainty and preserve unknown regions; produce a versioned measured model |
| Analyze and identify | No | Segment physical components, measure packages, OCR markings/silkscreen, rank locally stored CAD/part candidates once useful evidence exists |
| Review and export | No | Operator resolves ambiguity, confirms candidates or leaves unknowns; BOM progressively improves during review and targeted reanalysis |

No OCR, model similarity inference, CAD loading/indexing, catalog lookups or public-data downloads are automatically scheduled during acquisition. Capture-time fiducial detection and geometric quality checks are not component recognition. Lightweight preview need not be the final scan resolution. Retain sufficient high-quality evidence to refine the result after capture without keeping every preview frame. If finalization reveals insufficient quality/coverage, guide a targeted rescan; invalidate/recompute affected derived measurements and candidates against the new scan revision, while retaining prior evidence and explicitly reviewing any affected confirmations. Do not falsely certify hidden surfaces or exact part identities. The existing manual photo/BOM workflow remains available independently of automatic scanning.

## Development roadmap and TODOs

A checked item indicates an implemented scope backed by code or documented verification; it does not imply physical validation. Unchecked items remain open. Phases overlap: existing manual inspection and local catalog features provide useful early functionality while the acquisition/reconstruction pipeline is developed.

### Phase 0 — Native portable Kinect foundation (hardware validation pending)

- [x] Preserve upstream Kinect v2 capture, factory registration and native C++17 portable viewer.
- [x] Support RGB, infrared, depth, point clouds, measurement, capture and compressed recording/replay.
- [x] Add CPU-compatible standard builds, bundled user-mode DLLs, package integrity checks and automated Windows/Linux CI.
- [x] Add adaptive point-cloud display density, CPU fallback at backend initialization and local hardware inventory.
- [ ] Validate real Kinect v2 capture, reconnect, USB drivers, clean Windows 10/11 and sustained resource use on engineering laptops.
- [ ] Validate optional OpenCL/CUDA depth backends on physical supported GPUs; standard builds remain CPU-compatible.

### Phase 1 — Manual inspection, local catalog and registered scan foundation (implemented preview)

- [x] Native Windows ComponentFinder GUI: import top/bottom photos, calibrate image scale, mark components, edit reference designators and attach additional evidence.
- [x] Save/reopen inspection projects and export CSV BOM with unknown and unverified identities preserved.
- [x] Provide vendor-neutral package hints and basic 3/4-digit/R-decimal resistor marking hints.
- [x] Create a private SQLite catalog with nominal package templates, local TSV imports and approved reference geometry/crops.
- [x] Inventory authorized local DipTrace and other CAD files; optional binary STL bounds for confirmed millimeter/Z-up models.
- [x] Rank measured package/CAD candidates by geometry; operator can select candidate manufacturer/MPN without auto-verifying it.
- [x] Register captured PLY frames with rigid manual three-anchor pose; export observed cloud, planar coverage CSV/BMP and completion JSON.
- [x] Store versioned fixture ID/revision, measured marker layout, board-plane offset and independent ROI origin in reusable profiles.
- [x] Fit rigid camera pose from multiple externally identified 3D marker centers; reject inconsistent, missing/degenerate or mirrored evidence.
- [x] Report acquisition, tracking loss and reacquisition in replay; skip unreliable poses without integrating stale data.
- [x] Assign coarse session viewpoint IDs by camera direction (initial 20° separation; zoom along the same ray does not add a view).
- [x] Bound voxel/point budgets; optional single-frame decode prefetch, timings and synthetic regression tests.
- [ ] Physically validate measured fixture, board height compensation, metric repeatability and package-scale uncertainty.

### Phase 2 — Automatic calibrated acquisition and freehand tracking (next)

- [x] Define durable rectified-depth camera profiles: sensor identity, image dimensions, intrinsics, raw distortion provenance, pixel-center convention and calibration revision/date (factory date and legacy replay serial may be unknown).
- [x] Add same-retained-frame bundle export: registered color BMP, undistorted depth PFM, PLY, factory camera profile and completion marker (Windows build passed; physical validation pending).
- [x] Implement and locally regression-test rectified marker-pixel to metric 3D center conversion, rejecting missing, discontinuous or poorly supported depth.
- [x] Implement optional pinned OpenCV 4.6.0 ArUco observer and pass Linux synthetic detector-to-pose CI; initial dictionary is DICT_4X4_1000.
- [ ] Add ChArUco calibration and dictionary metadata/configuration; physically validate detector recognition.
- [ ] Physically validate synchronized registered-color/depth detections as metric correspondences, including perspective, range, glare and reprojection checks; extend to calibrated color/macro pose with correct extrinsics.
- [ ] Prove the detector-to-pose path with synthetic/recorded fixtures, including partial visibility, glare, oblique views, missing markers and wrong correspondence.
- [x] Implement a native bounded registered-frame analysis interface: owned immutable input, monotonic session identity, host and device timestamps, fixed sensor/calibration profile, gated tracking state and telemetry.
- [x] Implement ordered sensor-free replay of finalized CFARCHIVE 1 keyframe archives through the same bounded worker; local synthetic detector tests show identical coverage and registered PLY. Optional native OpenCV replay build/help passed; real-frame parity pending.
- [x] Implement experimental direct Kinect capture CLI, no separate viewer process; rate-limited registration, optional compiled depth backend with CPU fallback, Ctrl+C/duration stop and local export (Linux build passed; physical capture pending).
- [ ] Integrate native live acquisition/coverage controls into ComponentFinder GUI; validate freehand movement, distance and orientation with physical fixture.
- [ ] Connect calibrated macro/USB camera and still-image sources; distinguish their measurement resolution and camera transforms.
- [x] Implement and locally test single-pending-candidate acquisition queue, superseded frame accounting, graceful drain and worker failure propagation.
- [x] Implement private lossless archive for all admitted registered Kinect worker frames (including rejected poses), per-frame CRC32, profile checksums, explicit disk budget/reserve and completion marker written last. Superseded candidates are not archived.
- [ ] Add explicit operator-selected high-resolution/macro evidence and a separately bounded non-lossy persistence queue, cancellable GUI controls and comprehensive source drop/sequence-gap reporting.
- [x] Store capture-local registered keyframes and profile snapshots for post-stop replay; reject incomplete/corrupt archives.
- [ ] Add project-local scan revisions, resumable acquisition, incomplete-archive recovery and evidence checkpointing.
- [x] Add unique single-marker recovery when five or more known markers are visible, explicit inlier/exclusion telemetry and full-fit keyframe preference (Windows/Linux CLI CI passed on verified baseline).
- [ ] Add tracking continuity, live relocalization and per-surface viewing/uncertainty tracking; evaluate existing RGB-D odometry/ICP rather than reinventing SLAM.
- [ ] **Acceptance gate:** Same calibrated recorded frames and live path yield equivalent registration; tracking loss never changes the retained model.

### Phase 3 — Guided acquisition, post-capture reconstruction and accuracy

- [x] Add dependency-free fusion input adapter: metric depth, corrected camera intrinsics, valid pose transform, ROI mask and fixed voxel-count budget (local tests passed).
- [x] Validate official Open3D 0.18.0 CPU backend against analytic stepped geometry from two poses (local SDK regression passed); pin the Linux SDK archive SHA-256 and add automated SDK/mesh regression steps.
- [x] Verify full archive-to-mesh CLI and CPU geometry regression in Linux CI (verified baseline).
- [x] Implement bounded spatial/view keyframe selection, checked reread and selection audit CSV (local and updated CLI CI passed on verified baseline).
- [x] Add per-triangle local consensus proximity audit, support/disagreement/missing labels, color-coded centroid preview and face/area summaries (core and full updated CLI CI passed on verified baseline).
- [x] Implement offline coarse rescan map and ranked connected-region suggestions with metric location, action, CSV/BMP outputs (core and updated CLI CI passed on verified baseline).
- [x] Implement bounded overlapping planar TSDF tiles and rectangular evidence audit; local core and actual Open3D long-plane, seam-band and empty-tile tests passed; tiled CLI CI passed on verified baseline.
- [x] Conservative full-volume frustum admission with bounded work, replay-equivalence regression, per-tile timing and seam-strip presence reporting (verified baseline CI passed).
- [x] Add bounded bidirectional cross-section distance/normal diagnostics for independently reconstructed neighboring tile halos (core and SDK tests and CLI CI passed on verified baseline).
- [x] Localize distance/normal seam discrepancies and observable one-sided sections, integrate into ranked rescan map and export separate counts (Windows/Linux CLI CI passed on verified baseline).
- [ ] Validate geometric correspondence/weld quality physically, measure resource benchmarks and test selection, surface audit and rescan; Windows SDK packaging/redistribution pending.
- [ ] Implement lightweight live registered geometry/coverage preview, independent of final reconstruction resolution.
- [x] Finalize versioned capture archive after admitted frames drain; sensor-free replay rejects incomplete archives.
- [x] Implement offline measured-surface consensus intermediate with equal weighting across coarse directions, per-voxel support/disagreement, hard voxel/view memory-count budget and deterministic CSV/PLY exports (core and OpenCV synthetic finalizer CI passed on verified baseline).
- [x] Use voxel-local angular viewing clusters for offline consensus and report local separation (Windows/Linux CLI CI passed on verified baseline).
- [x] Export explicit measured-consensus state with geometry completeness and automatic-identification readiness false; retain fixture/camera snapshots and source archive path.
- [ ] Implement validated final measured mesh/model handoff and automatic component analysis gate; preserve revision dependencies across targeted rescans.
- [ ] Implement post-capture RGB-D fusion (TSDF or equivalent), refined pose alignment, measured surface/mesh generation and texture updates.
- [ ] Integrate a responsive native 3D display with coverage, tracking state and missing/uncertain surface overlays.
- [x] Add bounded triangle-centroid raw-depth reprojection, incidence/occlusion/conflict diagnostics and audited-frame CSV (core and actual Open3D SDK tests passed; updated mesh CLI CI pending).
- [ ] Add live next-best-view guidance, board-outline/visibility-aware rescan requests, revision capture and configurable scan-completion criteria based on independent evidence and diminishing improvement.
- [ ] Preserve unknown/occluded regions; never fill unseen geometry as verified or confuse CAD candidates with measured surfaces.
- [ ] Add bounded asynchronous CPU/GPU scheduling, frame-time and memory budgets, throttling and device-loss recovery; reserve capture resources for tracking, preview and evidence persistence. Run expensive finalization and analysis as separate cancellable jobs, not on the acquisition scheduler.
- [ ] Benchmark sustained acquisition, rendering, reconstruction and thermal behavior on actual laptop CPU/GPU hardware.
- [ ] **Acceptance gate:** Calibrated physical board/model is repeatable within measured uncertainty; repeated near-identical images cannot falsely establish completeness.

### Phase 4 — Post-scan PCB segmentation, component measurements and OCR

- [ ] Identify board plane, outline, mounting holes and panelized/irregular boards; establish board coordinates and top/bottom flip transform.
- [ ] Rectify and stitch calibrated macro imagery in physical coordinates, including distortion and scale uncertainty.
- [ ] Automatically propose physical component instances using height, outline, texture, terminals, pitch and image features.
- [ ] Track same instance across views without duplication; allow operator split/merge/corrections.
- [ ] Distinguish resistors, capacitors, LEDs, diodes, ICs, connectors and soldered mechanical parts; retain ambiguous classes.
- [ ] Identify package families and dimensions (0402/0603/0805/1206 etc.) with measurement uncertainty; do not infer tiny package dimensions solely from Kinect depth.
- [ ] Add offline OCR for silkscreen/refdes and component markings; combine multiple views/rotations and operator corrections.
- [ ] Expand resistor code interpretation (including EIA-96); avoid guessing values for unmarked components.
- [ ] **Acceptance gate:** Compare detected locations, package dimensions, pin counts/pitch and OCR with ground-truth representative boards and known reference samples.

### Phase 5 — Post-scan local CAD matching, progressive intelligence and private enrichment

- [ ] Parse/tessellate authorized STEP/STP/IGES models; support DXF outlines and additional STL formats with explicit units and orientation.
- [ ] Build searchable geometry descriptors: body bounds, silhouettes, visible shape, pin pitch/count, mounting height and feature signatures.
- [ ] Compare scanned, soldered component geometry with only the observable regions of reference models.
- [ ] Add local visual similarity matching using stored approved crops, OCR, geometry and package classes.
- [ ] Rank competing package/manufacturer/MPN candidates with supporting and contradicting evidence; update rankings during post-scan analysis, engineer review and targeted rescans.
- [ ] Confirm, reject or correct candidates through operator feedback; reuse approved learning across projects without silently promoting guesses to verified facts.
- [ ] Support authorized local manufacturer drawings/catalog imports and public bulk updates with provenance, versioning and deduplication.
- [ ] Evaluate permitted Component Search Engine access or authorized model imports; no automatic scraping or upload of scan-derived queries.
- [ ] Add database backup/restore, migrations, integrity checks and controlled sharing between authorized engineering workstations.
- [ ] **Acceptance gate:** Approved learning improves subsequent known-board results without corrupting previous projects or conflating lookalike manufacturers/values.

### Phase 6 — Dynamic BOM, engineering handoff and production readiness

- [ ] Synchronize finalized board map, physical instance selection, ranked candidate lists, marking evidence and editable BOM during post-scan review.
- [ ] Allow engineers to resolve ambiguity (e.g. Wago vs TE vs BJB) or leave exact manufacturer/MPN unknown.
- [ ] Group BOM by verified identity and physical quantity; maintain distinct unresolved candidates and board locations.
- [ ] Export preliminary and reviewed BOM/coordinate reports, measured 3D model and evidence packages with unknown fields explicit.
- [ ] Evaluate DipTrace and Plex-compatible export/import formats.
- [ ] Validate actual engineering workflow against known PCB assemblies; measure accuracy, operator corrections and time saved.
- [ ] Finalize portable dependency packaging, license notices, practical installation/operating documentation and physical release checklist.
- [ ] Release only after hardware, performance, reliability and user acceptance gates are met.

## Architecture and design constraints

| Layer | Design |
| --- | --- |
| Acquisition | Kinect RGB/depth for coarse geometry, macro/still imagery for fine detail; freehand camera movement around stationary PCB |
| Calibration | Measured fixture/marker layout, per-camera intrinsics, pose quality checks, known metric scale |
| Reconstruction | Lightweight live registered preview and guided coverage; accurate final fusion and refinement after acquisition |
| Perception | Post-capture board segmentation, local OCR and calibrated package/terminal measurements |
| Knowledge | Post-capture private SQLite catalog, authorized DipTrace/local CAD/drawings, operator-approved learning |
| Review | Physical instance identity, evolving candidates, evidence and verified/unknown BOM fields |
| Resources | CPU-compatible baseline, optional GPU acceleration, bounded memory/queues, responsive UI |
| Privacy | Offline-first, no proprietary data sent out, no required account/cloud service |

The proposed physical fixture is a repurposed 29 × 59-inch stencil tube frame with a matte, appropriately grounded ESD-safe scanning surface and known fiducials. Measure the usable opening, flatness, marker placement and board-plane offsets; nominal frame size is not a calibrated gauge. Keep the board stationary and move the camera freely. Kinect v2 alone is not a precision microscope or electrical measurement instrument.

For example, geometry may support **2835 LED**, **0603 resistor** or a connector family without establishing exact manufacturer, electrical rating or part number. Silkscreen and markings help narrow candidates, but do not substitute for engineering verification.

## Try the current portable preview

1. Download the successful ComponentFinder preview artifact above or from the [Actions workflow](https://github.com/jn90z/libfreenect2/actions/workflows/modern-build.yml). Extract both the Actions download and inner portable ZIP to a writable private directory.
2. Keep all executables, DLLs and notices together. Optionally run `Verify-Portable.ps1` in the freshly extracted folder.
3. Open `ComponentFinder.exe` to inspect existing board photographs; no camera is required for this workflow.
4. Connect a powered Kinect **v2** directly to compatible USB 3 and configure the Windows USB driver as needed. See [PORTABLE.md](PORTABLE.md). Use KinectV2Viewer for live capture, measurement, PLY snapshots and K2REC replay. The native viewer does not depend on Protonect.
5. Use authorized local models and a private workspace. Do not commit the created SQLite catalog, project files, photos, CAD assets, recordings or results to Git.

Examples (run in the extracted folder; paths are placeholders):

```powershell
.\Start-ComponentFinder.ps1
.\Start-ComponentFinder.ps1 -Capture
.\Start-ComponentFinder.ps1 -Hardware
.\Start-ComponentFinder.ps1 -ScanManifest 'C:\PrivateScans\board.cfscan' -ScanOutput 'C:\PrivateScans\board-result'
.\Index-ComponentModels.ps1 -Root 'C:\Program Files\DipTrace\models3d' -Source 'DipTrace local library' -OutputTsv 'C:\PrivateScans\diptrace-models.tsv'
```

The capture launcher opens two separate apps today; images are manually imported. The scan CLI supports CFSCAN 1/2 (manual anchors) and CFSCAN 3 (externally identified metric marker observations) with reusable CFFIXTURE profiles. CFSCAN 3 consumes marker observations, not images. The optional, separately built ComponentFinderObserve detects ArUco markers in complete same-frame viewer bundles and emits CFSCAN 3 rows; the standard portable ZIP does not yet include it. The optional ComponentFinderLive captures directly, saves admitted keyframes to a finalized private evidence archive, and integrates a bounded observed cloud, not a fused reconstruction. ComponentFinderReplay reprocesses that archive without hardware. Live/replay source-build CI passed; physical testing pending. The new optional ComponentFinderFinalize consumes a completed evidence archive and exports a derived quality-gated consensus point cloud and per-voxel evidence report; finalizer CI passed on the verified baseline. The opt-in source target `ComponentFinderMesh` additionally attempts a CPU TSDF triangle mesh (SDK geometry and selected-mesh CLI tests passed on verified baseline; evidence-audit CLI passed on verified baseline; rescan CLI passed on verified baseline; tiled CLI passed on verified baseline; admission/strip-seam CLI passed on verified baseline; geometric seam CLI passed on verified baseline; localized rescan CLI passed on verified baseline; shared tracking update CI passed on verified baseline; local-direction finalizer CI passed on verified baseline; projective visibility mesh CLI CI pending); it is not included in the portable ZIP. None of these outputs is a verified complete model or BOM.

The Windows package bundles user-mode dependencies, not Windows system USB drivers. There is no required runtime downloader, installer, Kinect SDK, Python or development toolchain. Driver setup can require administrator access. See [portable and driver setup](PORTABLE.md).

## Engineering handoff — start here in a new session

This README is the living development checkpoint. For each commit, update the applicable checklist items, describe the change and record the next actionable task, actual validation and unresolved limitations. Do not mark a feature complete solely because it is planned or scaffolded. Keep the last verified CI/code baseline separate from an unverified new commit. See [AGENTS.md](AGENTS.md).

Before resuming:
1. Read this README, [AGENTS.md](AGENTS.md), [engineering architecture](doc/component-finder-architecture.md) and the [operator workflow](doc/component-finder.md).
2. Inspect the actual current head of `component-finder` and the latest CI run, not the default branch or an old conversation.
3. Work on the first relevant open task in the current phase. Preserve existing features, type safety, documented public interfaces, offline/privacy boundaries and CPU fallback.
4. Add regression tests, meaningful explanatory code comments and relevant usage/architecture docs. Commit the README changes **with** the implementation, not as an afterthought.
5. Verify CI as available and report pending physical testing honestly. Never commit authorized or confidential reference libraries or board samples.

### Source map

| Path | Purpose |
| --- | --- |
| `examples/KinectV2Viewer.cpp` | Native capture/replay, measurements and point-cloud UI |
| `examples/component_finder/ComponentFinder.cpp` | Manual inspection, candidate review and BOM GUI |
| `examples/component_finder/project.h` | Component identities, observations, calibration and BOM |
| `examples/component_finder/catalog.h`, `model_library.h` | SQLite catalog, local CAD inventory and ranked matching |
| `examples/component_finder/fixture_profile.h`, `pose_tracking.h` | Persistent gauge/ROI, rigid multi-marker pose tracking and bounded single-outlier recovery |
| `examples/component_finder/camera_profile.h`, `camera_io.h`, `marker_observation.h` | Versioned camera calibration, strict bundle decoders and depth-gated pixel-to-metric conversion |
| `examples/component_finder/ComponentFinderObserve.cpp`, `aruco_observer.h` | Optional pinned OpenCV offline detector; emits CFSCAN 3 rows |
| `examples/component_finder/ComponentFinderLive.cpp`, `live_scan.h` | Optional direct Kinect CLI and bounded single-owner analysis worker |
| `examples/component_finder/keyframe_archive.h`, `ComponentFinderReplay.cpp` | Lossless private frame archive, finalization and ordered sensor-free replay |
| `examples/component_finder/fusion_tiles.h` | Bounded planar TSDF tile plan, overlapping volumes, guarded frustum admission, work budget and seam-strip presence |
| `examples/component_finder/seam_geometry.h` | Bounded independent halo cross-section comparison, separation and oriented normal disagreement |
| `examples/component_finder/rescan_guidance.h` | Coarse planar rescan regions, localized seam hints, deterministic priority, metric targets and operator reports |
| `examples/component_finder/mesh_evidence.h` | Bounded per-face measured-consensus proximity classifications and audit outputs |
| `examples/component_finder/mesh_visibility.h` | Bounded raw-depth reprojection, centroid incidence/occlusion/conflict diagnostics |
| `examples/component_finder/fusion_keyframes.h` | Post-capture coarse spatial/view selection and bounded reconstruction budget |
| `examples/component_finder/fusion_input.h`, `open3d_fusion.h` | Metric RGB-D adapter and experimental opt-in Open3D CPU TSDF mesh integration |
| `examples/component_finder/surface_consensus.h`, `consensus_io.h`, `ComponentFinderFinalize.cpp` | Offline voxel-local direction weighted surface consensus, unresolved evidence reporting and derived model state |
| `examples/component_finder/scan_session.h`, `scan_io.h` | Bounded registered cloud, planar coverage, manifests and evidence exports |
| `examples/component_finder/ComponentFinderScan.cpp` | Offline scan CLI and hardware/performance diagnostics |
| `tests/`, `.github/workflows/modern-build.yml` | Regression tests, portable build and CI |

Additional documentation: [Kinect portable guide](PORTABLE.md), [engineering architecture and formats](doc/component-finder-architecture.md), [ComponentFinder usage and privacy](doc/component-finder.md), [build guide](doc/build-and-development.md), [hardware checklist](doc/release-checklist.md), [driver changes](doc/driver-changes.md), [modernization audit](doc/modernization-audit.md).

## Credits and licensing

This independent fork preserves upstream OpenKinect contributors, copyright notices, [CONTRIB](CONTRIB), [Apache 2.0](APACHE20) and [GPL 2.0](GPL2) license texts. The original dual-license terms (Apache 2.0 or GPL 2.0 as applicable to the source) remain unchanged. Bundled third-party and Microsoft runtime components retain their own terms and notices. See [CREDITS.md](CREDITS.md) for attribution, academic citations and related projects.

OpenCV 4.6.0 is used by the opt-in experimental observer (not in the standard portable ZIP); Open3D 0.18.0 (MIT) is an experimental opt-in mesh source dependency, not shipped; Open CASCADE and Tesseract remain planned dependencies. Review license/redistribution terms and credit upstream software and research as each is integrated. DipTrace and other third-party models are operator-provided local references, not bundled assets. ComponentFinder is not an official Microsoft, DipTrace or OpenKinect release.
