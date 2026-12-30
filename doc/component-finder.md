# ComponentFinder — PCB inspection development

A separate native Windows engineering tool built on the modernized libfreenect2 branch. The first preview is an **offline image-based inspection workspace**, not an automated optical inspection or electrical measurement system.

## Initial workflow

1. Photograph both PCB faces with even diffuse illumination. For small markings use a macro camera or USB microscope; import its photographs. The existing Kinect viewer can export RGB snapshots, but Kinect depth and RGB resolution are insufficient for precise SMD measurements on their own.
2. Open ComponentFinder.exe. Choose Bottom photo before importing a bottom-side image; otherwise photos are assigned to Top. Import JPEG, PNG, BMP or TIFF. Original photos are never modified.
3. Put a known length scale in the same plane as the board, with the camera perpendicular to the surface. Enter its length in mm, press Calibrate and drag between its endpoints. Each image has its own scale; perspective or tilted components invalidate precise size estimates.
4. Select Add part and drag an axis-aligned box around a component body. Enter its reference designator, type (e.g. Resistor, Capacitor, LED; leave empty when unknown), marking, candidate manufacturer/MPN and notes. Apply details. Use the wheel and right-drag to zoom/pan.
5. Import a closer photograph, select the existing component in the list, and choose Attach evidence. Drag around its body in the new photograph. This adds evidence to the same component, not a new BOM row. Photos are not automatically registered yet. Do not add duplicate parts manually.
6. Confirm manufacturer and exact part number manually against markings, package and authoritative datasheet before checking Verified. A changed marking/type/manufacturer/MPN clears prior verification.
7. Save a .cfproj inspection project and reopen it later. The project references original image paths and dimensions; keep the original files unchanged at those paths. CSV export is one row per component identity, including unverified and unknown rows; grouping by MPN is intentionally deferred.

Calibrated, axis-aligned bodies produce candidate packages from the local catalog, filtered by the entered type (leave empty or use Unknown to see competing classes). Standard 3/4-digit and R-decimal resistor markings yield resistance hints; EIA-96, component power ratings, unmarked values and short semiconductor markings are not inferred yet. The largest calibrated observation supplies exported dimensions; these are estimates, not tolerance-qualified measurements. A candidate MPN is not a positive identification.

## Local catalog and progressive learning

The portable application creates `ComponentFinder.catalog.sqlite3` next to the executable in a writable folder. It seeds nominal chip resistors and capacitors (01005–2512) and generic 2835 LED geometry (3.5 × 2.8 mm, see [Cree LED J Series 2835 datasheet](https://downloads.cree-led.com/files/ds/j/JSeries-2835-3V-Consolidated.pdf)). Dimensions are broad candidate filters, not verified manufacturer-specific tolerances. Same-sized resistors, capacitors and other devices can be ambiguous.

- Select a calibrated observation of a known part; enter its type and confirmed package label, then choose **Learn reference** and approve the prompt. The database retains a small component crop (up to 128 × 128 pixels) and its measured geometry. Duplicate samples are ignored. New approved geometries become candidates for future boards. This is not image-based ML yet: the stored crops are for future visual matching.
- **Import catalog** accepts a local UTF-8 tab-separated values file (without BOM), with the exact header below and one provenance source per template. Download or prepare public, appropriately licensed data independently. The import validates the entire file in a transaction and stores no MPN guesses. Duplicate type/package/source rows are ignored.

```tsv
kind	package	length_mm	width_mm	source
LED	2835	3.5	2.8	Cree J Series 2835 datasheet
Resistor	0603	1.6	0.8	Manufacturer package drawing
```

- Size candidates appear in the component panel and exported BOM Package hint column. The database is not a source of verified manufacturer part numbers. A 2835 LED can still be Samsung, Cree, Seoul or another vendor; exact optical or electrical ratings are not deducible from geometry.
- Keep the catalog private: it contains crops from engineering samples. Back it up or copy it between authorized workstations only while ComponentFinder is closed. It is not encrypted. Delete or move the database while closed to reset learning.

### Privacy boundary

The application has **no catalog network client, telemetry, cloud inference, automatic uploads or API lookups**. Public catalog updates are imported from local files. Future downloads should be explicitly initiated, limited to public bulk datasets, and never send board photos, crops, OCR results, component queries, dimensions, BOMs or proprietary project metadata. Internet downloads necessarily reveal normal connection/request metadata to the host; fully offline transfers remain supported. Keep private inspection files out of the repository.

## Next milestones

- Automatic image quality checks and component proposal detection, with engineer review and non-destructive corrections.
- Board-coordinate mapping with fiducials, perspective rectification, stitching and cross-photo identity association.
- Camera acquisition interface (Kinect RGB/depth for coarse geometry, USB macro/phone image input for detailed markings).
- Local OCR, rotation/contrast alternatives and multiple-observation marking consensus.
- Local manufacturer/marking lookup using imported public reference data; candidate ranking by package, pin count and markings. No scan-derived external queries.
- Visual matching against confirmed crops, local OCR for silkscreen reference designators and component markings, then pin/pitch measurement and grouped quoting BOM / Plex export.
- Live registered board map with top/bottom alignment, depth-assisted coarse 3D geometry, confidence and coverage overlays, and targeted macro rescans. Kinect is for coarse scanning; calibrated macro images are needed for small SMD parts.

Never infer hidden values or ratings solely from package appearance. The engineer retains final approval. Customer images and BOMs remain local by default; do not add physical samples or proprietary data to this public repository.

## Build and test

The component-finder branch adds ComponentFinder.exe to the existing portable Windows workflow and a platform-independent model regression test. It uses Windows Imaging Component for image input and SQLite for the local catalog. Windows portable CI includes the SQLite DLL and notice; Linux and Windows test the catalog core. The fresh package verifier runs before the application creates its private database. The current UI smoke test only creates and destroys a native window; actual microscope/photo usability, image quality and real board detection remain pending.

## CAD model inventory and operator candidate review

The catalog now migrates existing private databases to schema 2 without removing learned samples. It indexes a model's original path, source, user-provided class/package, manufacturer/MPN and optional physical dimensions, height, pin pitch and count. It does not copy or redistribute the model. Only measured records enter geometric candidate search; unknown evidence is not treated as a confirmed match. The model path is displayed as provenance and is never automatically opened or executed.

Use the scripts included in the portable build (no administrator access or installer required):

```powershell
.\Start-ComponentFinder.ps1 -Capture
.\Index-ComponentModels.ps1 -Root 'C:\Program Files\DipTrace\models3d' -Source 'DipTrace local library' -OutputTsv 'C:\YourPrivateWorkspace\diptrace-models.tsv'
```

Replace the example paths with your installed model directory (see DipTrace's Pattern and Model Search options) and an existing private output folder. The launcher opens the existing Kinect viewer and ComponentFinder separately; start live capture in the viewer, save RGB snapshots and manually import them. It does not perform continuous board registration or fusion yet. The inventory script finds STEP/STP, STL, DXF, VRML, IGES, OBJ, PLY, 3MF and 3DS files by extension. For binary STL files known to be in millimeters and oriented Z-up, use the explicit `-MeasureBinaryStlMillimeters` flag to measure axis-aligned bounds. Other formats, ASCII STL and unmeasurable files are indexed without dimensions; they are not silently approximated. A reference model's full bounds can include pins and leads, so compare equivalent outlines when labeling observed parts.

For STEP, DXF or other reference models enter confirmed dimensions from the CAD program or drawing in the inventory TSV (retain source and original paths). File names do not establish manufacturer or MPN. The exact columns are:

```tsv
label	kind	manufacturer	mpn	path	source	package	length_mm	width_mm	height_mm	pitch_mm	pins
```

Fields after label are optional except path and source. Unknown measurements remain blank. Dimensions are millimeters, length and width lie in the mounting plane, height is normal to it. Source metadata must be accurate and authorized for local use. Reimporting the same path/source preserves existing enriched fields when the new fields are blank; nonblank fields update existing values.

1. Open **Import models** and select the TSV. Each model is retained in the private SQLite catalog; reindex only when needed.
2. Calibrate an approximately orthographic photo and add a component box. Select a component to see up to 20 measured CAD candidates in its dropdown. Each linked calibrated view contributes; incompatible observations remove candidates. Ranking is a geometry-error estimate, not a calibrated probability. The prototype assumes comparable, axis-aligned bounds; angled or unreliable views may incorrectly eliminate the right model.
3. Select a suggestion and click **Use candidate**. Review the source and path, then confirm. The component's candidate manufacturer/MPN and provenance notes update; it remains unverified. No auto-verification or automatic linking of duplicate parts occurs. The matcher supports height, pitch and pin-count evidence in its core; the current GUI only supplies planar observations.

### Reference sources and permissions

- [DipTrace model downloads](https://diptrace.com/download/libraries-and-3d-models/) / the operator's existing installed library. Do not redistribute DipTrace assets through this repository or app package. Confirm applicable usage terms before processing models beyond the intended CAD workflow.
- [Component Search Engine](https://componentsearchengine.com/learn-more) allows registered users to download CAD models. Its [terms](https://componentsearchengine.com/TermsOfUse.html) restrict use and redistribution of service content. No bulk scraper, undocumented API, automatic external search, or mirrored archive is included. Seek permission for bulk ingestion and derived comparison descriptors; import authorized individual models locally.
- Manufacturer mechanical drawings and authorized model libraries are preferable for exact connector pitch, terminal count and envelope dimensions. Keep original license/provenance records. Generic CAD geometry cannot alone establish brand identity.

## Board-aware acquisition design (next implementation stages)

The repository should ship the native acquisition/comparison engine, tests, scripts and empty schema, never the operator's library or board data. Private storage should eventually separate the reusable catalog, model assets, per-project observations, and derived scan data. Retain selected high-quality keyframes rather than every raw frame indefinitely. Existing K2REC capture can be used for offline repeatable regression; still scenes need new views or controlled board rotation for reconstruction. Add a USB macro camera for fine features.

- Segment the board plane using robust plane estimation and identify the board boundary; convert depth to a board-local metric coordinate system. Preserve the top/bottom distinction and use known fiducials/scale to improve registration. Detect protrusions above the plane and fuse registered depth only where supported; avoid interpreting missing depth as empty space.
- Obtain candidate component regions using height, texture, outlines, terminal patterns and local OCR. Persist one physical component identity per location, associate repeated views without duplicating BOM quantity, and retain separate locations for visually identical parts. Board material and solder joints are not automatically independent components.
- Normalize CAD assets by confirmed units and mounting orientation; tessellate STEP/IGES with a local CAD kernel and extract 2D DXF outlines at known scale. Cache geometry descriptors, orthographic silhouettes, pin pitch, height and surface features. Use dimensions as a coarse index before scoring model shape against visible board-mounted geometry; compare only observable surfaces and account for occlusion.
- Keep ranked candidates, supporting/contradicting observations, and operator corrections separate from verified exact identities. Group BOM rows by verified identity; unknown similar shapes remain tentative clusters. Allow engineers to split/merge physical observations, reject candidates and approve known reference models. Never infer unseen values or ratings.
- Continuous acquisition should run on a bounded worker pipeline, updating only the geometric preview, coverage, tracking and evidence quality. After capture stops, finalize the measured model and run component recognition, OCR and local part/CAD matching asynchronously; update the BOM during post-scan analysis and review. The UI should expose scan coverage, dropped frames, stale evidence and uncertainty. Validate with synthetic geometry and recorded real samples before claims of automatic accuracy.

## Registered scan-session prototype

The portable package now includes `ComponentFinderScan.exe`: an offline native tool that aligns captured Kinect PLY frames using measured fixture anchors, accumulates registered observed points, and reports planar coverage (CSV/BMP/JSON). See [engineering architecture, TODOs and test workflow](component-finder-architecture.md) for the manifest and limitations. In the portable ZIP this documentation is named ENGINEERING-ROADMAP.md. Automatic live reconstruction and BOM association remain future work.

### Performance and laptop capability

The viewer adapts only its visible point-cloud sampling stride under sustained load, preserving full retained measurement data. Run `ComponentFinderScan.exe --hardware` or `Start-ComponentFinder.ps1 -Hardware` to inventory local CPU and Windows graphics adapters. Offline scan sessions support `--max-voxels N` and generate `performance.csv` timing diagnostics. Actual scan registration still uses CPU; an optional experimental OpenCL capture build can be requested in GitHub Actions, not yet a GPU reconstruction backend. Refer to the engineering roadmap for setup and performance acceptance targets.

Reusable local `CFFIXTURE 1` files and `CFSCAN 2` manifests preserve measured fixture geometry and board-plane offset. Each completed profile-based scan saves the exact profile snapshot beside its coverage and geometry outputs. Optional `--prefetch` (PowerShell `-Prefetch`) overlaps one file decode with CPU registration; serial is the default. See the [engineering roadmap](component-finder-architecture.md#reusable-measured-fixture-profiles-cfscan-2) for the file formats.

CFFIXTURE 2 supports an independent scanning ROI offset from the fixture gauge.
CFSCAN 3 replays externally identified 3D marker observations, estimates
rigid poses, assigns viewpoint IDs and records acquisition/loss/reacquisition
in `pose_events.csv`. It rejects frames without a reliable pose instead of
reusing stale alignment. This is a geometry-only freehand tracking foundation,
not yet live marker detection. See the [engineering architecture](component-finder-architecture.md#freehand-registration-foundation-cffixture-2--cfscan-3).

### Same-frame acquisition bundle

Use KinectV2Viewer's Snapshot > **ComponentFinder frame bundle (new folder)**
to save a matched registered image, undistorted depth, point cloud and
factory camera profile for the currently retained preview. Choose a new
folder; an incomplete bundle without its final completion marker is not usable.
This is the preferred recorded-frame input for the optional OpenCV 4.6.0
`ComponentFinderObserve` source-build target, which detects printed
DICT_4X4_1000 marker IDs and emits a CFSCAN 3 row. The observer is not bundled
in the standard portable ZIP; Linux detector CI passed; physical camera testing remains pending.
See [camera profiles and bundle format](component-finder-architecture.md#camera-profiles-and-synchronized-frame-bundles-phase-2).

### Experimental continuous scan (optional source build)

`ComponentFinderLive bench.cffixture new-result-folder --seconds 60 --hz 5`
opens Kinect directly when the optional OpenCV build is enabled. Keep the
board stationary and move the camera so measured fiducials are visible.
Ctrl+C stops and saves observed coverage/cloud and `live_frames.csv` /
`live_stats.json`. Missing tracking never updates the geometry; a full
pending slot may drop an unprocessed candidate and reports the drop.
The standard Windows preview does not yet ship the optional live CLI.
Linux CLI build/help CI passed; device/hardware performance and the final interactive GUI are still pending.
See the [continuous acquisition design](component-finder-architecture.md#continuous-registered-frame-acquisition-worker-phase-2).

### Preserve scan evidence and replay after capture

When the updated optional source-build ComponentFinderLive is run, every
admitted registered frame is saved separately in `result/evidence`.
The default payload budget is 2048 MiB; use `--archive-mib 512` for a
smaller capture, for example. This is a lossless archive of the
512x424 registered color/depth frame set, not full-resolution macro data.
Capture stops at the storage limit and finalizes the archive only after
the admitted worker frames drain. A failed/incomplete archive is not
accepted for replay.

```text
ComponentFinderReplay result/evidence replay-result
```

Use a fresh output folder. The optional replay tool needs no Kinect, and
reprocesses stored frames in order without preview dropping. It produces
observed geometry/coverage and tracking diagnostics, not a final fused mesh
or automated BOM. The standard Windows preview does not yet include these
OpenCV-based executables. Keep all evidence and results private.

### Post-capture measured quality review (experimental)

```text
ComponentFinderFinalize result/evidence consensus-result
```

Use a fresh output directory. The optional source-build tool reprocesses the
completed archive after the camera has stopped, groups observed measurements
by voxel and coarse view direction, and exports `consensus.ply` (supported
derived points only), `voxel_evidence.csv` (including insufficient and
disagreeing voxels), per-frame pose diagnostics and `model_state.json`.
Repeated same-view frames cannot increase the independent view count.
This is an interim quality-filtered point cloud, not a mesh, precision
measurement certificate or ready-to-identify component model. See
[consensus design and tunable thresholds](component-finder-architecture.md#post-capture-measured-surface-consensus-phase-3-intermediate).


### Experimental mesh (developer source build only)

With OpenCV 4.6.0 and the Open3D 0.18.0 C++ SDK installed, reconfigure the
existing source build with `-DCOMPONENT_FINDER_OPENCV=ON` and
`-DCOMPONENT_FINDER_OPEN3D=ON`. Point `Open3D_DIR` at the SDK CMake config
if required. Build `ComponentFinderMesh` and `component_mesh_geometry_test`,
then run `ctest --test-dir build -R '^component_mesh_(geometry|synthetic)$' --output-on-failure`.
The direct Open3D geometry regression passed locally on the official Linux
CPU SDK; full archive-to-mesh CLI CI passed on the verified baseline. The updated keyframe selection CLI also passed; the surface-audit CLI also passed on the verified baseline; the rescan CLI also passed; the tiled CLI also passed on the verified baseline; admission/seam-strip diagnostics CLI passed on the verified baseline; geometric seam CLI passed on the verified baseline; localized-rescan CLI passed on the verified baseline; pose update CI passed on the verified baseline; local-direction finalizer CI passed on the verified baseline; projective visibility mesh CLI CI is pending. The normal portable ZIP is
unchanged and does not contain this tool. On Linux, the branch CI acquires
the versioned upstream SDK and validates its pinned SHA-256. This is a
developer/CI download, never a runtime operator download.

```text
ComponentFinderMesh result/evidence mesh-result --voxel-mm 5
```

Only use a finalized private archive. Select a new output folder. In addition
to the normal measured-consensus reports, this attempts to emit
`experimental_mesh.ply`, with coordinates in meters. Small fixtures use the original single volume; oversized XY fixtures
are automatically split into overlapping tiles (8M voxels per tile). Up to 256 spatially selected frames are
integrated, with the complete original archive preserved. `mesh_keyframes.csv`
reports chosen/omitted candidates and the state JSON reports observed/selected
coarse cells and view-cell pairs. These ratios are not scan completeness. Long boards can use the tiled path without silently coarsening.
A too-tall or overly large job still requires a smaller ROI or explicit
coarser voxel size. The output is an experimental interpolated surface, not verified
geometry, not a scan-completeness certificate, and not sufficient for automatic
part identification. No data is sent out.


The mesh job also generates `mesh_evidence.csv` (one row per extracted
triangle) and `mesh_evidence.ply` (a colored centroid point cloud in meters).
Open the latter alongside the experimental mesh using a local PLY viewer:
green means near multi-view consensus at all seven tested face locations,
amber means insufficient viewing directions, gray means missing nearby
evidence, and red means disagreement. The original mesh remains unchanged.
The state file lists counts/areas by label. These are provisional local
support labels, not accuracy, coverage or completeness percentages; a green
region may still be inaccurate, and a mesh may omit entirely unobserved
areas. A separate physical accuracy gate is required. The audit refuses
meshes with more than 2 million triangles.


### Targeted rescan report (offline preview)

After mesh finalization, open `rescan_map.bmp` in a local image viewer.
Its origin is at the bottom left of the fixture ROI, not a camera image.
Read `rescan_regions.csv` in priority order for suggested operator actions
and target x/y coordinates in millimeters. `rescan_cells.csv` contains the
exact region membership and supporting counts. See the architecture
[rescan legend](component-finder-architecture.md#offline-rescan-region-guidance)
for the eight colors. Orange marks a localized seam distance/normal
disagreement; cyan marks an observable one-sided seam section. Dark gray means unobserved ROI, which could be empty
mat; blue means observed without an extracted mesh face. Green means no
local flag, not verified geometry. The reports are local suggestions only;
live camera navigation, rescan revision merging and scan completeness are
not implemented. Do not replace the earlier evidence archive when acquiring
more data.


### Long-board reconstruction (experimental)

The mesh CLI automatically chooses multiple overlapping planar volumes if
the single cube exceeds the voxel limit. `mesh_tiles.csv` reports the
metric tile bounds, admitted and culled frame passes, owned faces and
elapsed milliseconds. Whole-volume frustum admission preserves the halo
and skips only frames that cannot see it; one tile retains full replay.
`mesh_seams.csv` records triangle presence in adjacent one-voxel seam strips.
One-sided strips suggest a region to inspect, not necessarily a defect. A previously
unobserved tile remains empty. The official CPU SDK passed a synthetic
1.1 m plane test; physical seam accuracy, cracks and weld quality have
not been validated. No change to the portable Windows package. Tile
count, potential voxel/frame work, combined mesh triangle and evidence
grid limits can still require reducing the ROI or selecting coarser
voxels. Tiling is not an increase in Kinect optical resolution.


The separate `mesh_seam_geometry.csv` compares independently reconstructed
halo surfaces at each shared tile plane. It reports separation in mm,
normal disagreement in degrees, sample counts and provisional thresholds
(half a voxel and 30 degrees). Inspect disagreement, one-sided,
coplanar-ambiguous and budget-limited rows; both-empty means no section
was observed, not a verified absence of material. Consistent samples
are encouraging but do not prove physical accuracy or a welded mesh.
The map highlights affected sample locations on both sides of the seam,
not the entire seam. Check registration and take overlapping views
around orange cells; inspect cyan cells and acquire more views if the
physical board actually extends there. Separate sample counts in
`rescan_cells.csv` retain hints even when a higher-priority reason wins.
An unscored or coplanar-only seam does not invent a defect location.
All work runs after capture, locally, and does not modify the
experimental mesh.


### Freehand marker redundancy

For a larger fixture, use a measured arrangement of additional markers
so that at least five well-spaced known marker centers are visible
where practical. Three or four can still provide a strict valid pose,
but do not allow single-marker recovery. If the strict fit fails, five
or more may recover a unique isolated inconsistent marker; the pose
must still be determined by current measurements. Review the appended
used-marker count, excluded marker ID and residual in the pose/frame
CSV reports. Repeated exclusions warrant checking marker layout,
lighting, depth occlusion and calibration rather than relaxing tolerances.
If recovery is ambiguous the scanner rejects the frame; move to regain
marker visibility. No previous pose is reused. Physical validation and
markerless freehand tracking remain pending.


### Local viewing angles

The offline finalizer now checks each observed voxel's viewing angle
relative to the actual camera position rather than trusting the global
view ID. A move that is useful for one end of a long board may not
provide a new view of the other. `voxel_evidence.csv` appends the maximum
separation between local viewing representatives, blank for a single
view. The model-state schema is now 2; regenerate older results from
their unchanged evidence archives to compare this policy. Twenty degrees
is a provisional direction-clustering threshold, not a measurement
accuracy guarantee. This is observed-surface evidence; it cannot tell
whether a hidden component or surface exists. Live preview remains
coarse and physical validation is pending.


### Projected mesh visibility

After the optional mesh finalizer, inspect `mesh_visibility.csv` for
per-face depth matches, grazing views, backface matches, occlusion,
depth conflicts, missing/mixed depth and out-of-frame counts. The
associated `mesh_visibility_frames.csv` lists the archived frames
actually tested. Large jobs audit a uniformly sampled subset; the
state JSON identifies a budget-limited result. A nearer depth return
can be a real occluder; a farther return can indicate a reconstruction
or registration error. Inspect both rather than deleting geometry.
These checks use the source imagery and triangle centroids, not
independent metrology or full-face coverage, and don't yet alter the
rescan map. The thresholds (at least 5 mm depth tolerance and 60-degree
front incidence) are provisional pending physical calibration.
