# ComponentFinder — PCB inspection development

A separate native Windows engineering tool built on the modernized libfreenect2 branch. The first preview is an **offline image-based inspection workspace**, not an automated optical inspection or electrical measurement system.

## Initial workflow

1. Photograph both PCB faces with even diffuse illumination. For small markings use a macro camera or USB microscope; import its photographs. The existing Kinect viewer can export RGB snapshots, but Kinect depth and RGB resolution are insufficient for precise SMD measurements on their own.
2. Open ComponentFinder.exe. Choose Bottom photo before importing a bottom-side image; otherwise photos are assigned to Top. Import JPEG, PNG, BMP or TIFF. Original photos are never modified.
3. Put a known length scale in the same plane as the board, with the camera perpendicular to the surface. Enter its length in mm, press Calibrate and drag between its endpoints. Each image has its own scale; perspective or tilted components invalidate precise size estimates.
4. Select Add part and drag an axis-aligned box around a component body. Enter its reference designator, type (use exactly Resistor or Capacitor for chip-size hints), marking, candidate manufacturer/MPN and notes. Apply details. Use the wheel and right-drag to zoom/pan.
5. Import a closer photograph, select the existing component in the list, and choose Attach evidence. Drag around its body in the new photograph. This adds evidence to the same component, not a new BOM row. Photos are not automatically registered yet. Do not add duplicate parts manually.
6. Confirm manufacturer and exact part number manually against markings, package and authoritative datasheet before checking Verified. A changed marking/type/manufacturer/MPN clears prior verification.
7. Save a .cfproj inspection project and reopen it later. The project references original image paths and dimensions; keep the original files unchanged at those paths. CSV export is one row per component identity, including unverified and unknown rows; grouping by MPN is intentionally deferred.

Calibrated, axis-aligned resistor/capacitor bodies yield common imperial chip-package hints. Standard 3/4-digit and R-decimal resistor markings yield resistance hints; EIA-96, component power ratings, unmarked values and short semiconductor markings are not inferred yet. The largest calibrated observation supplies exported dimensions; these are estimates, not tolerance-qualified measurements. A candidate MPN is not a positive identification.

## Next milestones

- Automatic image quality checks and component proposal detection, with engineer review and non-destructive corrections.
- Board-coordinate mapping with fiducials, perspective rectification, stitching and cross-photo identity association.
- Camera acquisition interface (Kinect RGB/depth for coarse geometry, USB macro/phone image input for detailed markings).
- Local OCR, rotation/contrast alternatives and multiple-observation marking consensus.
- Manufacturer/marking lookup and distributor APIs using locally configured credentials; candidate ranking by package, pin count and markings, cached requests, no automatic external image uploads.
- Verified library, confidence/evidence tracking, pin/pitch measurement and grouped quoting BOM / Plex export.

Never infer hidden values or ratings solely from package appearance. The engineer retains final approval. Customer images and BOMs remain local by default; do not add physical samples or proprietary data to this public repository.

## Build and test

The component-finder branch adds ComponentFinder.exe to the existing portable Windows workflow and a platform-independent model regression test. It uses Windows Imaging Component for image input (no new third-party runtime). The current UI smoke test only creates and destroys a native window; actual microscope/photo usability, image quality and real board detection remain pending.
