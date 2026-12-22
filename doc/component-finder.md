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
