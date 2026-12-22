# Repository development instructions — component-finder branch

This branch is Joseph Niksa's offline-first ComponentFinder PCB reverse-engineering workstation built on the modernized Kinect v2 driver. These instructions apply to work on this branch, not to the default branch.

## Required handoff discipline

- Read the root README before making changes. It is the authoritative living phase checklist, last-change summary, verified baseline and next implementation target; the architecture document provides detailed design and acceptance gates.
- **Every commit must update README.md in the same commit.** Record what changed, check only the specific completed scopes, retain remaining tasks, and update the next actionable task. Keep detailed architecture/workflow checklists consistent with the README when scope changes.
- Preserve previous verified baseline and actual CI result until the new commit's tests are verified. Do not assert the new commit passed CI before observing it. A documentation-only follow-up may update the verified baseline after CI completes; its own validation must not be misrepresented. Avoid self-referential commit hashes.
- Record local tests performed, untested platforms/hardware, partial implementations, known limitations and provisional engineering thresholds. Plan/sketch/scaffolding is not a completed end-to-end feature.
- Preserve stable formats or explicitly version and test compatibility. Prefer focused commits and tests, avoid unrelated changes to the original driver/default branch. Respect existing licenses and upstream attribution.

## Engineering boundaries

- Native portable Windows app, cross-platform testable C++ core; use existing proven computer-vision/reconstruction libraries where appropriate. Pin dependencies and review licensing/packaging. CPU-only use must remain possible; benchmark GPU and resource limits before claims.
- Automatic workflow is acquire/guide → finalize measured model after capture → analyze/identify → review/export. During capture, no automatic component recognition, OCR, CAD loading/matching, catalog lookup or public-data downloads; capture resources are reserved for calibrated tracking, lightweight coverage and durable evidence. Finalization/analysis are separately bounded jobs. Preserve evidence revisions and invalidate affected derived results on rescan.
- Freehand camera pose, metric measurement and tracking confidence must be explicit; never integrate stale/invalid pose or present unknown geometry/identity as verified.
- Do not upload, transmit or commit customer board images, CAD data, markings, BOMs, private catalogs or scan-derived queries. Use authorized local references; public bulk downloads must be opt-in and must not disclose board/project information. No unapproved scraping.
- Keep operator approval separate from suggestions. Preserve unknown values, manufacturer and part number when evidence is insufficient.
- Continue from the actual current branch head and latest CI, not an earlier chat or a stale artifact. Consult doc/component-finder-architecture.md and doc/component-finder.md for technical and operator contracts.
