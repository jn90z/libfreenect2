# Development preview release checklist

This checklist is for the modernization branch, not an upstream OpenKinect
release. Keep the original upstream branch and notices intact. Do not mark a
hardware or clean-PC test as passed without evidence from that configuration.

## Automated gate (each candidate commit)

- [ ] Windows x64 Release build and all CTest cases pass.
- [ ] Linux Release build and all CTest cases pass (including software OpenGL).
- [ ] Concurrent RGB and IR/depth producer stress test passes; delivered frames
  remain stable, matched IR/depth stay paired, and frame lifetime counts balance.
- [ ] Windows ZIP extracts, inventory/hashes match, required DLLs and notices are
  present, and verifier rejects modified, extra and missing files.
- [ ] Every packaged executable/DLL is x64 PE32+ and its normal/delay-load
  imports resolve to an app-local file or an allowed Windows component; the
  extracted audit matches the packaged report and rejects a missing libusb.
- [ ] Protonect pipeline enumeration/help and KinectV2Viewer self-test succeed
  directly from the extracted package with build/vcpkg paths removed.
- [ ] Hidden-window viewer smoke test plays a synthetic recording, steps both
  directions, changes preview modes, exits cleanly and leaves the package unchanged.
- [ ] Record the candidate commit, Actions run, artifact ID, package size and
  digest. Preserve dependency versions and licensing notices.

## Clean Windows validation (physical PC or fresh VM for no-device checks)

- [ ] Windows 10 x64 and Windows 11 x64: extract to a writable folder with spaces
  in its path; verify the ZIP before first launch; launch without Visual Studio,
  vcpkg, Kinect SDK or separately installed Visual C++ redistributable.
- [ ] With no sensor attached, launch, refresh and exit normally.
- [ ] Check read-only folder behavior and saved preferences across restarts.
- [ ] Verify USB driver installation and restoration separately from the app;
  record the driver and USB controller. Do not replace unrelated device drivers.

## Physical Kinect v2 gate (powered adapter, direct USB 3 connection)

- [ ] Detect serial and firmware; capture CPU color, IR, depth and registered
  color. Verify orientation, valid depth and stream dimensions.
- [ ] Run ten consecutive Start/Stop cycles; no hang, crash or remaining session.
- [ ] Run 30 minutes of CPU capture. Record complete FPS, sequence gaps,
  process memory and CPU usage periodically; note trends and dropped frames.
- [ ] Unplug/reconnect during capture; verify bounded reconnect to the same
  serial, Stop during retry, and no unintended switch to a second sensor.
- [ ] Save BMP, PFM and PLY; inspect dimensions, depth units, point orientation
  and color correspondence. Check frozen measurement against known geometry.
- [ ] Exercise 3D orbit/zoom, exposure presets, depth ranges and both filters;
  check reported metadata and output rather than assuming command success.
- [ ] Record a short scene to a fast SSD; stop, replay with the sensor removed,
  seek, step, pause and export. Compare source/replay values and observe disk
  usage and frame rate. Exercise recording interruption without overwriting
  an existing recording.
- [ ] Optional GPU builds: independently verify OpenGL, OpenCL and CUDA on
  supported hardware before claiming those configurations are validated.

For each test record OS/build, CPU/GPU, USB controller/driver, sensor serial
(redact in public logs if preferred), commit, test duration, outcome and
reproduction details. A skipped/unavailable test is not a pass. The standard
ZIP does not include OpenCL/CUDA and does not install a USB system driver.

## Release decision

Keep the artifact labeled **development preview** until clean Windows and
physical-sensor checks are complete. CI alone does not establish hardware
compatibility, sustained capture throughput or a complete Windows dependency
closure on an unmodified PC. Obtain maintainer approval before tagging a stable
release or changing the default branch. Retain the attribution and dependency
notices in any distributed ZIP.
