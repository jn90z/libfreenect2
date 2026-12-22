# ComponentFinder — PCB reverse-engineering development

**Development branch:** `component-finder` · **Maintainer:** Joseph Niksa

This branch develops an independent engineering inspection application for building preliminary BOMs from physical PCB samples. The initial ComponentFinder preview imports photographs, supports manual component boxes and evidence attachment, calibrated package hints, resistor marking hints, project persistence and CSV BOM export. A private SQLite catalog stores engineer-approved reference crops and geometry, imports local package templates, and proposes vendor-neutral package candidates. Local CAD model inventory and geometry ranking support operator-reviewed manufacturer/part candidates; the portable PowerShell scripts index installed CAD files and launch the existing Kinect capture viewer. No scan data is sent out. A separate native ComponentFinderScan tool processes captured Kinect PLY frames into registered observed geometry and coverage reports using manual fixture anchors or measured multi-marker 3D correspondences and reusable versioned local fixture profiles. Marker-based replay supports tracking loss/reacquisition, independent gauge/ROI origins and direction-based viewpoint IDs. Adaptive display density, bounded retained geometry, optional single-frame decode prefetch, local hardware inventory and stage timing improve resource visibility. An opt-in experimental OpenCL depth build is separate from the CPU baseline; GPU reconstruction is not integrated. Automatic visual detection, OCR, STEP/DXF geometry extraction and live 3D fusion remain upcoming work. See the [engineering architecture and implementation backlog](doc/component-finder-architecture.md). See [ComponentFinder workflow and roadmap](doc/component-finder.md). The original Kinect viewer remains available, and `master` is unchanged.

# libfreenect2 — Kinect v2 Portable

A modernized C++17 Kinect v2 driver and standalone native Windows viewer. This independently maintained fork of [OpenKinect/libfreenect2](https://github.com/OpenKinect/libfreenect2) supports Kinect v2 (Xbox One / Kinect for Windows v2), not Kinect v1.

**Maintainer:** Joseph Niksa ([@jn90z](https://github.com/jn90z))  
**Status:** Hardware-testing preview — automated validation passed; physical sensor and clean Windows validation pending.

[Download the verified Windows x64 test candidate](https://github.com/jn90z/libfreenect2/actions/runs/50403498261/artifacts/17274081341) · [All builds](https://github.com/jn90z/libfreenect2/actions/workflows/modern-build.yml) · [User guide](PORTABLE.md) · [Hardware test checklist](doc/release-checklist.md)

## Download and run

1. Download the **KinectV2-preview-x64** artifact. GitHub may require sign-in. Extract the Actions download and the inner portable ZIP to a writable folder.
2. Keep all executables, DLLs and notices together. Optionally run `.\Verify-Portable.ps1` in PowerShell from that freshly extracted directory.
3. Connect a powered Kinect v2 directly to a compatible USB 3 port and configure the Windows USB driver if required (see below).
4. Run **KinectV2Viewer.exe**, refresh the sensor list, select **CPU**, and click **Start**.
5. Click **Stop** before disconnecting when possible.

The application does not require an installer, Visual Studio, Kinect SDK, Python, .NET installation, vcpkg or a runtime DLL downloader. It bundles its user-mode libraries; Windows and a correctly configured USB system driver are still required.

## Current state

The [verified test candidate](https://github.com/jn90z/libfreenect2/actions/runs/50403498261) is commit [77f3195](https://github.com/jn90z/libfreenect2/commit/77f31957be6573be3a97c2ce328027d91ba3d5a0).

| Validation | Status |
| --- | --- |
| Windows x64 Release build and CTest | 10/10 passed |
| Linux Release build and CTest | 13/13 passed |
| Portable ZIP integrity and x64 DLL import audit | Passed |
| Hidden-window viewer playback and controls self-test | Passed |
| Real Kinect v2 capture, reconnect and sustained performance | Pending |
| Clean Windows 10/11 validation | Pending |
| Optional GPU hardware validation | Pending |

Feature development is paused for physical testing. This is not a stable release, and the automated tests do not prove hardware compatibility or frame-rate performance. Record results using the [release checklist](doc/release-checklist.md) and include the tested source commit and artifact.

## Viewer features

- Live RGB (1920 × 1080), depth and infrared (512 × 424), and factory-registered color.
- Sensor selection, firmware information, complete-frame FPS, sequence gaps, rejected frames and bounded automatic reconnect.
- Interactive colored 3D point cloud and frozen two-point measurements using factory calibration (engineering estimates, not certified metrology).
- BMP snapshot images, PFM floating-point depth maps in millimeters and PLY colored point clouds in meters.
- Lossless K2REC v2 recording with checksummed Zstandard compression and sensor-free replay; legacy raw v1 recordings remain readable. Pause, step and seek. Use a fast SSD with ample space; incompressible recording can approach 18 GB/min at 30 FPS.
- Exposure presets, independent depth filters, depth range settings and portable preferences.

The standard package includes CPU processing. OpenGL is available through the separate **Protonect** reference utility; OpenCL/CUDA are optional source-build paths and are not included in the standard ZIP. Protonect is not required to launch the native viewer. Body tracking, Metal and firmware updates are not implemented.

See [the portable guide](PORTABLE.md) for operating details, formats, diagnostics and limitations.

## Portable package

The verified example contains 40 inventoried files totaling 5,273,442 bytes (excluding the manifest). The outer Actions artifact is 1,949,590 bytes, about 1.86 MiB. Sizes vary by build.

- KinectV2Viewer.exe, Protonect.exe and freenect2.dll.
- libusb, TurboJPEG, GLFW, Zstandard, transitive DLLs and app-local Microsoft Visual C++ runtime.
- Documentation, original licenses and third-party notices.
- PACKAGE-MANIFEST.json, dependency-versions.txt, dependency-imports.txt and Verify-Portable.ps1.

CI verifies the exact extracted ZIP, hashes and x64 normal/delay-load DLL imports, exercises missing/corrupt-file rejection and runs both executable smoke tests without development-tool paths. Integrity verification is not digital signing; driver/OS/GPU compatibility still requires physical testing. GitHub Actions artifacts expire; use the [workflow](https://github.com/jn90z/libfreenect2/actions/workflows/modern-build.yml) to locate newer successful builds.

## Hardware and driver setup

- Kinect **v2** with its powered Windows/USB adapter and a compatible USB 3 controller. USB 2 is not supported.
- Windows 10/11 x64 is the intended viewer target. Windows Server 2022 and Ubuntu 24.04 are the CI build environments.
- Kinect v1 / Xbox 360 owners should use [libfreenect](https://github.com/OpenKinect/libfreenect).

### Windows USB driver

The portable ZIP does not install or modify system drivers. The Windows driver requests the UsbDk backend through libusb.

1. Obtain UsbDk through its [official releases](https://github.com/daynix/UsbDk/releases) and follow its installation guidance; administrator privileges may be needed.
2. Connect the powered Kinect v2 and refresh the sensor list.
3. If UsbDk is unsuitable, the original project documents libusbK via [Zadig](https://zadig.akeo.ie/). Follow [upstream driver instructions](https://github.com/OpenKinect/libfreenect2#installation) carefully. Do not configure both alternative approaches simultaneously or replace unrelated USB device drivers.

## Troubleshooting

- **No sensor:** check adapter power, direct USB 3 connection, driver configuration and whether another application holds the device.
- **DLL error:** extract the complete ZIP; do not download random DLLs from third-party sites.
- **GPU error:** select CPU. `Protonect --list-pipelines` indicates compiled support, not GPU availability.
- **Timeout or disconnect:** Stop, reconnect, then Refresh. Auto reconnect retries the same sensor within a bounded limit; recording is finalized instead of automatically restarted.

When reporting a test outcome, include Windows version, USB controller/driver, selected backend, build ID, status messages and reproduction steps.

## Source and branches

| Branch | Purpose |
| --- | --- |
| master | Maintained default branch; hardware-testing preview |
| modernization/portable-kinect-v2 | Preserved verified development snapshot |
| archive/original-master | Original fork baseline before modernization |

See the [build and development guide](doc/build-and-development.md), [driver change summary](doc/driver-changes.md), [modernization audit](doc/modernization-audit.md) and [GitHub Actions workflow](.github/workflows/modern-build.yml). The native Win32 viewer is Windows-only; Linux builds the driver and Protonect. macOS and legacy platform validation are outside the current test matrix.

## Credits and licensing

This fork retains the original OpenKinect contributors, copyright notices, [CONTRIB](CONTRIB), [Apache 2.0](APACHE20) and [GPL 2.0](GPL2) license texts. The original dual-license terms (Apache 2.0 or GPL 2.0, as applicable to the source) remain unchanged; bundled third-party and Microsoft runtime components retain their own terms and notices. See [CREDITS.md](CREDITS.md) for attribution, academic citations and related projects.

The modernization and native viewer are maintained by Joseph Niksa. This is an independent fork, not an official Microsoft or OpenKinect release.
