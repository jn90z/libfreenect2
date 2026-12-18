# libfreenect2 — Kinect v2 Portable

Modern C++ driver and native Windows application for the Microsoft Kinect v2 (Xbox One / Kinect for Windows v2).

**Maintainer of this modernization branch:** Joseph Niksa ([@jn90z](https://github.com/jn90z))  
**Branch:** `modernization/portable-kinect-v2`  
**Status:** Development preview. Windows and Linux CI pass at the last verified baseline; physical sensor and clean Windows system validation are still pending.

[Builds and downloads](https://github.com/jn90z/libfreenect2/actions/workflows/modern-build.yml) · [Portable guide](PORTABLE.md) · [Report an issue](https://github.com/jn90z/libfreenect2/issues) · [Credits](CREDITS.md) · [Release checklist](doc/release-checklist.md)

## Download and run (Windows x64)

1. Open the [Modern build workflow](https://github.com/jn90z/libfreenect2/actions/workflows/modern-build.yml), select a successful run for this branch, and download the **KinectV2-preview-x64** artifact. GitHub may require you to sign in.
2. Extract the Actions download and its contained `KinectV2-preview-x64.zip`. Keep all files in the extracted folder together.
3. Connect a powered Kinect v2 to a compatible USB 3 port and make sure its Windows USB driver is configured (see below).
4. Open **KinectV2Viewer.exe**, choose a sensor, select the available depth backend (CPU by default), and click **Start**.
5. Use **Save snapshot** for images, depth maps or point clouds. Click **Stop** before disconnecting the camera when possible.

No application installation, Python, .NET runtime installation, Visual Studio, Kinect SDK, or vcpkg is required to run the portable package. The application does not download DLLs at startup. Windows system components, a configured Kinect USB driver and compatible hardware remain prerequisites.

See the [portable application guide](PORTABLE.md) included in each ZIP.

## Application features

- Native Windows x64 application using C++17 and Win32.
- Sensor detection, serial-number selection, Start, Stop and Refresh controls.
- Live RGB (1920 × 1080), depth (512 × 424), infrared (512 × 424), and factory-registered color.
- CPU depth processing; selectable OpenCL/CUDA backends when compiled and initialized successfully.
- Firmware information, frame-set rate and rejected/missing frame counts.
- Interactive colored 3D view: click **3D view**, drag to orbit, scroll to zoom, and use **Reset view** to refit. Preview samples every second depth row and column in the 0.5–4.5 m display range; PLY export remains full-resolution.
- Frozen-frame measurement: click **Measure**, select A and B on registered color, and inspect camera-axis depth, slant range and 3D separation in millimeters. Measurements use the factory depth calibration, within the 0.5–4.5 m display range; this is an engineering estimate, not certified metrology. Capture may continue in the background; both selections and exports use the same frozen frame.
- Record and replay: select **Record...** while idle to store complete decoded color, IR and depth frame sets plus factory calibration in a versioned `.k2rec` file. **Stop** finalizes it. **Play file...** loads recordings without a sensor, including 3D and measurement support. New K2REC v2 recordings use fast, lossless, checksummed Zstandard compression; existing raw v1 files remain readable. Actual size depends on the scene, up to roughly 18 GB/min at 30 FPS for incompressible data. Playback has pause/resume, single-frame forward/backward stepping and a frame-position timeline. An index is built on open for both versions (up to one million frame sets); v2 blocks must contain a single checksummed Zstandard frame, and checksums are verified on decode. Playback timing is best-effort. Use a fast SSD; not all sensor frames are guaranteed to be saved. See [PORTABLE.md](PORTABLE.md) for details.
- Live control: configuration, infrared calibration and listener replacement are serialized with decoder execution. Use a single control thread; do not invoke control operations from frame callbacks. Invalid depth ranges are rejected, and packets may be dropped while a configuration is applied. Raw replay validates documented filename fields and supports the legacy timestamp-first naming convention.
- Worker reliability: decoder exceptions stop the affected worker without abandoning its current packet; USB callback failures stop resubmission and permit cancellation. Raw-file replay reuses its synchronous input buffer, joins completed threads and retains independent raw IR/depth payloads. Profiling uses a monotonic clock without initializing GLFW in CPU workers.
- Backend initialization: unavailable OpenGL contexts, missing functions, shader failures and incomplete framebuffers now fail without exiting the application. Default library selection tries other compiled backends and then CPU; explicitly selected backends report failure rather than silently switching. Linux CI also checks missing-display recovery and repeated OpenGL construction/destruction.
- Depth-filter consistency: CPU, OpenGL, OpenCL and CUDA enforce the configured depth range even when edge filtering is disabled, and an optional bilateral mask is only used when produced. KDE variants clip the corrected output depth. Linux CI exercises CPU and software OpenGL; hardware OpenCL/CUDA validation remains pending.
- USB stream recovery: invalid or missing transfers discard partial frame assembly; RGB framing verifies both packet and JPEG markers, reacquires a valid packet after stray data, and retries transient packet-buffer allocation failures.
- Live recovery and diagnostics: **Auto reconnect** retries the same serial/backend after a five-second complete-frame timeout, with a ten-attempt limit and cancellable retry delays. Status shows complete FPS, rejected frames, observed per-stream sequence gaps, duplicates, discontinuities and expired listener waits. These are delivered-frame diagnostics, not a USB packet-loss measurement. Recording is finalized on timeout rather than automatically overwritten.
- Camera settings: while idle, choose automatic exposure compensation, semi-automatic or manual exposure/gain presets, depth processing range, bilateral noise filtering and edge-aware filtering. Settings apply before Start/Record and on reconnect. The status distinguishes requested settings from reported color frame metadata; the legacy exposure API provides no success return. See [PORTABLE.md](PORTABLE.md).
- Portable preferences: camera presets, backend, preferred sensor serial and reconnect behavior are saved beside the executable in a versioned `KinectV2Viewer.settings` file, not in the registry. Changes are written via a temporary file then replaced; read-only folders remain usable. A missing preferred sensor is not silently replaced. Invalid settings fall back to defaults while preserving the file until an explicit reset.
- Capture/preview performance: reusable snapshot buffers are returned only after all UI consumers release them, retaining immutable frozen measurements and preventing stale image data. The software 3D renderer and Windows offscreen drawing buffers also reuse storage. Actual camera throughput remains subject to hardware, recording and backend performance.
- Buffered frame delivery: the viewer opts into the driver's bounded one-pending-set listener. While the UI worker processes a delivered set, the decoders may prepare the next set. Pending IR/depth are matched by sequence and timestamp; color is grouped by arrival. Existing library callers using the original listener constructor retain drop-while-busy behavior.
- CPU depth processing: scratch matrices are reused per processor; edge-only filtering initializes a neutral bilateral mask, and depth range clipping remains active even when edge filtering is disabled.
- Snapshot export:

| Format | Content |
|---|---|
| BMP | RGB, infrared intensity, depth intensity or registered color |
| PFM | Decoded or factory-undistorted 32-bit float depth, in millimeters |
| PLY | Colored point cloud, XYZ in meters and RGB color |

PFM preserves invalid sample values and is little-endian, bottom row first. PLY contains valid finite geometry, with +X right, +Y down and +Z forward in the depth-camera frame. Unmapped registered colors may be black. This exports a single frame, not a fused mesh.

`Protonect.exe` remains a separate CLI/reference viewer for debugging and testing the shared driver. It is not required to launch KinectV2Viewer.

### Development status

| Component | Status |
|---|---|
| Windows x64 / Linux build | Automated CI |
| Native viewer | Implemented; sensor validation pending |
| CPU depth processing | Included in standard build |
| OpenGL | Optional Protonect backend; requires compatible GPU/context |
| OpenCL / CUDA | Optional code paths; not included in standard CI ZIP |
| Metal, body tracking, firmware updates | Not implemented in this branch |
| Interactive 3D viewer | Implemented (software rendering); hardware validation pending |
| Recording/replay | Implemented (lossless compression); hardware validation pending |
| Live reconnect and stream diagnostics | Implemented; hardware validation pending |
| Exposure/depth processing presets | Implemented; hardware validation pending |

## Package contents and size

The portable bundle includes both executables, `freenect2.dll`, libusb, TurboJPEG, GLFW, Zstandard, transitive vcpkg DLLs and app-local Microsoft Visual C++ runtime DLLs. It also includes documentation and licensing notices. Do not distribute just the viewer executable without its associated libraries.

A verified example is [build 50227772876 (baf9915)](https://github.com/jn90z/libfreenect2/actions/runs/50227772876):

| Item | Size (bytes) |
|---|---:|
| KinectV2Viewer.exe | 84,992 |
| Protonect.exe | 78,848 |
| freenect2.dll | 258,560 |
| Inner portable ZIP | 1,560,131 |
| Entire extracted package | 4,192,041 |

A newer [verified build 50337599606 (3eb78ce)](https://github.com/jn90z/libfreenect2/actions/runs/50337599606) contains 39 inventoried files totaling 5,258,728 bytes (excluding the manifest); the outer Actions download is 1,945,162 bytes. Sizes vary by build configuration and dependency versions. Portable packages include `PACKAGE-MANIFEST.json` with per-file size and SHA-256, and `dependency-versions.txt` with vcpkg version information. The manifest lists the package files excluding itself. New packages also include `Verify-Portable.ps1`: run it in PowerShell from the freshly extracted folder before first launch to check file inventory, sizes and SHA-256 hashes. This detects missing or modified files but is not a digital signature. The Windows build also generates `dependency-imports.txt`, an x64 PE import audit showing which normal and delay-load DLL imports are app-local and which use allowed Windows components. The build fails if a non-system import is absent. This is not a test of dynamically loaded drivers, GPU libraries or a clean Windows installation.

## Hardware and driver setup

- Kinect **v2** (Xbox One or Kinect for Windows v2) with its powered Windows/USB adapter.
- A compatible USB 3 controller and cable. USB 2 is not supported. Avoid hubs when diagnosing enumeration or bandwidth problems.
- Windows 10/11 x64 is the intended portable application target; Windows Server 2022 runner builds and smoke tests are automated. Real Windows 10/11 sensor testing is pending.
- Kinect v1 / Xbox 360 devices are not supported by this project; use [libfreenect](https://github.com/OpenKinect/libfreenect) for that generation.

### Windows USB driver

The USB system driver is separate from the user-mode DLL bundle. The branch requests the UsbDk backend through libusb on Windows.

1. Obtain UsbDk from its [official releases](https://github.com/daynix/UsbDk/releases) and follow its installation guidance. Administrative privileges may be necessary.
2. Connect the powered Kinect v2 and refresh the sensor list.
3. If UsbDk is unsuitable, the original project documents libusbK as an alternative using [Zadig](https://zadig.akeo.ie/). Follow the [upstream Windows driver instructions](https://github.com/OpenKinect/libfreenect2#installation) carefully. Do not configure both alternative driver approaches simultaneously or replace unrelated USB device drivers.

The portable ZIP intentionally excludes USB driver installers; it does not change the operating system driver configuration. Driver installation, compatibility and restoration procedures require separate validation on the target PC.

## Build from source

This section is for developers, not portable application users. The maintained build configuration uses CMake 3.16+ and C++17. CI currently uses Visual Studio 2022 on Windows and Ubuntu 24.04 on Linux.

Clone this branch rather than the original upstream source:

```bash
git clone --branch modernization/portable-kinect-v2 https://github.com/jn90z/libfreenect2.git
cd libfreenect2
```

### Windows x64

Install [Visual Studio 2022 / Build Tools](https://visualstudio.microsoft.com/downloads/) with Desktop development with C++, [CMake](https://cmake.org/download/), Git and [vcpkg](https://github.com/microsoft/vcpkg). Bootstrap vcpkg according to its documentation and set its location.

PowerShell, from the repository root:

```powershell
# Set this to the location of your bootstrapped vcpkg installation.
$env:VCPKG_ROOT = 'C:\vcpkg'
$vcpkg = Join-Path $env:VCPKG_ROOT 'vcpkg.exe'

& $vcpkg install libusb:x64-windows 'libjpeg-turbo[turbojpeg]:x64-windows' glfw3:x64-windows zstd:x64-windows
if ($LASTEXITCODE -ne 0) { throw 'Dependency installation failed' }

$prefix = Join-Path $env:VCPKG_ROOT 'installed/x64-windows'
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 "-DCMAKE_PREFIX_PATH=$prefix" -DDEPENDS_DIR=OFF -DENABLE_CUDA=OFF -DENABLE_OPENCL=OFF -DENABLE_VAAPI=OFF -DENABLE_TEGRAJPEG=OFF -DBUILD_OPENNI2_DRIVER=OFF

cmake --build build --config Release --parallel
$env:PATH = "$prefix/bin;$env:PATH"
ctest --test-dir build -C Release --output-on-failure

cmake --install build --config Release --prefix "$PWD/stage"
Copy-Item "$prefix/bin/*.dll" stage/bin/ -Force
.\stage\bin\KinectV2Viewer.exe
```

The last commands create a local runtime directory. For a redistributable ZIP with dependency notices, the build-information manifest and smoke tests, use the [CI packaging workflow](.github/workflows/modern-build.yml). The source build does not use vcpkg's separate upstream libfreenect2 port; it builds this fork using vcpkg-provided dependencies.

### Linux (Ubuntu 24.04)

The shared driver and command-line/reference viewer are built on Linux. The native Win32 application is Windows-only.

```bash
sudo apt-get update
sudo apt-get install -y build-essential cmake libusb-1.0-0-dev libturbojpeg0-dev libglfw3-dev libgl1-mesa-dev libzstd-dev ninja-build

cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DDEPENDS_DIR=OFF -DENABLE_CUDA=OFF -DENABLE_OPENCL=OFF -DENABLE_VAAPI=OFF -DENABLE_TEGRAJPEG=OFF -DBUILD_OPENNI2_DRIVER=OFF
cmake --build build --parallel
ctest --test-dir build --output-on-failure
sudo cp platform/linux/udev/90-kinect2.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
```

Reconnect the Kinect after installing the device-access rule. Run `./build/bin/Protonect` (or pass `cpu` to select CPU decoding). macOS and legacy platforms are not currently part of this branch's test matrix.

### Pipeline and diagnostics

```powershell
.\Protonect.exe --list-pipelines
.\Protonect.exe --help
.\Protonect.exe cpu
```

The pipeline list indicates compiled support, not GPU readiness. Explicitly selecting an unavailable backend reports an error. The native viewer intentionally avoids OpenGL worker initialization; optional GPU backends need real equipment validation.

### GitHub Actions

- Install dependencies with vcpkg (Windows) or apt (Linux).
- Configure modern CMake, compile and run hardware-independent regression tests, including concurrent frame ownership and bounded-buffer stress testing.
- Install the Windows build into a staging directory, collect runtime and dependency libraries and notices.
- Audit x64 binary imports against bundled DLLs and allowed Windows components; include the report in the manifest.
- Extract the exact ZIP, verify inventory and SHA-256 hashes, exercise corruption/missing-file and unresolved-import rejection, and run executable smoke tests (including the actual hidden viewer window, worker playback, stepping, mode switches and shutdown using a synthetic recording) from the extracted folder with vcpkg/build paths removed.
- Publish a compressed portable artifact with a manifest and dependency inventory.

The build runner already has Windows system components; successful smoke tests are not a substitute for testing on a clean PC with a physical sensor.

## Troubleshooting

- **No sensor:** check adapter power, USB 3 connection, driver and whether another application has claimed the device.
- **DLL errors:** extract the complete ZIP, keeping DLLs beside the executables. Do not download random DLLs from third-party DLL websites.
- **GPU errors:** select CPU; check `Protonect --list-pipelines` for the compiled capabilities.
- **Timeouts or disconnects:** stop capture, reconnect the sensor and refresh. If Auto reconnect is enabled, live capture retries the original sensor with a bounded retry count; recording is finalized rather than automatically restarted.

For issues include the branch/commit, artifact or build ID, Windows/Linux version, USB controller, device/driver configuration, selected backend and diagnostics. See the [upstream troubleshooting wiki](https://github.com/OpenKinect/libfreenect2/wiki/Troubleshooting) for protocol and hardware background.

## C++ ownership and compatibility

`Frame` and `PacketPipeline` are explicitly non-copyable and non-movable: their historical implicit shallow copies could duplicate owning pointers and cause double deletion. Keep them at stable addresses and transfer ownership through pointers (for example `std::unique_ptr<Frame>` or a new pipeline passed to `openDevice`). To duplicate pixel data, allocate a separate frame and explicitly copy its pixels and metadata. This is a deliberate source-compatibility tightening for previously unsafe code; public object layout is unchanged. `FrameListener` callbacks and pipeline transfer rules remain unchanged.

## Source organization

| Path | Purpose |
|---|---|
| `include/libfreenect2/` | Public driver API |
| `src/` | USB, decoding, frame handling and registration |
| `examples/KinectV2Viewer.cpp` | Native Windows application |
| `examples/Protonect.cpp` | Reference viewer / diagnostic utility |
| `tests/` | Hardware-independent regression tests |
| `doc/modernization-audit.md` | Related-fork audit and integration decisions |
| `.github/workflows/modern-build.yml` | Build, test and portable packaging |

## Maintenance, credits and licensing

This modernization branch is maintained by **Joseph Niksa ([@jn90z](https://github.com/jn90z))**. The original driver and reference application originate from the OpenKinect project. This branch is not an official Microsoft or OpenKinect release.

Original author attribution, source notices and license texts remain in [CREDITS.md](CREDITS.md), [CONTRIB](CONTRIB), [APACHE20](APACHE20) and [GPL2](GPL2). The original dual-license terms (Apache 2.0 or GPL 2.0, as applicable to the source) are unchanged. Bundled third-party libraries and Microsoft runtime components retain their respective notices and terms.

See [credits and provenance](CREDITS.md) for the original project, academic citations, libfreenect2-metal, and related work. See the [modernization audit](doc/modernization-audit.md) for the integration approach.
