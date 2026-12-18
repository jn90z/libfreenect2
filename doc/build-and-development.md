# Build and development guide

This section is for developers, not portable application users. The maintained build configuration uses CMake 3.16+ and C++17. CI currently uses Visual Studio 2022 on Windows and Ubuntu 24.04 on Linux.

Clone the maintained default branch:

```bash
git clone --branch master https://github.com/jn90z/libfreenect2.git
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

The last commands create a local runtime directory. For a redistributable ZIP with dependency notices, the build-information manifest and smoke tests, use the [CI packaging workflow](../.github/workflows/modern-build.yml). The source build does not use vcpkg's separate upstream libfreenect2 port; it builds this fork using vcpkg-provided dependencies.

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

Reconnect the Kinect after installing the device-access rule. Run `./build/bin/Protonect` (or pass `cpu` to select CPU decoding). macOS and legacy platforms are not currently part of the current test matrix.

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

