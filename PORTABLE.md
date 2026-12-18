# Kinect v2 portable preview (Windows x64)

Maintainer: Joseph Niksa ([@jn90z](https://github.com/jn90z)).

## Run

1. Extract the entire ZIP to a writable folder. Keep the executable and DLLs together.
2. Connect a powered Kinect v2 directly to a compatible USB 3 port.
3. Make sure its USB driver is configured for libfreenect2 (see the repository's Windows driver setup instructions).
4. Open `KinectV2Viewer.exe`. Select a detected serial number or **First available**, then select **Start**.
5. Use **Refresh** when idle to discover newly connected sensors. Use **Stop** before unplugging when possible.
6. Select **Save snapshot** to export the color image, depth preview, infrared preview or registered color as BMP. Depth and IR BMP snapshots contain display intensities. The same menu exports decoded depth and factory-undistorted depth as lossless 32-bit float PFM files (millimeters, little-endian, bottom row first) or a colored binary PLY point cloud (XYZ in meters with RGB; +X right, +Y down, +Z forward in the depth-camera frame). PLY contains finite valid depth points, including black points when no color was registered; it is a single frame, not a fused mesh. Open PLY in a compatible 3D viewer such as CloudCompare or MeshLab.

7. Click **3D view** to switch from the four camera panels to a live colored point cloud. Drag to orbit, scroll to zoom, and click **Reset view** to fit the scene again. The preview samples every second row and column in the 0.5–4.5 m display range; PLY exports retain full-resolution valid points. Click **Camera views** to return.

8. Click **Measure** after receiving registered depth. The displayed image freezes while capture can continue. Click two points in the registered image to see camera-axis Z and straight-line 3D separation in millimeters. Each selected point also shows range from the camera origin; invalid or out-of-range samples are rejected. **Clear points** clears selections; a third valid click starts a new pair. **Exit measure** returns to camera views. The snapshot menu exports the frozen frame while measuring. Measurements use factory calibration and are estimates, not calibrated metrology.

The viewer offers CPU and any compiled OpenCL/CUDA depth backends. A selected backend must initialize successfully; if not, select CPU. OpenGL remains a Protonect-only option for now. Run `Protonect.exe --list-pipelines` to list compiled backends (not runtime GPU availability); `dump` is library-only and is not a viewer selection. See `licenses/CREDITS.md` for provenance. `Protonect.exe` is included for advanced pipeline options and troubleshooting.

## Portability

No application installer is required. Library dependencies and the app-local Microsoft Visual C++ redistributable DLLs are provided alongside the executables. No DLL downloader, Visual Studio, vcpkg, Python, or separate .NET runtime installation is required to run this native application. Keep all files together. A verified earlier ZIP is 1,560,131 bytes compressed and 4,192,041 bytes extracted; exact sizes vary by build. The package inventory and SHA-256 hashes are in `PACKAGE-MANIFEST.json` (excluding the manifest itself), and vcpkg versions are in `dependency-versions.txt`. Microsoft runtime components are separately licensed under Microsoft's redistributable terms. The package does not install or alter USB drivers. USB driver setup may require administrator privileges. Windows provides the Universal CRT on supported modern systems.

See [the repository README](https://github.com/jn90z/libfreenect2/blob/modernization/portable-kinect-v2/README.md) for USB driver setup and source-build instructions.

This is a development preview: CI verifies compilation, hardware-independent tests and executable loading, but physical Kinect v2 and clean-system testing remain pending.

Source, driver documentation and issue reporting: https://github.com/jn90z/libfreenect2/tree/modernization/portable-kinect-v2
