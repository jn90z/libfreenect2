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

9. With the viewer idle, select **Record...**, choose a writable destination and capture color, infrared and depth to a `.k2rec` file. **Stop** closes the file. Select **Play file...** when idle to replay without a Kinect; the same camera views, snapshots, point cloud and measurement tools work on recorded data. Playback follows captured host timing on a best-effort basis (gaps are capped at five seconds). The file retains factory calibration and per-stream timestamps and sequence numbers. It stores complete listener frame sets, not hardware-triggered simultaneous exposures. Incomplete final records are rejected; complete preceding records remain playable.

**Storage:** New K2REC v2 recordings use Zstandard lossless compression with independent checksummed blocks for each stream. Existing uncompressed v1 recordings still play. Every decoded pixel, including invalid depth values, is preserved exactly; compression ratio depends on scene content and can approach raw size (~18 GB/min at 30 FPS). CPU and disk speed can reduce capture rate. Use a fast SSD with ample free space. The viewer reports recorded MiB. There is no seeking or playback pause yet. Stop and reopen to restart playback. The format is for this viewer, not Protonect raw USB dumps.

10. **Auto reconnect** (enabled by default for **Start**) retries live capture after five seconds without a complete valid frame set. It waits two seconds between attempts, re-enumerates USB using a fresh context, and reopens the original serial number with the same backend. It makes at most ten attempts per Start session; click **Stop** to cancel or uncheck the option before starting. Initial startup failures do not trigger a retry loop. USB open/close calls can take additional time. Recordings are finalized on a stream timeout rather than silently reopened or overwritten; playback never reconnects a sensor.

During live capture, the status area shows complete frame sets per second, rejected/missing component frames, per-stream sequence gaps (color/depth/IR), duplicate sequences, discontinuities and expired 100 ms listener waits. Sequence gaps are observed at the viewer, not a direct USB packet-loss measurement: decoding, listener coalescing and slow storage can contribute. Counters restart on each new connection. Duplicate and reset counts are summed across streams, and large/backward sequence jumps are counted as discontinuities, not as dropped frames. Frozen measurement snapshots remain frozen through reconnection.

11. Open **Camera settings** before starting live capture or recording. Choose a color-exposure preset (unchanged, automatic compensation from -2 to +2 EV, semi-auto 10/16/33 ms, or manual exposure/gain presets), a depth-processing range within 0.5–4.5 m, and bilateral or edge-aware filtering independently. Both filters are on by default. Settings are applied on the sensor worker before stream start and reused on reconnection. Stop before changing settings; playback never sends camera commands. Reset viewer settings restores the default processing range and filters, and leaves the camera exposure unchanged (select Auto: 0 EV to explicitly request automatic exposure). The status shows requested settings and reported color frame exposure/gain/gamma when available; the legacy color API returns no command confirmation. The display/measurement scale remains 0.5–4.5 m even when a narrower processing range is selected. Recordings store the resulting decoded data, not the requested settings or exposure telemetry. Hardware and optional GPU behavior require verification.

The viewer offers CPU and any compiled OpenCL/CUDA depth backends. A selected backend must initialize successfully; if not, select CPU. OpenGL remains a Protonect-only option for now. Run `Protonect.exe --list-pipelines` to list compiled backends (not runtime GPU availability); `dump` is library-only and is not a viewer selection. See `licenses/CREDITS.md` for provenance. `Protonect.exe` is included for advanced pipeline options and troubleshooting.

## Portability

No application installer is required. Library dependencies (including Zstandard) and the app-local Microsoft Visual C++ redistributable DLLs are provided alongside the executables. No DLL downloader, Visual Studio, vcpkg, Python, or separate .NET runtime installation is required to run this native application. Keep all files together. A verified earlier ZIP is 1,560,131 bytes compressed and 4,192,041 bytes extracted; exact sizes vary by build. The package inventory and SHA-256 hashes are in `PACKAGE-MANIFEST.json` (excluding the manifest itself), and vcpkg versions are in `dependency-versions.txt`. Microsoft runtime components are separately licensed under Microsoft's redistributable terms. The package does not install or alter USB drivers. USB driver setup may require administrator privileges. Windows provides the Universal CRT on supported modern systems.

See [the repository README](https://github.com/jn90z/libfreenect2/blob/modernization/portable-kinect-v2/README.md) for USB driver setup and source-build instructions.

This is a development preview: CI verifies compilation, hardware-independent tests and executable loading, but physical Kinect v2 and clean-system testing remain pending.

Source, driver documentation and issue reporting: https://github.com/jn90z/libfreenect2/tree/modernization/portable-kinect-v2
