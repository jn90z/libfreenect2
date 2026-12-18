# Credits and provenance

This project is a fork of [OpenKinect/libfreenect2](https://github.com/OpenKinect/libfreenect2). The original Kinect v2 USB driver, packet decoders, registration and Protonect reference application are the work of the OpenKinect community. The original [CONTRIB](CONTRIB) list, per-file copyright notices, [Apache 2.0](APACHE20) and [GPL 2.0](GPL2) license texts are retained. Academic citation: https://doi.org/10.5281/zenodo.50641.

## Branch maintenance

Joseph Niksa ([@jn90z](https://github.com/jn90z)) maintains the modernized fork and native viewer on `master`. The development snapshot remains on `modernization/portable-kinect-v2`; the unmodified original fork baseline is preserved on `archive/original-master`. Upstream maintainers and contributors are credited for the original project.

## Related work and modernization

- [hbmartin/libfreenect2-metal](https://github.com/hbmartin/libfreenect2-metal) and its contributors: inspiration and technical reference for explicit frame formats, registration output formats, pipeline discovery and future recording/replay and calibration work. Sources reviewed include the [0.4 migration guide](https://github.com/hbmartin/libfreenect2-metal/blob/600cef5283121fe37f166423c0e11c7e8a184309/doc/v0.4_migration.md), [registration implementation](https://github.com/hbmartin/libfreenect2-metal/blob/600cef5283121fe37f166423c0e11c7e8a184309/src/registration.cpp) and [packet pipeline interface](https://github.com/hbmartin/libfreenect2-metal/blob/600cef5283121fe37f166423c0e11c7e8a184309/include/libfreenect2/packet_pipeline.h). Our implementation preserves our branch's safety checks and prior API instead of wholesale importing the fork.
- Nicolas Cavigneaux (Bounga), [My Kinect Still Works](https://www.bounga.org/projects/2026/10/27/my-kinect-still-works/), October 27, 2026: inspired the renewed comparison of modern pipelines, the CPU fallback, and verifying actual compiled capabilities. The article is a reference, not a claim of copied code.
- Felix Järemo Lawin, Per-Erik Forssén and Hannes Ovrén: [Efficient Phase Unwrapping using Kernel Density Estimation, ECCV 2016](http://users.isy.liu.se/cvl/perfo/abstracts/jaremo16.html), the basis of the optional KDE depth algorithms.
- [Zstandard](https://github.com/facebook/zstd) (Meta Platforms and contributors): lossless recording compression via its public C API. Windows packaging includes the vcpkg Zstandard copyright/license notice and binary; no third-party source is copied into the viewer.
- libusb, libjpeg-turbo, GLFW, their transitive vcpkg dependencies, and Microsoft Visual C++ runtime: third-party dependencies; their applicable notices and redistribution terms remain separate. Portable builds include the original project licenses and dependency copyright files.

See [the modernization audit](doc/modernization-audit.md) for integration decisions. Future imported source must retain its original copyright and license notices, and the originating repository and revision must be recorded here or in the audit.
