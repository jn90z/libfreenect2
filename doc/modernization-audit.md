# Modernization audit: libfreenect2-metal

Compared the Windows modernization branch (7ec9461) with [hbmartin/libfreenect2-metal](https://github.com/hbmartin/libfreenect2-metal) on 2026-12-17. Its 0.4 migration guide documents an ABI change; rebuilding consumers is required for a wholesale migration. Our goal is incremental, source-compatible improvement and a portable Windows viewer.

| Area | Finding / direction |
|---|---|
| Factory registration | Retain our independent coordinate bounds, finite-value checks, clipped filter windows and RAII scratch ownership; the compared fork's factory registration lacks these guards. Adopt typed frame construction and output-format propagation. |
| Vision / projective calibration | Evaluate separately; avoid silently replacing factory calibration or applying depth correction. |
| Backend discovery | Compare compiled vs runtime-ready backend discovery and strict selection; CPU remains fallback. GPU context lifecycle must be validated on Windows before exposing OpenGL in our worker. |
| RGB decoder fallback | Audit runtime decoder health and failure handling separately from depth backend selection. |
| Recording/replay | Evaluate versioned manifest, timestamps, durability, path validation and deterministic replay before importing. |
| Device health and reconnect | Evaluate per-stream counters and reconnect state machine; test disconnects on real hardware. |
| Quality gates | Extend existing tests with sanitizer/fuzz coverage; Windows and Linux CI remain required. |
| Metal and CUDA | Evaluate platform-specific backends independently; do not force Apple-only dependencies into Windows portable builds. |

The typed-frame API and output format handling are inspired by the fork's 0.4 migration documentation and registration implementation, adapted to preserve our existing bounds fixes and legacy Invalid-format callers. Existing OpenKinect licensing remains unchanged. The native viewer now uses factory registration and reuses scratch buffers; no new GUI dependencies are required. Physical camera validation remains pending.

## Backend discovery and attribution

Added a hardware-free compiled pipeline list and strict explicit selection inspired by the [fork's pipeline API](https://github.com/hbmartin/libfreenect2-metal/blob/600cef5283121fe37f166423c0e11c7e8a184309/include/libfreenect2/packet_pipeline.h). Initialization health is checked before streams start, not claimed as proof of runtime decoding. OpenGL can exit during context initialization and remains restricted to Protonect; the native viewer does not probe it. See [CREDITS](../CREDITS.md).
