#pragma once
// UI selects validated, documented driver presets. A copy is carried by the
// capture worker so no configuration changes race with decoding.
#include <array>
#include <cstddef>

namespace kinect_viewer
{
enum class ExposureMode { unchanged, automatic, semi_automatic, manual };
struct ExposurePreset
{
  const char *label;
  ExposureMode mode;
  float value; // compensation for auto; milliseconds otherwise
  float gain;
};
inline constexpr std::array<ExposurePreset, 13> exposure_presets{{
  {"Leave device exposure unchanged", ExposureMode::unchanged, 0, 1},
  {"Auto: -2 EV", ExposureMode::automatic, -2, 1},
  {"Auto: -1 EV", ExposureMode::automatic, -1, 1},
  {"Auto: 0 EV", ExposureMode::automatic, 0, 1},
  {"Auto: +1 EV", ExposureMode::automatic, 1, 1},
  {"Auto: +2 EV", ExposureMode::automatic, 2, 1},
  {"Semi-auto: 10 ms", ExposureMode::semi_automatic, 10, 1},
  {"Semi-auto: 16 ms", ExposureMode::semi_automatic, 16, 1},
  {"Semi-auto: 33 ms", ExposureMode::semi_automatic, 33, 1},
  {"Manual: 5 ms, gain 1x", ExposureMode::manual, 5, 1},
  {"Manual: 10 ms, gain 1x", ExposureMode::manual, 10, 1},
  {"Manual: 16 ms, gain 2x", ExposureMode::manual, 16, 2},
  {"Manual: 33 ms, gain 4x", ExposureMode::manual, 33, 4}
}};
struct DepthPreset
{
  const char *label;
  float minimum;
  float maximum;
};
inline constexpr std::array<DepthPreset, 4> depth_presets{{
  {"0.5-4.5 m (default)", 0.5f, 4.5f},
  {"0.5-2.0 m", 0.5f, 2.0f},
  {"0.5-3.0 m", 0.5f, 3.0f},
  {"1.0-4.5 m", 1.0f, 4.5f}
}};
struct CaptureSettings
{
  size_t exposure = 0;
  size_t depth = 0;
  bool bilateral = true;
  bool edge_aware = true;
  bool valid() const { return exposure < exposure_presets.size() && depth < depth_presets.size(); }
};

// Template keeps the policy testable without a physical Kinect. The actual
// implementation calls the existing libfreenect2 API before starting streams.
// That API does not return confirmation for color commands.
template<class Device, class Config>
bool applyCaptureSettings(Device &device, Config config, const CaptureSettings &settings)
{
  if (!settings.valid()) return false;
  const auto &depth = depth_presets[settings.depth];
  config.MinDepth = depth.minimum;
  config.MaxDepth = depth.maximum;
  config.EnableBilateralFilter = settings.bilateral;
  config.EnableEdgeAwareFilter = settings.edge_aware;
  device.setConfiguration(config);
  const auto &exposure = exposure_presets[settings.exposure];
  switch (exposure.mode)
  {
    case ExposureMode::unchanged: break;
    case ExposureMode::automatic: device.setColorAutoExposure(exposure.value); break;
    case ExposureMode::semi_automatic: device.setColorSemiAutoExposure(exposure.value); break;
    case ExposureMode::manual: device.setColorManualExposure(exposure.value, exposure.gain); break;
  }
  return true;
}
}
