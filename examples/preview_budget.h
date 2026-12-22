#pragma once
// Lightweight, dependency-free preview quality governor. Only display density
// changes; raw depth, full-resolution export and recording are never decimated.
// A sustained overload must trigger before changing quality; a longer quiet
// period is required to recover quality so the preview does not oscillate.
#include <array>
#include <cmath>
#include <cstddef>

namespace kinect_viewer {
class PreviewBudget {
  static constexpr std::array<int,5> strides{{2,3,4,6,8}};
  size_t level_=0;
  unsigned slow_=0,fast_=0;
public:
  static constexpr double high_ms=30,low_ms=18;
  static constexpr unsigned slow_frames=8,fast_frames=30;
  int stride() const {return strides[level_];}
  void observe(double milliseconds){
    if(!std::isfinite(milliseconds)||milliseconds<0){slow_=fast_=0;return;}
    if(milliseconds>high_ms){
      fast_=0;
      if(++slow_>=slow_frames){if(level_+1<strides.size())++level_;slow_=0;}
    }else if(milliseconds<low_ms){
      slow_=0;
      if(++fast_>=fast_frames){if(level_>0)--level_;fast_=0;}
    }else slow_=fast_=0;
  }
};
} // namespace kinect_viewer
