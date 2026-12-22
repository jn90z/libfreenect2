#pragma once
// Portable, versioned fixture calibration. The gauge establishes a rigid
// coordinate system; it must never be used to rescale the camera depth data.
#include "scan_session.h"
#include <sstream>
#include <locale>
#include <string>
#include <iomanip>

namespace component_finder::scan {
struct GaugeMarker {
  unsigned id=0;
  double x_mm=0,y_mm=0,size_mm=0; // center and edge length, aligned with fixture X/Y
};
struct FixtureProfile {
  std::string id;
  unsigned revision=0;
  Fixture fixture;
  double board_plane_offset_mm=0; // positive towards the observing camera
  std::vector<GaugeMarker> markers;
  double roi_x_mm=0,roi_y_mm=0; // board ROI origin relative to gauge center
};
inline bool valid(const FixtureProfile &p){
  if(p.id.empty()||p.id.size()>64||!p.revision||p.revision>1000000000u||!valid(p.fixture)||
     !std::isfinite(p.board_plane_offset_mm)||std::abs(p.board_plane_offset_mm)>100||
     !std::isfinite(p.roi_x_mm)||!std::isfinite(p.roi_y_mm)||
     std::abs(p.roi_x_mm)>5000||std::abs(p.roi_y_mm)>5000||p.markers.size()>64)return false;
  for(char c:p.id)if(!((c>='a'&&c<='z')||(c>='A'&&c<='Z')||
    (c>='0'&&c<='9')||c=='_'||c=='-'))return false;
  // No markers = manual-only gauge. Otherwise the first three marker centers
  // must describe the same origin, X and Y baselines as manual registration.
  if(!p.markers.empty()&&p.markers.size()<3)return false;
  for(size_t i=0;i<p.markers.size();++i){
    const auto &m=p.markers[i];
    if(m.id>999||!std::isfinite(m.x_mm)||!std::isfinite(m.y_mm)||
       !std::isfinite(m.size_mm)||std::abs(m.x_mm)>5000||std::abs(m.y_mm)>5000||
       m.size_mm<1||m.size_mm>250)return false;
    for(size_t j=0;j<i;++j){
      const auto &n=p.markers[j];const auto half=(m.size_mm+n.size_mm)/2;
      if(m.id==n.id||(std::abs(m.x_mm-n.x_mm)<half&&std::abs(m.y_mm-n.y_mm)<half))return false;
    }
  }
  if(!p.markers.empty()){
    const auto &o=p.markers[0],&x=p.markers[1],&y=p.markers[2];
    if(o.x_mm!=0||o.y_mm!=0||x.x_mm!=p.fixture.baseline_x_mm||x.y_mm!=0||
       y.x_mm!=0||y.y_mm!=p.fixture.baseline_y_mm)return false;
  }
  return true;
}
inline std::optional<AnchorTriplet> boardAnchors(const FixtureProfile &p,AnchorTriplet a){
  if(!valid(p))return {};
  auto pose=estimatePose(p.fixture,a);
  if(!pose)return {};
  const auto shift=pose->z_axis*(-p.board_plane_offset_mm/1000)-
    pose->x_axis*(p.roi_x_mm/1000)-pose->y_axis*(p.roi_y_mm/1000);
  // Translate the gauge origin to the board ROI without changing scale or axes.
  a.origin=a.origin-shift;a.x_marker=a.x_marker-shift;a.y_marker=a.y_marker-shift;
  if(!estimatePose(p.fixture,a))return {};
  return a;
}
} // namespace component_finder::scan
