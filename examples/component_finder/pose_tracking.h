#pragma once
// Geometry-only tracking from identified 3-D fiducial centers. A future
// image detector supplies synchronized depth-camera coordinates (meters).
// No image detection, visual odometry, or prediction is performed here.
#include "fixture_profile.h"

namespace component_finder::scan {
struct MarkerObservation { unsigned id; Vec3 camera_m; };
struct MarkerPose { AnchorTriplet anchors; double rms_mm,max_error_mm; };
inline Vec3 plus(Vec3 a,Vec3 b){return a-b*-1;}
inline std::optional<MarkerPose> fitMarkerPose(const FixtureProfile &p,const std::vector<MarkerObservation> &obs){
  if(!valid(p)||obs.size()<3||obs.size()>p.markers.size())return {};
  struct Match { double x,y;Vec3 camera; };
  std::vector<Match> matches;matches.reserve(obs.size());
  std::array<bool,1000> seen{};
  double mx=0,my=0;Vec3 mc{};
  for(const auto &o:obs){
    if(o.id>=seen.size()||seen[o.id]||!finite(o.camera_m)||o.camera_m.z<=0||norm(o.camera_m)>20)return {};
    seen[o.id]=true;
    auto it=std::find_if(p.markers.begin(),p.markers.end(),[&](const auto &m){return m.id==o.id;});
    if(it==p.markers.end())return {};
    const double x=it->x_mm/1000,y=it->y_mm/1000;
    matches.push_back({x,y,o.camera_m});mx+=x;my+=y;mc=plus(mc,o.camera_m);
  }
  const auto n=double(matches.size());mx/=n;my/=n;mc=mc*(1/n);
  double xx=0,xy=0,yy=0;Vec3 a{},b{};
  for(const auto &m:matches){
    const double x=m.x-mx,y=m.y-my;const auto c=m.camera-mc;
    xx+=x*x;xy+=x*y;yy+=y*y;a=plus(a,c*x);b=plus(b,c*y);
  }
  // Reject nearly collinear or very tightly spaced known markers. Small
  // eigenvalue is calculated via determinant / large eigenvalue for stability.
  const double hi=(xx+yy+std::hypot(xx-yy,2*xy))/2;
  const double lo=hi>0?(xx*yy-xy*xy)/hi:0;
  if(lo/n<.000025||lo<hi*.001)return {};
  // Orthogonal Procrustes for a 3x2 cross-covariance: R=A(A^T A)^(-1/2).
  // Closed-form positive 2x2 square root avoids a heavyweight SVD dependency.
  const double g00=dot(a,a),g01=dot(a,b),g11=dot(b,b);
  const double det=g00*g11-g01*g01;
  if(!(det>0))return {};
  const double s=std::sqrt(det),t=std::sqrt(g00+g11+2*s);
  const double d=(g00+s)*(g11+s)-g01*g01;
  if(!(d>0)||!std::isfinite(d))return {};
  auto x= (a*(g11+s)-b*g01)*(t/d);
  auto y= (b*(g00+s)-a*g01)*(t/d);
  if(!finite(x)||!finite(y)||norm(x)<.99||norm(y)<.99)return {};
  x=x*(1/norm(x));y=y-x*dot(x,y);y=y*(1/norm(y));
  const auto origin=mc-x*mx-y*my;
  if(!finite(origin)||dot(origin*-1,cross(x,y))<=0)return {};
  double sum=0,worst=0;
  for(const auto &m:matches){
    const double e=1000*norm(m.camera-plus(plus(origin,x*m.x),y*m.y));
    if(!std::isfinite(e))return {};
    sum+=e*e;worst=std::max(worst,e);
  }
  const double rms=std::sqrt(sum/n);
  // Conservative fail-closed gate: no guessing which inconsistent marker is
  // wrong. Actual tolerances must be measured for the camera and fixture.
  if(worst>p.fixture.baseline_tolerance_mm||rms>p.fixture.baseline_tolerance_mm*.75)return {};
  AnchorTriplet gauge{origin,plus(origin,x*(p.fixture.baseline_x_mm/1000)),plus(origin,y*(p.fixture.baseline_y_mm/1000))};
  auto adjusted=boardAnchors(p,gauge);
  if(!adjusted)return {};
  return MarkerPose{*adjusted,rms,worst};
}
// Distinct viewpoints are based on direction from ROI center to camera;
// zooming in/out along the same ray cannot manufacture coverage evidence.
class ViewDirections {
  std::vector<Vec3> directions_;
public:
  unsigned assign(Vec3 direction){
    const auto len=norm(direction);
    if(!finite(direction)||!std::isfinite(len)||len<=0)throw std::invalid_argument("Invalid viewing direction");
    direction=direction*(1/len);
    double best=-2;unsigned nearest=0;
    for(unsigned i=0;i<directions_.size();++i){
      const double similarity=dot(direction,directions_[i]);
      if(similarity>best){best=similarity;nearest=i;}
    }
    constexpr double cos20=.9396926207859084;
    if(!directions_.empty()&&(best>=cos20||directions_.size()>=64))return nearest;
    directions_.push_back(direction);return unsigned(directions_.size()-1);
  }
};
enum class TrackingState { acquired,tracking,lost,reacquired,unavailable };
inline const char *trackingName(TrackingState state){
  switch(state){
    case TrackingState::acquired:return "acquired";
    case TrackingState::tracking:return "tracking";
    case TrackingState::lost:return "lost";
    case TrackingState::reacquired:return "reacquired";
    default:return "unavailable";
  }
}
struct TrackingResult { TrackingState state;std::optional<MarkerPose> pose;unsigned view_id=0; };
class PoseTracker {
  FixtureProfile profile_;ViewDirections views_;bool seen_=false,tracking_=false;
public:
  explicit PoseTracker(FixtureProfile p):profile_(std::move(p)){
    if(!valid(profile_)||profile_.markers.size()<3)throw std::invalid_argument("Tracking requires a measured marker layout");
  }
  TrackingResult update(const std::vector<MarkerObservation> &obs){
    auto fit=fitMarkerPose(profile_,obs);
    if(!fit){tracking_=false;return {seen_?TrackingState::lost:TrackingState::unavailable,{}};}
    auto pose=estimatePose(profile_.fixture,fit->anchors);
    if(!pose){tracking_=false;return {seen_?TrackingState::lost:TrackingState::unavailable,{}};}
    const auto camera=pose->toFixtureMm({});
    const Vec3 direction{camera.x-profile_.fixture.width_mm/2,camera.y-profile_.fixture.height_mm/2,camera.z};
    if(direction.z<=0){tracking_=false;return {seen_?TrackingState::lost:TrackingState::unavailable,{}};}
    const auto id=views_.assign(direction);
    const auto state=tracking_?TrackingState::tracking:seen_?TrackingState::reacquired:TrackingState::acquired;
    seen_=tracking_=true;return {state,fit,id};
  }
};
} // namespace component_finder::scan
