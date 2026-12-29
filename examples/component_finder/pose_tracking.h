#pragma once
// Geometry-only tracking from identified 3-D fiducial centers. A future
// image detector supplies synchronized depth-camera coordinates (meters).
// No image detection, visual odometry, or prediction is performed here.
#include "fixture_profile.h"

namespace component_finder::scan {
struct MarkerObservation { unsigned id; Vec3 camera_m; };
struct MarkerPose {
  AnchorTriplet anchors;
  double rms_mm,max_error_mm;
  size_t used_markers=0;
  std::optional<unsigned> excluded_marker;
  std::optional<double> excluded_error_mm;
};
inline Vec3 plus(Vec3 a,Vec3 b){return a-b*-1;}
inline bool validMarkerObservations(const FixtureProfile &p,const std::vector<MarkerObservation> &obs){
  if(!valid(p)||obs.size()<3||obs.size()>p.markers.size())return false;
  std::array<bool,1000> seen{};
  for(const auto &o:obs){
    if(o.id>=seen.size()||seen[o.id]||!finite(o.camera_m)||o.camera_m.z<=0||norm(o.camera_m)>20)return false;
    seen[o.id]=true;
    if(std::none_of(p.markers.begin(),p.markers.end(),[&](const auto &m){return m.id==o.id;}))return false;
  }
  return true;
}
inline std::optional<MarkerPose> fitMarkerPose(const FixtureProfile &p,const std::vector<MarkerObservation> &obs){
  if(!validMarkerObservations(p,obs))return {};
  struct Match { double x,y;Vec3 camera; };
  std::vector<Match> matches;matches.reserve(obs.size());
  double mx=0,my=0;Vec3 mc{};
  for(const auto &o:obs){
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
  // Strict all-observation gate. Actual tolerances must be measured for
  // the camera and fixture.
  if(worst>p.fixture.baseline_tolerance_mm||rms>p.fixture.baseline_tolerance_mm*.75)return {};
  AnchorTriplet gauge{origin,plus(origin,x*(p.fixture.baseline_x_mm/1000)),plus(origin,y*(p.fixture.baseline_y_mm/1000))};
  auto adjusted=boardAnchors(p,gauge);
  if(!adjusted)return {};
  return MarkerPose{*adjusted,rms,worst,obs.size(),{}, {}};
}
// Bounded single-outlier recovery, only after the ordinary rigid fit
// fails. Malformed identities/coordinates are NEVER repaired by exclusion.
// Require at least four spatially spanning inliers, tighter residuals and
// exactly one strongly separated rejected observation. No prior pose,
// coordinate rescaling, arbitrary RANSAC sampling, or multiple removals.
inline std::optional<MarkerPose> fitMarkerPoseRobust(const FixtureProfile &p,
    const std::vector<MarkerObservation> &obs){
  if(auto full=fitMarkerPose(p,obs))return full;
  if(obs.size()<5||!validMarkerObservations(p,obs))return {};
  const double tolerance=p.fixture.baseline_tolerance_mm;
  std::optional<MarkerPose> accepted;
  std::vector<MarkerObservation> inliers;inliers.reserve(obs.size()-1);
  for(size_t excluded=0;excluded<obs.size();++excluded){
    inliers.clear();
    for(size_t i=0;i<obs.size();++i)if(i!=excluded)inliers.push_back(obs[i]);
    auto candidate=fitMarkerPose(p,inliers);
    if(!candidate||candidate->rms_mm>tolerance*.5||candidate->max_error_mm>tolerance*.75)continue;
    const auto pose=estimatePose(p.fixture,candidate->anchors);
    if(!pose)continue;
    const auto &o=obs[excluded];
    const auto marker=std::find_if(p.markers.begin(),p.markers.end(),[&](const auto &m){return m.id==o.id;});
    // Fitted anchors are board-relative; map the omitted known gauge
    // center through the inverse ROI/board-plane offset before scoring.
    const Vec3 expected{marker->x_mm-p.roi_x_mm,marker->y_mm-p.roi_y_mm,-p.board_plane_offset_mm};
    const double error=norm(pose->toFixtureMm(o.camera_m)-expected);
    if(!std::isfinite(error)||error<2*tolerance||error<3*candidate->max_error_mm)continue;
    if(accepted)return {}; // more than one plausible exclusion: ambiguous
    candidate->excluded_marker=o.id;candidate->excluded_error_mm=error;
    accepted=candidate;
  }
  return accepted;
}
// Appended CSV fields, retaining existing column positions. Rejected
// frames have three blank fields; an all-marker fit leaves exclusion blank.
inline void writeMarkerPoseAudit(std::ostream &out,const std::optional<MarkerPose> &pose){
  out<<',';
  if(pose)out<<pose->used_markers;
  out<<',';
  if(pose&&pose->excluded_marker)out<<*pose->excluded_marker;
  out<<',';
  if(pose&&pose->excluded_error_mm)out<<*pose->excluded_error_mm;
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
    auto fit=fitMarkerPoseRobust(profile_,obs);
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
