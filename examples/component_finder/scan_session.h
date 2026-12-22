#pragma once
// ComponentFinder scan core, deliberately independent of capture/UI/CAD libraries.
// Contract: camera observations in meters; fixture-local outputs in millimeters.
// It provides registered, measured sample accumulation and 2-D coverage, NOT
// a watertight model, automatic camera pose estimation, or TSDF reconstruction.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace component_finder::scan {
struct Vec3 { double x=0,y=0,z=0; };
inline Vec3 operator-(Vec3 a,Vec3 b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
inline Vec3 operator*(Vec3 a,double s){return {a.x*s,a.y*s,a.z*s};}
inline double dot(Vec3 a,Vec3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline Vec3 cross(Vec3 a,Vec3 b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
inline double norm(Vec3 a){return std::hypot(a.x,a.y,a.z);}
inline bool finite(Vec3 a){return std::isfinite(a.x)&&std::isfinite(a.y)&&std::isfinite(a.z);}
struct Sample { Vec3 position; std::array<uint8_t,3> rgb{}; };
struct Fixture {
  // Rectangular ROI with origin on the measured PCB surface (not the mat).
  // Baselines may be outside the ROI, but their markers must lie in its plane.
  double width_mm=0,height_mm=0,cell_mm=5;
  double baseline_x_mm=0,baseline_y_mm=0,baseline_tolerance_mm=5;
  double below_mm=5,above_mm=100,voxel_mm=3;
  unsigned min_views=2; double coverage_target=.95;
};
constexpr size_t max_cells=500000,max_voxels=1000000,max_frame_points=1000000;
inline bool valid(const Fixture &f){
  const auto range=[](double x,double lo,double hi){return std::isfinite(x)&&x>=lo&&x<=hi;};
  return range(f.width_mm,1,5000)&&range(f.height_mm,1,5000)&&range(f.cell_mm,.5,100)&&
    range(f.baseline_x_mm,5,5000)&&range(f.baseline_y_mm,5,5000)&&range(f.baseline_tolerance_mm,.1,50)&&
    f.baseline_tolerance_mm<=.1*std::min(f.baseline_x_mm,f.baseline_y_mm)&&
    range(f.below_mm,0,50)&&range(f.above_mm,1,500)&&range(f.voxel_mm,.5,100)&&
    f.min_views>=1&&f.min_views<=64&&range(f.coverage_target,.01,1)&&
    std::ceil(f.width_mm/f.cell_mm)*std::ceil(f.height_mm/f.cell_mm)<=max_cells;
}
struct AnchorTriplet { Vec3 origin,x_marker,y_marker; }; // camera meters
struct Pose {
  Vec3 origin_m, x_axis,y_axis,z_axis;
  Vec3 toFixtureMm(Vec3 camera_m) const {
    const auto d=camera_m-origin_m;
    return {1000*dot(d,x_axis),1000*dot(d,y_axis),1000*dot(d,z_axis)};
  }
};
// Compute a rigid basis from three measured fiducials; do not scale the depth
// data to force agreement with the gauge. A failed baseline indicates bad
// calibration, wrong correspondence, or excessive sensor uncertainty.
inline std::optional<Pose> estimatePose(const Fixture &f,const AnchorTriplet &a){
  if(!valid(f)||!finite(a.origin)||!finite(a.x_marker)||!finite(a.y_marker)||
     a.origin.z<=0||a.x_marker.z<=0||a.y_marker.z<=0)return {};
  auto x=a.x_marker-a.origin,y=a.y_marker-a.origin;
  const auto lx=norm(x),ly=norm(y);
  if(!std::isfinite(lx)||!std::isfinite(ly)||lx<=0||ly<=0||
     std::abs(1000*lx-f.baseline_x_mm)>f.baseline_tolerance_mm||
     std::abs(1000*ly-f.baseline_y_mm)>f.baseline_tolerance_mm)return {};
  x=x*(1/lx);y=y*(1/ly);
  // Reject significantly non-orthogonal anchors before Gram-Schmidt.
  if(std::abs(dot(x,y))>.05)return {};
  y=y-x*dot(x,y);y=y*(1/norm(y));const auto z=cross(x,y);
  // The positive height axis must point toward the observing camera. This
  // catches reversed fiducial ordering instead of silently mirroring the board.
  if(dot(a.origin*-1,z)<=0)return {};
  return Pose{a.origin,x,y,z};
}
struct Cell {
  uint64_t view_mask=0,samples=0;
  double min_height=std::numeric_limits<double>::infinity();
  double max_height=-std::numeric_limits<double>::infinity();
  unsigned views() const {
    unsigned n=0;for(auto mask=view_mask;mask;mask&=mask-1)++n;return n;
  }
};
struct Coverage {
  size_t cells=0,observed_cells=0,reviewed_cells=0;
  double observedFraction()const{return cells?double(observed_cells)/cells:0;}
  double reviewedFraction()const{return cells?double(reviewed_cells)/cells:0;}
  bool target_met=false;
};
using VoxelKey=std::tuple<int,int,int>;
class Session {
  Fixture fixture_;size_t cols_,rows_;
  std::vector<Cell> cells_;
  // One real observation per voxel; never interpolate holes. This is a bounded
  // registered preview cloud, not volumetric fusion or an uncertainty estimate.
  std::map<VoxelKey,Sample> cloud_;
  size_t voxel_limit_,observed_cells_=0,reviewed_cells_=0;
  uint64_t accepted_frames_=0,accepted_samples_=0,processed_samples_=0;
  bool cloud_limited_=false;
public:
  explicit Session(Fixture f,size_t voxel_limit=max_voxels):fixture_(f),cols_(0),rows_(0),voxel_limit_(voxel_limit) {
    if(!voxel_limit||voxel_limit>max_voxels)throw std::invalid_argument("Invalid voxel budget");
    if(!valid(f))throw std::invalid_argument("Invalid fixture profile");
    cols_=size_t(std::ceil(f.width_mm/f.cell_mm));rows_=size_t(std::ceil(f.height_mm/f.cell_mm));
    cells_.resize(cols_*rows_);
  }
  const Fixture &fixture()const{return fixture_;}
  size_t cols()const{return cols_;}size_t rows()const{return rows_;}
  const std::vector<Cell>& cells()const{return cells_;}
  const std::map<VoxelKey,Sample>& cloud()const{return cloud_;}
  uint64_t acceptedFrames()const{return accepted_frames_;}
  bool cloudLimited()const{return cloud_limited_;}
  size_t voxelLimit()const{return voxel_limit_;}
  uint64_t processedSamples()const{return processed_samples_;}
  uint64_t acceptedSamples()const{return accepted_samples_;}
  // view_id designates a distinct viewpoint chosen by the operator; repeated
  // frames with the same ID do not inflate multi-view coverage. Pose estimation
  // and automatic viewpoint clustering can replace this input later.
  size_t addFrame(const std::vector<Sample> &points,const AnchorTriplet &anchors,unsigned view_id) {
    if(view_id>=64||points.size()>max_frame_points)throw std::invalid_argument("Invalid frame or view ID");
    auto pose=estimatePose(fixture_,anchors);
    if(!pose)throw std::invalid_argument("Fixture pose rejected: check anchor baselines/order");
    size_t accepted=0;
    processed_samples_+=points.size();
    for(const auto &point:points){
      if(!finite(point.position)||point.position.z<=0)continue;
      const auto p=pose->toFixtureMm(point.position);
      if(!finite(p)||p.x<0||p.y<0||p.x>=fixture_.width_mm||p.y>=fixture_.height_mm||
        p.z< -fixture_.below_mm||p.z>fixture_.above_mm)continue;
      const auto ix=size_t(p.x/fixture_.cell_mm),iy=size_t(p.y/fixture_.cell_mm);
      if(ix>=cols_||iy>=rows_)continue; // guard floating-point boundary rounding
      auto &c=cells_[iy*cols_+ix];
      if(!c.samples)++observed_cells_;
      const auto bit=uint64_t(1)<<view_id;
      // Update coverage counters only on a new view. Querying coverage is now
      // constant-time, independent of the number of cells or viewport refresh.
      if(!(c.view_mask&bit)){
        c.view_mask|=bit;
        if(c.views()==fixture_.min_views)++reviewed_cells_;
      }
      ++c.samples;
      c.min_height=std::min(c.min_height,p.z);c.max_height=std::max(c.max_height,p.z);
      const auto v=fixture_.voxel_mm;
      const VoxelKey key{int(std::floor(p.x/v)),int(std::floor(p.y/v)),int(std::floor(p.z/v))};
      if(cloud_.size()<voxel_limit_)cloud_.try_emplace(key,Sample{p,point.rgb});
      // Re-observing an existing retained voxel at capacity loses no new
      // geometry. Only a previously unseen voxel marks the cloud truncated.
      else if(cloud_.find(key)==cloud_.end())cloud_limited_=true;
      ++accepted;
    }
    if(accepted)++accepted_frames_;
    accepted_samples_+=accepted;
    return accepted;
  }
  Coverage coverage()const{
    Coverage c;c.cells=cells_.size();
    c.observed_cells=observed_cells_;c.reviewed_cells=reviewed_cells_;
    // This is only planar coverage of the configured rectangular ROI. It never
    // establishes completeness of sidewalls, occluded regions, or BOM identity.
    c.target_met=c.reviewedFraction()>=fixture_.coverage_target&&!cloud_limited_;
    return c;
  }
};
} // namespace component_finder::scan
