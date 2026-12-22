#pragma once
// Backend-neutral input to metric RGB-D integration. The archive remains
// unchanged. Depth is optical-axis Z in meters, not distance along the ray.
#include "live_scan.h"

namespace component_finder::scan {
struct FusionGrid {
  int resolution=0;
  double voxel_m=0,length_m=0,truncation_m=0;
  Vec3 origin_m;
  size_t voxels=0;
};
constexpr size_t max_fusion_voxels=8000000,max_fusion_frames=256;
inline FusionGrid planFusionGrid(const Fixture &f,double voxel_mm){
  if(!valid(f)||!std::isfinite(voxel_mm)||voxel_mm<.5||voxel_mm>100)
    throw std::invalid_argument("Invalid fusion grid");
  // UniformTSDFVolume is cubic. Reserve one voxel around the ROI so that
  // extraction near its boundary has neighboring samples. No implicit coarsening.
  const double n=std::ceil(std::max({f.width_mm,f.height_mm,f.below_mm+f.above_mm})/voxel_mm)+2;
  if(n*n*n>max_fusion_voxels)
    throw std::invalid_argument("Fusion grid exceeds 8M voxel limit; use a coarser voxel or smaller ROI");
  const auto resolution=int(n);
  return {resolution,voxel_mm/1000,n*voxel_mm/1000,3*voxel_mm/1000,
    {-voxel_mm/1000,-voxel_mm/1000,(-f.below_mm-voxel_mm)/1000},
    size_t(resolution)*size_t(resolution)*size_t(resolution)};
}
inline bool insideFusionRoi(const Fixture &f,Vec3 p){
  return finite(p)&&p.x>=0&&p.y>=0&&p.x<f.width_mm&&p.y<f.height_mm&&
    p.z>=-f.below_mm&&p.z<=f.above_mm;
}
struct FusionInput {
  double fx=0,fy=0,cx=0,cy=0;
  // Row-major rigid transform from fixture meters to camera meters.
  std::array<double,16> world_to_camera{};
  std::vector<float> depth_m;
  std::vector<uint8_t> rgb;
  size_t valid_pixels=0;
};
inline FusionInput prepareFusionInput(const Fixture &fixture,const CameraProfile &camera,
    const RegisteredFrame &frame,const AnchorTriplet &anchors){
  if(!validLiveCamera(camera)||!validFrame(frame))
    throw std::invalid_argument("Invalid fusion frame or calibration");
  const auto pose=estimatePose(fixture,anchors);
  if(!pose)throw std::invalid_argument("Fusion requires a valid current pose");
  const auto &p=*pose;
  FusionInput out;
  // Backends using integer pixel centers need this principal-point correction.
  out.fx=camera.fx;out.fy=camera.fy;
  out.cx=camera.cx-camera.pixel_center;out.cy=camera.cy-camera.pixel_center;
  out.world_to_camera={p.x_axis.x,p.y_axis.x,p.z_axis.x,p.origin_m.x,
                       p.x_axis.y,p.y_axis.y,p.z_axis.y,p.origin_m.y,
                       p.x_axis.z,p.y_axis.z,p.z_axis.z,p.origin_m.z,
                       0,0,0,1};
  out.depth_m.resize(live_pixels);out.rgb.resize(3*live_pixels);
  for(size_t y=0;y<live_height;++y)for(size_t x=0;x<live_width;++x){
    const size_t i=y*live_width+x;
    const double mm=frame.depth_mm[i];
    if(!std::isfinite(mm)||mm<=1||mm>20000)continue;
    const double z=mm/1000;
    const Vec3 point{(double(x)-out.cx)*z/out.fx,(double(y)-out.cy)*z/out.fy,z};
    if(!insideFusionRoi(fixture,p.toFixtureMm(point)))continue;
    out.depth_m[i]=float(z);
    const uint32_t c=frame.rgb[i];
    out.rgb[3*i]=uint8_t(c>>16);out.rgb[3*i+1]=uint8_t(c>>8);out.rgb[3*i+2]=uint8_t(c);
    ++out.valid_pixels;
  }
  return out;
}
} // namespace component_finder::scan
