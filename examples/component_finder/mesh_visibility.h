#pragma once
// Post-capture diagnostic against archived optical-axis depth, independent
// of the TSDF volume. A projected centroid is not full-face visibility or
// proof of free space. Never mutate the mesh or clear a readiness gate.
#include "mesh_evidence.h"

namespace component_finder::scan {
constexpr size_t max_visibility_tests=20000000;
constexpr double visibility_front_cos=.5; // provisional 60 degree incidence
enum class VisibilityKind : unsigned {
  front=0,grazing,backface,occluded,depth_conflict,missing_depth,depth_edge,outside,degenerate,count
};
constexpr size_t visibility_kinds=unsigned(VisibilityKind::count);
struct VisibilityObservation {
  VisibilityKind kind=VisibilityKind::outside;
  double front_cos=-1; // defined only for front/grazing depth matches
};
inline Vec3 meshCentroid(const std::array<Vec3,3> &p){
  return sumVec(sumVec(p[0],p[1]),p[2])*(1.0/3);
}
// Inputs in fixture mm and raw registered optical-axis depth mm. Use the
// same corrected integer pixel convention as the TSDF input adapter.
// Caller validates calibration, frame and pose once per archived frame.
inline VisibilityObservation observeMeshCentroid(const std::array<Vec3,3> &triangle,
    const CameraProfile &camera,const RegisteredFrame &frame,const Pose &pose,
    Vec3 eye_mm,double tolerance_mm){
  for(auto p:triangle)if(!finite(p))throw std::invalid_argument("Nonfinite visibility triangle");
  const Vec3 normal=cross(triangle[1]-triangle[0],triangle[2]-triangle[0]);
  const double normal_length=norm(normal);
  if(normal_length<=1e-12)return {VisibilityKind::degenerate};
  const Vec3 p=meshCentroid(triangle);
  const Vec3 q{pose.origin_m.x*1000+pose.x_axis.x*p.x+pose.y_axis.x*p.y+pose.z_axis.x*p.z,
    pose.origin_m.y*1000+pose.x_axis.y*p.x+pose.y_axis.y*p.y+pose.z_axis.y*p.z,
    pose.origin_m.z*1000+pose.x_axis.z*p.x+pose.y_axis.z*p.y+pose.z_axis.z*p.z};
  if(!finite(q)||q.z<=1||q.z>20000)return {VisibilityKind::outside};
  const double u=camera.fx*q.x/q.z+camera.cx-camera.pixel_center;
  const double v=camera.fy*q.y/q.z+camera.cy-camera.pixel_center;
  // Full 3x3 neighborhood required; avoid converting unbounded projections.
  if(!std::isfinite(u)||!std::isfinite(v)||u<.5||v<.5||
     u>=double(live_width)-1.5||v>=double(live_height)-1.5)return {VisibilityKind::outside};
  const int x=int(std::lround(u)),y=int(std::lround(v));
  std::array<double,9> depths{};size_t n=0;
  for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
    const double z=frame.depth_mm[size_t(y+dy)*live_width+size_t(x+dx)];
    if(std::isfinite(z)&&z>1&&z<=20000)depths[n++]=z;
  }
  if(n<5)return {VisibilityKind::missing_depth};
  std::sort(depths.begin(),depths.begin()+n);
  if(depths[n-1]-depths[0]>2*tolerance_mm)return {VisibilityKind::depth_edge};
  const double measured=(depths[(n-1)/2]+depths[n/2])*.5;
  // A nearer real surface can hide the candidate; a farther return
  // contradicts its location along this ray, but neither verifies identity.
  if(measured<q.z-tolerance_mm)return {VisibilityKind::occluded};
  if(measured>q.z+tolerance_mm)return {VisibilityKind::depth_conflict};
  const auto ray=eye_mm-p;
  const double ray_length=norm(ray);
  if(ray_length<=1e-9)return {VisibilityKind::degenerate};
  const double cosine=std::clamp(dot(normal,ray)/(normal_length*ray_length),-1.0,1.0);
  if(cosine<=0)return {VisibilityKind::backface};
  return {cosine>=visibility_front_cos?VisibilityKind::front:VisibilityKind::grazing,cosine};
}
struct FaceVisibility {
  std::array<uint16_t,visibility_kinds> counts{}; // <=256 selected frames
  float best_front_cos=-1;
  void add(VisibilityObservation o){
    ++counts[unsigned(o.kind)];
    if(o.front_cos>=0)best_front_cos=std::max(best_front_cos,float(o.front_cos));
  }
};
struct MeshVisibilityResult {
  std::vector<FaceVisibility> faces;
  std::vector<size_t> selected_indices; // indices into mesh-selected frame list
  size_t available_frames=0;
  double tolerance_mm=0;
  bool budgetLimited()const{return selected_indices.size()<available_frames;}
};
// Uniformly sample the selected archive-order list when face/frame work
// exceeds budget. Every tested frame scores every face; no triangle prefix
// is preferentially audited. Report omitted frames explicitly.
inline std::vector<size_t> visibilityFrameIndices(size_t faces,size_t frames,size_t budget=max_visibility_tests){
  if(!faces||faces>max_mesh_audit_triangles||!frames||frames>max_fusion_frames||
     !budget||budget>max_visibility_tests||faces>budget)throw std::invalid_argument("Invalid visibility work budget");
  const size_t keep=std::min(frames,budget/faces);
  std::vector<size_t> indices;indices.reserve(keep);
  if(keep==1)indices.push_back((frames-1)/2);
  else for(size_t i=0;i<keep;++i)indices.push_back(i*(frames-1)/(keep-1));
  return indices;
}
template<class FrameAt,class TriangleAt>
MeshVisibilityResult auditMeshVisibility(const Fixture &fixture,const CameraProfile &camera,
    size_t faces,size_t frames,double voxel_mm,FrameAt frameAt,TriangleAt triangleAt,
    size_t budget=max_visibility_tests){
  if(!valid(fixture)||!validLiveCamera(camera)||!std::isfinite(voxel_mm)||voxel_mm<.5||voxel_mm>100)
    throw std::invalid_argument("Invalid visibility calibration");
  MeshVisibilityResult result;result.available_frames=frames;
  result.selected_indices=visibilityFrameIndices(faces,frames,budget);
  result.tolerance_mm=std::max(5.0,voxel_mm); // provisional, not a sensor-error model
  result.faces.resize(faces);
  for(size_t j:result.selected_indices){
    const auto entry=frameAt(j);
    const auto pose=estimatePose(fixture,entry.second);
    if(!pose||!validFrame(entry.first))throw std::invalid_argument("Invalid visibility replay frame/pose");
    const auto eye=pose->toFixtureMm({});
    for(size_t i=0;i<faces;++i)
      result.faces[i].add(observeMeshCentroid(triangleAt(i),camera,entry.first,*pose,eye,result.tolerance_mm));
  }
  return result;
}
struct VisibilityTotals {
  size_t front_faces=0,grazing_only_faces=0,backface_only_faces=0,unmatched_faces=0,conflict_faces=0,occluded_faces=0;
};
inline VisibilityTotals writeMeshVisibility(std::ostream &out,const MeshVisibilityResult &r){
  out.imbue(std::locale::classic());out<<std::setprecision(10);
  out<<"triangle_index,front_matched_frames,grazing_matched_frames,backface_matched_frames,occluded_frames,depth_conflict_frames,missing_depth_frames,depth_edge_frames,outside_frames,degenerate_frames,best_front_incidence_deg\n";
  VisibilityTotals totals;
  for(size_t i=0;i<r.faces.size();++i){
    const auto &f=r.faces[i];const auto &c=f.counts;
    out<<i;for(auto n:c)out<<','<<n;
    out<<',';
    if(f.best_front_cos>=0)out<<std::acos(std::clamp(double(f.best_front_cos),0.0,1.0))*180/3.14159265358979323846;
    out<<'\n';
    if(c[0])++totals.front_faces;
    else if(c[1])++totals.grazing_only_faces;
    else if(c[2])++totals.backface_only_faces;
    else ++totals.unmatched_faces;
    if(c[3])++totals.occluded_faces;
    if(c[4])++totals.conflict_faces;
  }
  return totals;
}
} // namespace component_finder::scan
