#pragma once
// Experimental CPU-only integration via Open3D (MIT):
// https://github.com/isl-org/Open3D, pinned to 0.18.0 in CMake.
// This interpolated mesh is NOT the independent measured-consensus evidence.
#include "seam_geometry.h"
#include <open3d/camera/PinholeCameraIntrinsic.h>
#include <open3d/geometry/RGBDImage.h>
#include <open3d/geometry/TriangleMesh.h>
#include <open3d/io/TriangleMeshIO.h>
#include <open3d/pipelines/integration/UniformTSDFVolume.h>
#include <cstring>
#include <chrono>

namespace component_finder::scan {
class Open3DFusion {
  Fixture fixture_;
  FusionGrid grid_;
  open3d::pipelines::integration::UniformTSDFVolume volume_;
  size_t frames_=0;
  static FusionGrid checkedGrid(FusionGrid g){
    if(g.resolution<1||g.resolution>200||!finite(g.origin_m)||
       !std::isfinite(g.voxel_m)||g.voxel_m<.0005||g.voxel_m>.1||
       !std::isfinite(g.length_m)||std::abs(g.length_m-g.resolution*g.voxel_m)>1e-9||
       !std::isfinite(g.truncation_m)||std::abs(g.truncation_m-3*g.voxel_m)>1e-9||
       g.voxels!=size_t(g.resolution)*size_t(g.resolution)*size_t(g.resolution)||
       g.voxels>max_fusion_voxels)throw std::invalid_argument("Invalid bounded TSDF grid");
    return g;
  }
public:
  Open3DFusion(Fixture f,double voxel_mm):Open3DFusion(f,planFusionGrid(f,voxel_mm)){}
  Open3DFusion(Fixture f,FusionGrid grid):fixture_(f),grid_(checkedGrid(grid)),
    volume_(grid_.length_m,grid_.resolution,grid_.truncation_m,
      open3d::pipelines::integration::TSDFVolumeColorType::RGB8,
      Eigen::Vector3d(grid_.origin_m.x,grid_.origin_m.y,grid_.origin_m.z)){}
  const FusionGrid &grid()const{return grid_;}
  size_t frames()const{return frames_;}
  void add(const CameraProfile &camera,const RegisteredFrame &frame,const AnchorTriplet &anchors){
    auto input=prepareFusionInput(fixture_,camera,frame,anchors);
    if(!input.valid_pixels)return;
    if(frames_>=max_fusion_frames)throw std::runtime_error("Fusion frame budget exhausted; no mesh published");
    open3d::geometry::RGBDImage image;
    image.color_.Prepare(int(live_width),int(live_height),3,1);
    image.depth_.Prepare(int(live_width),int(live_height),1,4);
    std::memcpy(image.color_.data_.data(),input.rgb.data(),input.rgb.size());
    std::memcpy(image.depth_.data_.data(),input.depth_m.data(),input.depth_m.size()*sizeof(float));
    const open3d::camera::PinholeCameraIntrinsic intrinsics(int(live_width),int(live_height),
      input.fx,input.fy,input.cx,input.cy);
    Eigen::Matrix4d extrinsic;
    for(int r=0;r<4;++r)for(int c=0;c<4;++c)extrinsic(r,c)=input.world_to_camera[size_t(r*4+c)];
    volume_.Integrate(image,intrinsics,extrinsic);
    ++frames_;
  }
  std::shared_ptr<open3d::geometry::TriangleMesh> extract(bool allow_empty=false){
    auto mesh=volume_.ExtractTriangleMesh();
    if(!mesh)throw std::runtime_error("No fusion mesh");
    // Remove triangles extending beyond ROI, then orphan vertices. Never
    // close holes or fill occluded regions with guessed component geometry.
    std::vector<bool> remove(mesh->triangles_.size(),false);
    for(size_t i=0;i<remove.size();++i)for(int c=0;c<3;++c){
      const auto &v=mesh->vertices_.at(size_t(mesh->triangles_[i][c]));
      if(!insideFusionRoi(fixture_,{v.x()*1000,v.y()*1000,v.z()*1000}))remove[i]=true;
    }
    mesh->RemoveTrianglesByMask(remove);
    mesh->RemoveUnreferencedVertices();
    if(mesh->triangles_.empty()&&!allow_empty)throw std::runtime_error("No surface triangles within ROI");
    mesh->ComputeVertexNormals();
    return mesh;
  }
};
struct TiledMeshResult {
  std::shared_ptr<open3d::geometry::TriangleMesh> mesh;
  std::vector<size_t> tile_faces,tile_integrations;
  std::vector<double> tile_elapsed_ms;
  std::vector<TileSeam> seams;
  std::vector<SeamComparison> seam_geometry;
  size_t unique_frames=0,total_integrations=0;
  uint64_t voxel_frame_visits=0;
  double elapsed_ms=0;
};
// Replay admitted selected frames in their original order.
// Only one TSDF volume is alive at a time. Crop by triangle centroid
// ownership, not by vertex, to avoid intentionally cutting a seam strip.
// Overlap improves context but this is not a welded/watertight mesh.
template<class FrameAt,class Admission>
TiledMeshResult reconstructTiles(const Fixture &fixture,const CameraProfile &camera,
    const FusionTilePlan &plan,size_t count,FrameAt frameAt,size_t triangle_limit,Admission admits){
  using Clock=std::chrono::steady_clock;
  const auto start=Clock::now();
  const auto admissions=planTileAdmissions(plan,count,admits);
  TiledMeshResult result;
  SeamGeometryAudit seam_geometry(plan);
  result.mesh=std::make_shared<open3d::geometry::TriangleMesh>();
  result.total_integrations=admissions.integrations;
  result.voxel_frame_visits=admissions.voxel_frame_visits;
  for(size_t t=0;t<plan.tiles.size();++t){
    const auto tile_start=Clock::now();
    const auto &tile=plan.tiles[t];
    const auto &indices=admissions.frames[t];
    if(indices.empty()){
      result.tile_integrations.push_back(0);result.tile_faces.push_back(0);
      result.tile_elapsed_ms.push_back(0);continue;
    }
    Open3DFusion fusion(fixture,tile.grid);
    for(size_t i:indices){
      const auto entry=frameAt(i);
      fusion.add(camera,entry.first,entry.second);
    }
    if(fusion.frames()!=indices.size())throw std::runtime_error("Selected frame had no usable fusion pixels");
    result.tile_integrations.push_back(fusion.frames());
    auto local=fusion.extract(plan.tiles.size()>1);
    if(plan.tiles.size()>1){
      seam_geometry.addTile(t,local->triangles_.size(),[&](size_t i){
        std::array<Vec3,3> points;
        for(size_t j=0;j<3;++j){
          const auto &v=local->vertices_.at(size_t(local->triangles_.at(i)[int(j)]));
          points[j]={v.x()*1000,v.y()*1000,v.z()*1000};
        }
        return points;
      });
      std::vector<bool> remove(local->triangles_.size(),false);
      for(size_t i=0;i<remove.size();++i){
        const auto &t=local->triangles_[i];
        const Eigen::Vector3d c=(local->vertices_.at(size_t(t[0]))+
          local->vertices_.at(size_t(t[1]))+local->vertices_.at(size_t(t[2])))*(1000.0/3.0);
        remove[i]=!tile.owns({c.x(),c.y(),c.z()});
      }
      local->RemoveTrianglesByMask(remove);local->RemoveUnreferencedVertices();
    }
    if(local->triangles_.size()>triangle_limit-result.mesh->triangles_.size())
      throw std::runtime_error("Combined mesh triangle budget exceeded");
    result.tile_faces.push_back(local->triangles_.size());
    // Open3D concatenates mesh buffers and reindexes the local triangles.
    // Vertex colors stay RGB; normals are recomputed after assembly.
    *result.mesh+=*local;
    result.tile_elapsed_ms.push_back(std::chrono::duration<double,std::milli>(Clock::now()-tile_start).count());
  }
  if(result.mesh->triangles_.empty())throw std::runtime_error("No surface triangles within ROI");
  result.mesh->ComputeVertexNormals();
  result.unique_frames=count;
  result.seams=auditTileSeams(plan,result.tile_faces,[&](size_t i){
    const auto &t=result.mesh->triangles_.at(i);
    const Eigen::Vector3d c=(result.mesh->vertices_.at(size_t(t[0]))+
      result.mesh->vertices_.at(size_t(t[1]))+result.mesh->vertices_.at(size_t(t[2])))*(1000.0/3.0);
    return Vec3{c.x(),c.y(),c.z()};
  });
  result.seam_geometry=seam_geometry.finish();
  result.elapsed_ms=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
  return result;
}
// Reference full replay for regression comparisons and small callers.
template<class FrameAt>
TiledMeshResult reconstructTiles(const Fixture &fixture,const CameraProfile &camera,
    const FusionTilePlan &plan,size_t count,FrameAt frameAt,size_t triangle_limit){
  return reconstructTiles(fixture,camera,plan,count,frameAt,triangle_limit,
    [](const FusionTile&,size_t){return true;});
}
} // namespace component_finder::scan
