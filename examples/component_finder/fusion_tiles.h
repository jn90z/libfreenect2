#pragma once
// Bounded planar tiling of the existing CPU TSDF backend. Tile cores
// partition fixture XY; a four-voxel halo overlaps the adjacent volumes.
#include "fusion_input.h"

namespace component_finder::scan {
constexpr size_t max_fusion_tiles=64;
constexpr uint64_t max_tiled_voxel_integrations=uint64_t(max_fusion_voxels)*max_fusion_frames;
struct FusionTile {
  double x0_mm=0,y0_mm=0,x1_mm=0,y1_mm=0;
  FusionGrid grid;
  bool owns(Vec3 p)const{
    return finite(p)&&p.x>=x0_mm&&p.x<x1_mm&&p.y>=y0_mm&&p.y<y1_mm;
  }
};
struct FusionTilePlan {
  std::vector<FusionTile> tiles;
  uint64_t total_voxels=0;
  size_t peak_voxels=0;
  void validateWork(size_t frame_count)const{
    if(!frame_count||frame_count>max_fusion_frames||total_voxels>max_tiled_voxel_integrations/frame_count)
      throw std::invalid_argument("Tiled fusion work budget exceeded; use coarser voxels or smaller ROI");
  }
};
// The complete cubic volume (including halo and unused depth/XY extent)
// must be outside one frustum half-space before excluding a frame. Do not
// use observed surface footprints: TSDF also needs free-space evidence
// in front of the measured surface. A two-pixel guard covers rounding;
// an epsilon in the homogeneous plane equations keeps boundary cases.
inline bool tileMayIntersectCamera(const FusionTile &tile,const CameraProfile &camera,const Pose &pose){
  if(!validLiveCamera(camera))throw std::invalid_argument("Invalid tile camera");
  const double cx=camera.cx-camera.pixel_center,cy=camera.cy-camera.pixel_center;
  std::array<double,5> maxima;maxima.fill(-std::numeric_limits<double>::infinity());
  for(unsigned corner=0;corner<8;++corner){
    const Vec3 w{tile.grid.origin_m.x+(corner&1?tile.grid.length_m:0),
      tile.grid.origin_m.y+(corner&2?tile.grid.length_m:0),
      tile.grid.origin_m.z+(corner&4?tile.grid.length_m:0)};
    const Vec3 q{pose.origin_m.x+pose.x_axis.x*w.x+pose.y_axis.x*w.y+pose.z_axis.x*w.z,
      pose.origin_m.y+pose.x_axis.y*w.x+pose.y_axis.y*w.y+pose.z_axis.y*w.z,
      pose.origin_m.z+pose.x_axis.z*w.x+pose.y_axis.z*w.y+pose.z_axis.z*w.z};
    if(!finite(q))throw std::invalid_argument("Nonfinite tile camera transform");
    const std::array<double,5> planes{q.z,camera.fx*q.x+(cx+2)*q.z,
      (double(live_width)+2-cx)*q.z-camera.fx*q.x,
      camera.fy*q.y+(cy+2)*q.z,(double(live_height)+2-cy)*q.z-camera.fy*q.y};
    for(size_t i=0;i<planes.size();++i){
      if(!std::isfinite(planes[i]))throw std::invalid_argument("Nonfinite camera frustum");
      maxima[i]=std::max(maxima[i],planes[i]);
    }
  }
  return std::all_of(maxima.begin(),maxima.end(),[](double n){return n>=-1e-6;});
}
struct TileAdmissions {
  std::vector<std::vector<size_t>> frames;
  uint64_t voxel_frame_visits=0;
  size_t integrations=0;
};
template<class Admission>
TileAdmissions planTileAdmissions(const FusionTilePlan &plan,size_t count,Admission admits){
  if(!count||count>max_fusion_frames||plan.tiles.empty()||plan.tiles.size()>max_fusion_tiles)
    throw std::invalid_argument("Invalid tiled frame/tile count");
  TileAdmissions out;
  std::vector<bool> seen(count,false);
  for(const auto &tile:plan.tiles){
    if(!tile.grid.voxels||tile.grid.voxels>max_fusion_voxels)
      throw std::invalid_argument("Invalid tiled volume budget");
    auto &indices=out.frames.emplace_back();
    for(size_t i=0;i<count;++i)if(admits(tile,i)){
      if(tile.grid.voxels>max_tiled_voxel_integrations-out.voxel_frame_visits)
        throw std::invalid_argument("Tiled fusion work budget exceeded; use coarser voxels or smaller ROI");
      indices.push_back(i);seen[i]=true;
      out.voxel_frame_visits+=tile.grid.voxels;++out.integrations;
    }
  }
  if(std::find(seen.begin(),seen.end(),false)!=seen.end())
    throw std::runtime_error("Selected frame outside every fusion tile");
  return out;
}
// Presence is only a diagnostic, not correspondence, crack or weld
// validation. Each adjacent core pair gets a one-voxel strip on either side.
struct TileSeam {
  size_t first=0,second=0;
  char axis='x';
  double coordinate_mm=0,along_min_mm=0,along_max_mm=0;
  size_t first_faces=0,second_faces=0;
  const char *state()const{return first_faces&&second_faces?"both_present":
    (first_faces||second_faces?"one_sided":"both_empty");}
};
template<class CentroidAt>
std::vector<TileSeam> auditTileSeams(const FusionTilePlan &plan,
    const std::vector<size_t> &faces,CentroidAt centroidAt){
  if(faces.size()!=plan.tiles.size())throw std::invalid_argument("Invalid seam face counts");
  std::vector<size_t> offsets{0};
  for(auto n:faces)offsets.push_back(offsets.back()+n);
  std::vector<TileSeam> seams;
  for(size_t i=0;i<plan.tiles.size();++i)for(size_t j=0;j<plan.tiles.size();++j){
    if(i==j)continue;
    const auto &a=plan.tiles[i],&b=plan.tiles[j];
    TileSeam seam;seam.first=i;seam.second=j;
    if(a.x1_mm==b.x0_mm){
      seam.axis='x';seam.coordinate_mm=a.x1_mm;
      seam.along_min_mm=std::max(a.y0_mm,b.y0_mm);seam.along_max_mm=std::min(a.y1_mm,b.y1_mm);
    }else if(a.y1_mm==b.y0_mm){
      seam.axis='y';seam.coordinate_mm=a.y1_mm;
      seam.along_min_mm=std::max(a.x0_mm,b.x0_mm);seam.along_max_mm=std::min(a.x1_mm,b.x1_mm);
    }else continue;
    if(seam.along_min_mm>=seam.along_max_mm)continue;
    const auto count=[&](size_t tile){
      size_t n=0;
      const double band=plan.tiles[tile].grid.voxel_m*1000+1e-8;
      for(size_t k=offsets[tile];k<offsets[tile+1];++k){
        const Vec3 p=centroidAt(k);
        const double across=seam.axis=='x'?p.x:p.y,along=seam.axis=='x'?p.y:p.x;
        if(finite(p)&&std::abs(across-seam.coordinate_mm)<=band&&
           along>=seam.along_min_mm&&along<seam.along_max_mm)++n;
      }
      return n;
    };
    seam.first_faces=count(i);seam.second_faces=count(j);seams.push_back(seam);
  }
  return seams;
}
inline FusionTilePlan planFusionTiles(const Fixture &f,double voxel_mm){
  if(!valid(f)||!std::isfinite(voxel_mm)||voxel_mm<.5||voxel_mm>100)
    throw std::invalid_argument("Invalid tiled fusion grid");
  FusionTilePlan plan;
  const auto append=[&](FusionTile t){
    if(plan.tiles.size()>=max_fusion_tiles||t.grid.voxels>max_fusion_voxels)
      throw std::invalid_argument("Tiled fusion volume/count budget exceeded");
    plan.total_voxels+=t.grid.voxels;
    plan.peak_voxels=std::max(plan.peak_voxels,t.grid.voxels);
    plan.tiles.push_back(t);
  };
  // Preserve the existing small-board path exactly.
  const double uniform=std::ceil(std::max({f.width_mm,f.height_mm,f.below_mm+f.above_mm})/voxel_mm)+2;
  if(uniform*uniform*uniform<=max_fusion_voxels){
    append({0,0,f.width_mm,f.height_mm,planFusionGrid(f,voxel_mm)});
    return plan;
  }
  constexpr int halo=4,max_core=192; // (192+8)^3 = 8M
  const int nx=int(std::ceil(f.width_mm/voxel_mm)),ny=int(std::ceil(f.height_mm/voxel_mm));
  const int nz=int(std::ceil((f.below_mm+f.above_mm)/voxel_mm));
  if(nz>max_core)throw std::invalid_argument("Tiled fusion height exceeds limit; vertical tiling not supported");
  // Use a core comparable to the narrow board dimension / depth span.
  // This avoids a giant cube for thin, long PCBs.
  const int core=std::clamp(std::max(std::min(nx,ny),nz),16,max_core);
  for(int y=0;y<ny;y+=core)for(int x=0;x<nx;x+=core){
    const int xend=std::min(nx,x+core),yend=std::min(ny,y+core);
    const int n=std::max({xend-x,yend-y,nz})+2*halo;
    const size_t voxels=size_t(n)*size_t(n)*size_t(n);
    append({x*voxel_mm,y*voxel_mm,std::min(f.width_mm,xend*voxel_mm),
      std::min(f.height_mm,yend*voxel_mm),
      {n,voxel_mm/1000,n*voxel_mm/1000,3*voxel_mm/1000,
        {(x-halo)*voxel_mm/1000,(y-halo)*voxel_mm/1000,(-f.below_mm-halo*voxel_mm)/1000},voxels}});
  }
  return plan;
}
} // namespace component_finder::scan
