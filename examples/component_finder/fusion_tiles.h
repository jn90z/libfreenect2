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
