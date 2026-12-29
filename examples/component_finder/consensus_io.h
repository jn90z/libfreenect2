#pragma once
#include "surface_consensus.h"
#include "scan_io.h"

namespace component_finder::scan {
inline bool writeConsensusCsv(std::ostream &out,const SurfaceConsensus &model){
  out.imbue(std::locale::classic());out<<std::setprecision(10);
  out<<"voxel_x,voxel_y,voxel_z,x_mm,y_mm,z_mm,view_count,sample_count,between_view_rms_mm,max_centroid_deviation_mm,within_view_rms_mm,status,max_local_view_separation_deg\n";
  model.visit([&](const ConsensusVoxel &v){
    const auto &[x,y,z]=v.key;
    out<<x<<','<<y<<','<<z<<','<<v.mean_mm.x<<','<<v.mean_mm.y<<','<<v.mean_mm.z<<','<<v.views<<','<<v.samples
       <<','<<v.between_rms_mm<<','<<v.max_centroid_deviation_mm<<','<<v.within_rms_mm<<','
       <<(v.supported?"supported":v.views<model.config().min_views?"insufficient_views":"view_disagreement")<<',';
    if(v.max_view_separation_deg)out<<*v.max_view_separation_deg;
    out<<'\n';
  });return bool(out);
}
inline bool writeConsensusPly(std::ostream &out,const SurfaceConsensus &model){
  const auto counts=model.counts();
  out.imbue(std::locale::classic());
  out<<"ply\nformat binary_little_endian 1.0\ncomment units meters; ComponentFinder derived equal-view consensus; supported voxels only\n"
     <<"element vertex "<<counts.supported<<"\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
  model.visit([&](const ConsensusVoxel &v){
    if(!v.supported)return;
    writeFloat(out,float(v.mean_mm.x/1000));writeFloat(out,float(v.mean_mm.y/1000));writeFloat(out,float(v.mean_mm.z/1000));
    out.write(reinterpret_cast<const char*>(v.rgb.data()),3);
  });return bool(out);
}
} // namespace component_finder::scan
