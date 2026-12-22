#pragma once
// Compare derived TSDF geometry with the independent all-frame consensus.
// Labels mean local proximity/support, NOT calibrated confidence or identity.
#include "surface_consensus.h"
#include "fusion_input.h"
#include "scan_io.h"

namespace component_finder::scan {
enum class MeshSupport : unsigned { supported=0, insufficient=1, unknown=2, disagreement=3 };
inline const char *meshSupportName(MeshSupport s){
  switch(s){
    case MeshSupport::supported:return "near_multiview_consensus";
    case MeshSupport::insufficient:return "insufficient_views";
    case MeshSupport::unknown:return "no_nearby_evidence";
    case MeshSupport::disagreement:return "view_disagreement";
  }
  throw std::logic_error("Invalid mesh support");
}
inline std::array<uint8_t,3> meshSupportColor(MeshSupport s){
  switch(s){
    case MeshSupport::supported:return {40,180,92};
    case MeshSupport::insufficient:return {240,175,45};
    case MeshSupport::unknown:return {140,145,150};
    case MeshSupport::disagreement:return {220,50,47};
  }
  throw std::logic_error("Invalid mesh support");
}
struct MeshMatch {MeshSupport status=MeshSupport::unknown;std::optional<double> distance_mm;unsigned views=0;};
// Dense fixture-sized lookup of compact consensus records. The same explicit
// 8M-voxel limit as the uniform TSDF grid bounds the index (32 MB of slots).
// A one-voxel radius searches at most 27 neighboring cells per query.
class MeshEvidenceIndex {
  struct Record {Vec3 mm;MeshSupport status;unsigned views;};
  Fixture fixture_;
  double voxel_;
  int nx_,ny_,nz_,zmin_;
  std::vector<uint32_t> slots_; // 0 = absent; other values are 1-based record indices
  std::vector<Record> records_;
  size_t offset(int x,int y,int z)const{
    return (size_t(z-zmin_)*size_t(ny_)+size_t(y))*size_t(nx_)+size_t(x);
  }
  bool inGrid(int x,int y,int z)const{
    return x>=0&&x<nx_&&y>=0&&y<ny_&&z>=zmin_&&z<zmin_+nz_;
  }
public:
  MeshEvidenceIndex(const Fixture &fixture,const SurfaceConsensus &model)
    :fixture_(fixture),voxel_(model.config().voxel_mm),nx_(0),ny_(0),nz_(0),zmin_(0){
    // The audit is rectangular even when TSDF tiles are cubic.
    if(!valid(fixture_)||!valid(model.config()))throw std::invalid_argument("Invalid mesh evidence grid");
    nx_=int(std::floor(fixture_.width_mm/voxel_))+1;
    ny_=int(std::floor(fixture_.height_mm/voxel_))+1;
    zmin_=int(std::floor(-fixture_.below_mm/voxel_));
    nz_=int(std::floor(fixture_.above_mm/voxel_))-zmin_+1;
    const auto n=uint64_t(nx_)*uint64_t(ny_)*uint64_t(nz_);
    if(n>max_fusion_voxels)throw std::runtime_error("Mesh evidence grid exceeds voxel limit");
    slots_.resize(n);
    model.visit([&](const ConsensusVoxel &v){
      const auto [x,y,z]=v.key;
      if(!inGrid(x,y,z)||records_.size()>=max_consensus_pairs)
        throw std::runtime_error("Invalid mesh evidence voxel or count");
      auto &slot=slots_[offset(x,y,z)];
      if(slot)throw std::logic_error("Duplicate consensus voxel");
      const auto s=v.supported?MeshSupport::supported:
        v.views<model.config().min_views?MeshSupport::insufficient:MeshSupport::disagreement;
      records_.push_back({v.mean_mm,s,v.views});slot=uint32_t(records_.size());
    });
  }
  double radiusMm()const{return voxel_;}
  MeshMatch nearest(Vec3 p)const{
    MeshMatch result;
    if(!insideFusionRoi(fixture_,p))return result;
    const int x=int(std::floor(p.x/voxel_)),y=int(std::floor(p.y/voxel_)),z=int(std::floor(p.z/voxel_));
    double best=voxel_*voxel_;
    for(int dz=-1;dz<=1;++dz)for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
      if(!inGrid(x+dx,y+dy,z+dz))continue;
      const auto slot=slots_[offset(x+dx,y+dy,z+dz)];
      if(!slot)continue;
      const auto &r=records_[slot-1];
      const auto d=p-r.mm;const double d2=dot(d,d);
      // Closest evidence wins, not closest *supported* evidence. A tie
      // prefers the more conservative label instead of hiding disagreement.
      if(d2<best||(d2==best&&(!result.distance_mm||unsigned(r.status)>unsigned(result.status)))){
        best=d2;result={r.status,std::sqrt(d2),r.views};
      }
    }
    return result;
  }
};
constexpr size_t max_mesh_audit_triangles=2000000;
struct TriangleEvidence {
  Vec3 center_mm;
  double area_mm2=0;
  MeshSupport status=MeshSupport::supported;
  std::array<unsigned,4> sample_counts{};
  std::optional<double> max_matched_distance_mm;
  unsigned min_matched_views=0;
};
inline TriangleEvidence assessTriangle(const MeshEvidenceIndex &index,Vec3 a,Vec3 b,Vec3 c){
  if(!finite(a)||!finite(b)||!finite(c))throw std::invalid_argument("Nonfinite mesh vertex");
  TriangleEvidence r;
  r.center_mm=sumVec(sumVec(a,b),c)*(1.0/3);
  r.area_mm2=norm(cross(b-a,c-a))*.5;
  if(!std::isfinite(r.area_mm2))throw std::invalid_argument("Invalid mesh triangle area");
  const std::array<Vec3,7> points{a,b,c,sumVec(a,b)*.5,sumVec(b,c)*.5,sumVec(c,a)*.5,r.center_mm};
  for(const auto &p:points){
    const auto m=index.nearest(p);
    ++r.sample_counts[unsigned(m.status)];
    if(unsigned(m.status)>unsigned(r.status))r.status=m.status;
    if(m.distance_mm){
      if(!r.max_matched_distance_mm||*m.distance_mm>*r.max_matched_distance_mm)r.max_matched_distance_mm=m.distance_mm;
      if(!r.min_matched_views||m.views<r.min_matched_views)r.min_matched_views=m.views;
    }
  }
  // A degenerate face is not a supported geometric surface.
  if(r.area_mm2==0&&r.status==MeshSupport::supported)r.status=MeshSupport::unknown;
  return r;
}
struct MeshEvidenceTotals {
  std::array<size_t,4> faces{};
  std::array<double,4> area_mm2{};
};
// Stream one CSV row and one colored centroid per face; no duplicate mesh
// in RAM. Triangle indices refer to the extracted, unmodified mesh.
template<class TriangleAt,class FaceVisit>
MeshEvidenceTotals writeMeshEvidence(std::ostream &csv,std::ostream &ply,
    const MeshEvidenceIndex &index,size_t count,TriangleAt triangleAt,FaceVisit visit){
  if(!count||count>max_mesh_audit_triangles)throw std::invalid_argument("Mesh audit triangle budget exceeded");
  csv.imbue(std::locale::classic());csv<<std::setprecision(10);
  csv<<"triangle_index,center_x_mm,center_y_mm,center_z_mm,area_mm2,supported_samples,insufficient_samples,unknown_samples,disagreement_samples,max_matched_distance_mm,min_matched_views,status\n";
  ply.imbue(std::locale::classic());
  ply<<"ply\nformat binary_little_endian 1.0\ncomment units meters; triangle centroids colored by local evidence, not verified surfaces\n"
     <<"element vertex "<<count<<"\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
  MeshEvidenceTotals totals;
  for(size_t i=0;i<count;++i){
    const auto t=triangleAt(i);
    const auto r=assessTriangle(index,t[0],t[1],t[2]);
    visit(r);
    const auto s=unsigned(r.status);
    ++totals.faces[s];totals.area_mm2[s]+=r.area_mm2;
    csv<<i<<','<<r.center_mm.x<<','<<r.center_mm.y<<','<<r.center_mm.z<<','<<r.area_mm2;
    for(auto n:r.sample_counts)csv<<','<<n;
    csv<<',';if(r.max_matched_distance_mm)csv<<*r.max_matched_distance_mm;
    csv<<',';if(r.min_matched_views)csv<<r.min_matched_views;
    csv<<','<<meshSupportName(r.status)<<'\n';
    writeFloat(ply,float(r.center_mm.x/1000));writeFloat(ply,float(r.center_mm.y/1000));writeFloat(ply,float(r.center_mm.z/1000));
    const auto rgb=meshSupportColor(r.status);
    ply.write(reinterpret_cast<const char*>(rgb.data()),3);
    if(!csv||!ply)throw std::runtime_error("Cannot write mesh evidence");
  }
  return totals;
}
template<class TriangleAt>
MeshEvidenceTotals writeMeshEvidence(std::ostream &csv,std::ostream &ply,
    const MeshEvidenceIndex &index,size_t count,TriangleAt triangleAt){
  return writeMeshEvidence(csv,ply,index,count,triangleAt,[](const TriangleEvidence &){});
}
} // namespace component_finder::scan
