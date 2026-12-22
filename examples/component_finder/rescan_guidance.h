#pragma once
// Offline rescan hints from measured consensus and mesh-face audit. A planar
// fixture cell is a navigation aid, never proof of board/surface completeness.
#include "fusion_keyframes.h"
#include "mesh_evidence.h"

namespace component_finder::scan {
enum class RescanReason : unsigned {
  disagreement=0, unobserved=1, missing_evidence=2, no_mesh=3, insufficient=4, no_flag=5
};
inline const char *rescanReasonName(RescanReason r){
  switch(r){
    case RescanReason::disagreement:return "view_disagreement";
    case RescanReason::unobserved:return "unobserved_roi";
    case RescanReason::missing_evidence:return "mesh_missing_evidence";
    case RescanReason::no_mesh:return "observed_without_mesh";
    case RescanReason::insufficient:return "insufficient_views";
    case RescanReason::no_flag:return "no_local_flag";
  }
  throw std::logic_error("Invalid rescan reason");
}
inline const char *rescanAction(RescanReason r){
  switch(r){
    case RescanReason::disagreement:return "check_fixture_and_reacquire_from_distinct_angles";
    case RescanReason::unobserved:return "check_board_extent_and_capture_if_present";
    case RescanReason::missing_evidence:return "reimage_region_from_multiple_angles";
    case RescanReason::no_mesh:return "review_reconstruction_and_capture_if_needed";
    case RescanReason::insufficient:return "capture_additional_distinct_view";
    case RescanReason::no_flag:return "review_only_not_verified";
  }
  throw std::logic_error("Invalid rescan reason");
}
inline std::array<uint8_t,3> rescanColor(RescanReason r){
  switch(r){
    case RescanReason::disagreement:return {220,50,47};
    case RescanReason::unobserved:return {95,100,105};
    case RescanReason::missing_evidence:return {155,95,200};
    case RescanReason::no_mesh:return {65,125,220};
    case RescanReason::insufficient:return {240,175,45};
    case RescanReason::no_flag:return {40,180,92};
  }
  throw std::logic_error("Invalid rescan reason");
}
struct RescanCell {
  std::array<size_t,4> voxels{}; // same status ordering as MeshSupport
  std::array<size_t,4> faces{};
  size_t region_rank=0; // zero = no region
  RescanReason reason()const{
    if(voxels[3]||faces[3])return RescanReason::disagreement;
    if(!voxels[0]&&!voxels[1]&&!voxels[3])return RescanReason::unobserved;
    if(faces[2])return RescanReason::missing_evidence;
    if(!faces[0]&&!faces[1]&&!faces[2]&&!faces[3])return RescanReason::no_mesh;
    if(voxels[1]||faces[1])return RescanReason::insufficient;
    return RescanReason::no_flag;
  }
};
struct RescanRegion {
  RescanReason reason=RescanReason::unobserved;
  size_t rank=0;
  std::vector<size_t> cells;
  unsigned min_x=0,min_y=0,max_x=0,max_y=0;
  size_t target=0;
};
class RescanMap {
  Fixture fixture_;
  FusionFootprintGrid grid_;
  std::vector<RescanCell> cells_;
  std::vector<RescanRegion> regions_;
  bool finalized_=false;
  size_t cellIndex(Vec3 p)const{
    // The source data are already fixture-clipped. Allow rounding at the
    // upper edge without accepting points outside the measured ROI.
    if(!finite(p)||p.x<0||p.y<0||p.x>fixture_.width_mm||p.y>fixture_.height_mm)
      throw std::invalid_argument("Rescan observation outside fixture");
    const auto x=std::min(grid_.columns-1,unsigned(p.x/fixture_.width_mm*grid_.columns));
    const auto y=std::min(grid_.rows-1,unsigned(p.y/fixture_.height_mm*grid_.rows));
    return size_t(y)*grid_.columns+x;
  }
public:
  RescanMap(const Fixture &f,const SurfaceConsensus &model):fixture_(f),grid_(f),
    cells_(size_t(grid_.columns)*grid_.rows){
    model.visit([&](const ConsensusVoxel &v){
      const auto s=v.supported?MeshSupport::supported:
        v.views<model.config().min_views?MeshSupport::insufficient:MeshSupport::disagreement;
      ++cells_[cellIndex(v.mean_mm)].voxels[unsigned(s)];
    });
  }
  void addFace(const TriangleEvidence &face){
    if(finalized_)throw std::logic_error("Rescan map already finalized");
    const auto s=unsigned(face.status);
    if(s>=4)throw std::invalid_argument("Invalid face evidence label");
    ++cells_[cellIndex(face.center_mm)].faces[s];
  }
  unsigned columns()const{return grid_.columns;}
  unsigned rows()const{return grid_.rows;}
  double xPitch()const{return fixture_.width_mm/grid_.columns;}
  double yPitch()const{return fixture_.height_mm/grid_.rows;}
  const std::vector<RescanCell> &cells()const{return cells_;}
  const std::vector<RescanRegion> &regions()const{
    if(!finalized_)throw std::logic_error("Rescan map not finalized");
    return regions_;
  }
  void finalize(){
    if(finalized_)throw std::logic_error("Rescan map already finalized");
    std::vector<bool> visited(cells_.size(),false);
    // Four-neighbor flood fill groups only adjacent cells of the same
    // principal reason. Never imply a bounding rectangle is all problematic.
    for(size_t start=0;start<cells_.size();++start){
      const auto reason=cells_[start].reason();
      if(visited[start]||reason==RescanReason::no_flag)continue;
      RescanRegion r;r.reason=reason;r.cells.push_back(start);visited[start]=true;
      r.min_x=r.max_x=unsigned(start%columns());r.min_y=r.max_y=unsigned(start/columns());
      for(size_t q=0;q<r.cells.size();++q){
        const auto i=r.cells[q];const unsigned x=unsigned(i%columns()),y=unsigned(i/columns());
        r.min_x=std::min(r.min_x,x);r.max_x=std::max(r.max_x,x);
        r.min_y=std::min(r.min_y,y);r.max_y=std::max(r.max_y,y);
        auto enqueue=[&](size_t j){
          if(!visited[j]&&cells_[j].reason()==reason){visited[j]=true;r.cells.push_back(j);}
        };
        if(x)enqueue(i-1);
        if(x+1<columns())enqueue(i+1);
        if(y)enqueue(i-columns());
        if(y+1<rows())enqueue(i+columns());
      }
      // Pick a real member cell nearest the region's mean cell center;
      // a bounding-box center could land in an unrelated or green cell.
      double mx=0,my=0;
      for(auto i:r.cells){mx+=double(i%columns());my+=double(i/columns());}
      mx/=double(r.cells.size());my/=double(r.cells.size());
      double best=std::numeric_limits<double>::infinity();r.target=start;
      for(auto i:r.cells){
        const double dx=(double(i%columns())-mx)*xPitch(),dy=(double(i/columns())-my)*yPitch();
        const double d=dx*dx+dy*dy;
        if(d<best||(d==best&&i<r.target)){best=d;r.target=i;}
      }
      regions_.push_back(std::move(r));
    }
    std::sort(regions_.begin(),regions_.end(),[](const auto &a,const auto &b){
      if(a.reason!=b.reason)return unsigned(a.reason)<unsigned(b.reason);
      if(a.cells.size()!=b.cells.size())return a.cells.size()>b.cells.size();
      return a.cells.front()<b.cells.front();
    });
    for(size_t i=0;i<regions_.size();++i){
      auto &r=regions_[i];r.rank=i+1;
      for(auto j:r.cells)cells_[j].region_rank=r.rank;
    }
    finalized_=true;
  }
};
inline bool writeRescanCells(std::ostream &out,const RescanMap &map){
  map.regions(); // require finalized labels
  out.imbue(std::locale::classic());out<<std::setprecision(10);
  out<<"column,row,x_min_mm,y_min_mm,x_max_mm,y_max_mm,supported_voxels,insufficient_voxels,unknown_voxels,disagreement_voxels,supported_faces,insufficient_faces,unknown_faces,disagreement_faces,region_rank,reason\n";
  for(size_t i=0;i<map.cells().size();++i){
    const auto x=i%map.columns(),y=i/map.columns();const auto &c=map.cells()[i];
    out<<x<<','<<y<<','<<x*map.xPitch()<<','<<y*map.yPitch()<<','<<(x+1)*map.xPitch()<<','<<(y+1)*map.yPitch();
    for(auto n:c.voxels)out<<','<<n;
    for(auto n:c.faces)out<<','<<n;
    out<<','<<c.region_rank<<','<<rescanReasonName(c.reason())<<'\n';
  }
  return bool(out);
}
inline bool writeRescanRegions(std::ostream &out,const RescanMap &map){
  out.imbue(std::locale::classic());out<<std::setprecision(10);
  out<<"rank,reason,cell_count,x_min_mm,y_min_mm,x_max_mm,y_max_mm,target_x_mm,target_y_mm,action\n";
  for(const auto &r:map.regions()){
    out<<r.rank<<','<<rescanReasonName(r.reason)<<','<<r.cells.size()<<','<<r.min_x*map.xPitch()<<','<<r.min_y*map.yPitch()
       <<','<<(r.max_x+1)*map.xPitch()<<','<<(r.max_y+1)*map.yPitch()
       <<','<<(double(r.target%map.columns())+.5)*map.xPitch()<<','<<(double(r.target/map.columns())+.5)*map.yPitch()
       <<','<<rescanAction(r.reason)<<'\n';
  }
  return bool(out);
}
inline bool writeRescanBmp(std::ostream &out,const RescanMap &map){
  map.regions();
  // Bottom-up BMP: fixture origin at lower left. Cell grid is schematic,
  // not a precision-scaled board silhouette or a visibility map.
  const size_t scale=16,width=map.columns()*scale,height=map.rows()*scale,stride=(width*3+3)&~size_t(3);
  const auto le=[&](uint32_t n,unsigned bytes){for(unsigned i=0;i<bytes;++i)out.put(char((n>>(8*i))&255));};
  out.put('B');out.put('M');le(uint32_t(54+stride*height),4);le(0,4);le(54,4);
  le(40,4);le(uint32_t(width),4);le(uint32_t(height),4);le(1,2);le(24,2);le(0,4);
  le(uint32_t(stride*height),4);le(0,4);le(0,4);le(0,4);le(0,4);
  std::vector<char> row(stride);
  for(size_t y=0;y<map.rows();++y){
    for(size_t x=0;x<map.columns();++x){
      const auto rgb=rescanColor(map.cells()[y*map.columns()+x].reason());
      for(size_t i=0;i<scale;++i)for(size_t k=0;k<3;++k)row[3*(x*scale+i)+k]=char(rgb[2-k]);
    }
    for(size_t i=0;i<scale;++i)out.write(row.data(),std::streamsize(row.size()));
  }
  return bool(out);
}
} // namespace component_finder::scan
