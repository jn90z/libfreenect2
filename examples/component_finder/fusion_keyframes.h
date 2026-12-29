#pragma once
// Offline selection only: preserve all measured evidence, spend the bounded
// TSDF integration budget on different observed parts of the fixture first.
// Coarse 2D cell presence is a scheduling heuristic, NOT surface completeness.
#include "fusion_input.h"

namespace component_finder::scan {
constexpr unsigned fusion_tile_axis=32;
constexpr size_t fusion_tile_words=fusion_tile_axis*fusion_tile_axis/64;
using FusionFootprint=std::array<uint64_t,fusion_tile_words>;
inline unsigned bitCount(uint64_t v){
  // Portable C++17 population count; independent of CPU instruction support.
  v-= (v>>1)&0x5555555555555555ull;
  v=(v&0x3333333333333333ull)+((v>>2)&0x3333333333333333ull);
  v=(v+(v>>4))&0x0f0f0f0f0f0f0f0full;
  return unsigned((v*0x0101010101010101ull)>>56);
}
inline size_t footprintCount(const FusionFootprint &a){
  size_t n=0;for(auto word:a)n+=bitCount(word);return n;
}
inline size_t newCells(const FusionFootprint &a,const FusionFootprint &covered){
  size_t n=0;for(size_t i=0;i<a.size();++i)n+=bitCount(a[i]&~covered[i]);return n;
}
inline void mergeFootprint(FusionFootprint &a,const FusionFootprint &b){
  for(size_t i=0;i<a.size();++i)a[i]|=b[i];
}
struct FusionFootprintGrid {
  unsigned columns,rows;
  explicit FusionFootprintGrid(const Fixture &f){
    if(!valid(f))throw std::invalid_argument("Invalid fixture for keyframe selection");
    columns=unsigned(std::min(double(fusion_tile_axis),std::ceil(f.width_mm/25)));
    rows=unsigned(std::min(double(fusion_tile_axis),std::ceil(f.height_mm/25)));
  }
  FusionFootprint measure(const Fixture &f,const std::vector<Sample> &points,const AnchorTriplet &anchors)const{
    const auto pose=estimatePose(f,anchors);
    if(!pose||points.size()>max_frame_points)throw std::invalid_argument("Invalid keyframe footprint");
    FusionFootprint cells{};
    for(const auto &s:points){
      if(!finite(s.position)||s.position.z<=.001||s.position.z>20)continue;
      const auto p=pose->toFixtureMm(s.position);
      if(!insideFusionRoi(f,p))continue;
      const unsigned x=std::min(columns-1,unsigned(p.x/f.width_mm*columns));
      const unsigned y=std::min(rows-1,unsigned(p.y/f.height_mm*rows));
      const unsigned cell=y*columns+x;
      cells[cell/64]|=uint64_t(1)<<(cell%64);
    }
    return cells;
  }
};
struct FusionCandidate {
  size_t ordinal=0;       // one-based ordered archive file, not sensor timestamp
  uint64_t frame_index=0;
  uint32_t crc=0;
  AnchorTriplet anchors;
  unsigned view=0;
  double rms_mm=0;
  size_t roi_points=0;
  FusionFootprint footprint{};
  bool recovered_marker_fit=false;
};
struct FusionSelection {
  std::vector<size_t> indices; // candidate indices, sorted in archive order
  std::vector<size_t> rank;    // greedy acceptance order, zero = omitted
  size_t observed_cells=0,selected_cells=0,observed_view_cells=0,selected_view_cells=0;
  bool budget_limited=false;
};
inline FusionSelection selectFusionKeyframes(const std::vector<FusionCandidate> &candidates,size_t budget=max_fusion_frames){
  if(!budget||budget>max_fusion_frames||candidates.size()>max_live_submissions)
    throw std::invalid_argument("Invalid fusion selection budget");
  FusionSelection result;result.rank.resize(candidates.size());
  FusionFootprint all{},covered{};
  std::array<FusionFootprint,64> all_views{},views{};
  size_t last=0;
  for(const auto &c:candidates){
    if(c.ordinal<=last||!c.frame_index||c.view>=64||!std::isfinite(c.rms_mm)||c.rms_mm<0||
       !c.roi_points||!footprintCount(c.footprint))throw std::invalid_argument("Invalid fusion candidate");
    last=c.ordinal;
    mergeFootprint(all,c.footprint);mergeFootprint(all_views[c.view],c.footprint);
  }
  result.observed_cells=footprintCount(all);
  for(const auto &v:all_views)result.observed_view_cells+=footprintCount(v);
  // Greedy set cover with lexicographic scores: new spatial cells, new
  // cell/view pairs, full-marker fit before recovered fit, smaller marker RMS, more ROI points, earlier archive
  // order. No number of near-identical frames can outvote a missing region.
  while(result.indices.size()<budget){
    size_t best=candidates.size(),best_space=0,best_view=0;
    for(size_t i=0;i<candidates.size();++i){
      if(result.rank[i])continue;
      const auto &c=candidates[i];
      const auto space=newCells(c.footprint,covered),view=newCells(c.footprint,views[c.view]);
      if(!space&&!view)continue;
      bool better=best==candidates.size()||space>best_space||(space==best_space&&view>best_view);
      if(!better&&space==best_space&&view==best_view){
        const auto &b=candidates[best];
        better=c.recovered_marker_fit!=b.recovered_marker_fit?!c.recovered_marker_fit:
          c.rms_mm<b.rms_mm||(c.rms_mm==b.rms_mm&&c.roi_points>b.roi_points);
      }
      if(better){best=i;best_space=space;best_view=view;}
    }
    if(best==candidates.size())break;
    const auto &c=candidates[best];
    mergeFootprint(covered,c.footprint);mergeFootprint(views[c.view],c.footprint);
    result.indices.push_back(best);result.rank[best]=result.indices.size();
  }
  std::sort(result.indices.begin(),result.indices.end()); // integrate in archive order
  result.selected_cells=footprintCount(covered);
  for(const auto &v:views)result.selected_view_cells+=footprintCount(v);
  result.budget_limited=result.selected_view_cells<result.observed_view_cells;
  return result;
}
} // namespace component_finder::scan
