#pragma once
// Offline, multi-view measured surface consensus. This is NOT TSDF, ICP,
// a watertight mesh, an uncertainty calibration or a component classifier.
// Equal weighting across voxel-local viewing directions avoids treating repeated
// frames from one angle as independent evidence.
#include "scan_session.h"

namespace component_finder::scan {
constexpr size_t max_consensus_pairs=2000000;
constexpr unsigned max_local_views=64;
constexpr double local_view_angle_deg=20,local_view_cos=.9396926207859084;
struct ConsensusConfig {
  double voxel_mm=3,max_centroid_deviation_mm=1.5;
  unsigned min_views=2;
  size_t pair_budget=1000000;
};
inline bool valid(const ConsensusConfig &c){
  return std::isfinite(c.voxel_mm)&&c.voxel_mm>=.5&&c.voxel_mm<=100&&
    std::isfinite(c.max_centroid_deviation_mm)&&c.max_centroid_deviation_mm>0&&
    c.max_centroid_deviation_mm<=100&&c.min_views>=2&&c.min_views<=64&&
    c.pair_budget>0&&c.pair_budget<=max_consensus_pairs;
}
inline Vec3 sumVec(Vec3 a,Vec3 b){return a-b*-1;}
struct ViewAccumulator {
  uint64_t n=0;
  Vec3 direction{},mean{},rgb{}; // fixed first-observation unit ray toward camera
  double m2=0;
  void add(Vec3 p,const std::array<uint8_t,3> &color){
    ++n;
    const auto delta=p-mean;
    mean=sumVec(mean,delta*(1.0/double(n)));
    m2+=dot(delta,p-mean);
    const Vec3 c{double(color[0]),double(color[1]),double(color[2])};
    rgb=sumVec(rgb,(c-rgb)*(1.0/double(n)));
  }
};
struct ConsensusVoxel {
  VoxelKey key{};
  Vec3 mean_mm{};
  std::array<uint8_t,3> rgb{};
  uint64_t samples=0;
  unsigned views=0;
  double between_rms_mm=0,max_centroid_deviation_mm=0,within_rms_mm=0;
  bool supported=false;
  std::optional<double> max_view_separation_deg;
};
struct ConsensusCounts {size_t observed=0,supported=0,insufficient_views=0,disagreement=0;};
class SurfaceConsensus {
  Fixture fixture_;ConsensusConfig config_;
  // Offline local angular clusters per voxel. Cache the selected cluster
  // for the current frame: computing the same ray for every depth pixel
  // would waste work and let points within a voxel create extra views.
  struct LocalVoxel {
    std::vector<ViewAccumulator> views;
    uint64_t last_frame=0;
    size_t last_view=0;
    double min_similarity=1; // cached widest representative separation
  };
  std::map<VoxelKey,LocalVoxel> groups_;
  size_t pairs_=0;
  uint64_t accepted_samples_=0,accepted_frames_=0;
  bool failed_=false;
public:
  SurfaceConsensus(Fixture f,ConsensusConfig c):fixture_(f),config_(c){
    if(!valid(f)||!valid(c))throw std::invalid_argument("Invalid consensus settings");
  }
  const ConsensusConfig &config()const{return config_;}
  size_t pairs()const{return pairs_;}
  uint64_t acceptedSamples()const{return accepted_samples_;}
  uint64_t acceptedFrames()const{return accepted_frames_;}
  size_t addFrame(const std::vector<Sample> &points,const AnchorTriplet &anchors,unsigned view){
    if(failed_)throw std::logic_error("Consensus job is invalid");
    // The session view ID remains validated for callers/telemetry only;
    // it cannot create per-surface independent support.
    if(view>=64||points.size()>max_frame_points)throw std::invalid_argument("Invalid consensus frame");
    const auto pose=estimatePose(fixture_,anchors);
    if(!pose)throw std::invalid_argument("Invalid consensus pose");
    const auto eye=pose->toFixtureMm({});
    const uint64_t frame_stamp=accepted_frames_+1;
    size_t accepted=0;
    try{
      for(const auto &s:points){
        if(!finite(s.position)||s.position.z<=0)continue;
        const auto p=pose->toFixtureMm(s.position);
        if(!finite(p)||p.x<0||p.y<0||p.x>=fixture_.width_mm||p.y>=fixture_.height_mm||
           p.z< -fixture_.below_mm||p.z>fixture_.above_mm)continue;
        const double v=config_.voxel_mm;
        const VoxelKey key{int(std::floor(p.x/v)),int(std::floor(p.y/v)),int(std::floor(p.z/v))};
        auto it=groups_.find(key);
        if(it!=groups_.end()&&it->second.last_frame==frame_stamp){
          auto &local=it->second;local.views[local.last_view].add(p,s.rgb);++accepted;continue;
        }
        const auto [x,y,z]=key;
        const Vec3 center{(x+.5)*v,(y+.5)*v,(z+.5)*v};
        const auto ray=eye-center;
        const auto length=norm(ray);
        if(!std::isfinite(length)||length<=1e-9)continue;
        if(it==groups_.end()){
          if(pairs_>=config_.pair_budget)throw std::runtime_error("Consensus voxel/view budget exhausted; use coarser voxel size or increase explicit budget");
          it=groups_.try_emplace(key).first;
        }
        auto &local=it->second;
        {
          const auto direction=ray*(1/length);
          double best=-2,min_similarity=1;size_t nearest=0;
          for(size_t i=0;i<local.views.size();++i){
            const double similarity=dot(direction,local.views[i].direction);
            if(similarity>best){best=similarity;nearest=i;}
            min_similarity=std::min(min_similarity,similarity);
          }
          // Representatives stay fixed. A gradual camera sweep cannot
          // move a cluster's center or invent angular coverage by drift.
          if(local.views.empty()||(best<local_view_cos&&local.views.size()<max_local_views)){
            if(pairs_>=config_.pair_budget)throw std::runtime_error("Consensus voxel/view budget exhausted; use coarser voxel size or increase explicit budget");
            nearest=local.views.size();
            local.views.emplace_back();local.views.back().direction=direction;++pairs_;
            local.min_similarity=std::min(local.min_similarity,min_similarity);
          }
          local.last_frame=frame_stamp;local.last_view=nearest;
        }
        local.views[local.last_view].add(p,s.rgb);++accepted;
      }
      if(accepted)++accepted_frames_;
      accepted_samples_+=accepted;
      return accepted;
    }catch(...){failed_=true;throw;}
  }
  // Stable fixture voxel order; equal weighting of locally separated
  // cluster centroids, not sample counts or global session view labels.
  template<class Visit> void visit(Visit fn)const{
    if(failed_)throw std::logic_error("Cannot export a failed consensus job");
    for(const auto &entry:groups_){
      ConsensusVoxel out;out.key=entry.first;
      const auto &views=entry.second.views;
      Vec3 color{};double within=0;
      for(const auto &a:views){
        ++out.views;out.samples+=a.n;
        out.mean_mm=sumVec(out.mean_mm,a.mean);
        color=sumVec(color,a.rgb);
        within+=std::max(0.0,a.m2/double(a.n));
      }
      out.mean_mm=out.mean_mm*(1.0/out.views);color=color*(1.0/out.views);
      out.rgb={uint8_t(std::lround(color.x)),uint8_t(std::lround(color.y)),uint8_t(std::lround(color.z))};
      double between=0;
      for(const auto &view:views){
        const auto delta=view.mean-out.mean_mm;
        const double d=dot(delta,delta);between+=d;
        out.max_centroid_deviation_mm=std::max(out.max_centroid_deviation_mm,std::sqrt(d));
      }
      if(out.views>1)out.max_view_separation_deg=std::acos(std::clamp(entry.second.min_similarity,-1.0,1.0))*180/3.14159265358979323846;
      out.between_rms_mm=std::sqrt(between/out.views);out.within_rms_mm=std::sqrt(within/out.views);
      out.supported=out.views>=config_.min_views&&out.max_centroid_deviation_mm<=config_.max_centroid_deviation_mm;
      fn(out);
    }
  }
  ConsensusCounts counts()const{
    ConsensusCounts c;
    visit([&](const ConsensusVoxel &v){
      ++c.observed;
      if(v.views<config_.min_views)++c.insufficient_views;
      else if(!v.supported)++c.disagreement;
      else ++c.supported;
    });
    return c;
  }
};
} // namespace component_finder::scan
