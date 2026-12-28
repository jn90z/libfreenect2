#pragma once
// Compare independently reconstructed halo surfaces on their shared core
// plane BEFORE centroid ownership discards either side. These diagnostics
// sample geometry, not measured ground truth, and never weld the mesh.
#include "fusion_tiles.h"

namespace component_finder::scan {
constexpr size_t max_seam_segments=200000, max_seam_triangle_visits=20000000,
  max_seam_distance_checks=20000000;
struct SeamSegment { Vec3 a,b,normal; };
struct SeamSection {
  std::vector<SeamSegment> segments;
  size_t coplanar=0;
  bool limited=false;
};
inline Vec3 interpolate(Vec3 a,Vec3 b,double t){return a-(a-b)*t;}
// Intersect a triangle with the shared plane and clip to its along-edge
// interval. Point tangencies are not sections. Coplanar surfaces are
// ambiguous (a 2D region rather than a line) and explicitly reported.
inline void addSeamTriangle(SeamSection &out,const TileSeam &seam,
    const std::array<Vec3,3> &p,size_t &remaining){
  if(out.limited)return;
  constexpr double eps=1e-8; // mm, numerical only
  const auto across=[&](Vec3 v){return seam.axis=='x'?v.x:v.y;};
  const auto along=[&](Vec3 v){return seam.axis=='x'?v.y:v.x;};
  std::array<double,3> d{};
  for(size_t i=0;i<3;++i){
    if(!finite(p[i]))throw std::runtime_error("Nonfinite seam triangle");
    d[i]=across(p[i])-seam.coordinate_mm;
    if(std::abs(d[i])<=eps)d[i]=0;
  }
  if(*std::min_element(d.begin(),d.end())>0||*std::max_element(d.begin(),d.end())<0)return;
  const double lo=std::min({along(p[0]),along(p[1]),along(p[2])});
  const double hi=std::max({along(p[0]),along(p[1]),along(p[2])});
  if(hi<seam.along_min_mm||lo>seam.along_max_mm)return;
  if(d[0]==0&&d[1]==0&&d[2]==0){++out.coplanar;return;}
  std::array<Vec3,3> points{};size_t n=0;
  for(size_t i=0;i<3;++i){
    const size_t j=(i+1)%3;
    if(d[i]==0)points[n++]=p[i];
    else if(d[i]*d[j]<0)points[n++]=interpolate(p[i],p[j],d[i]/(d[i]-d[j]));
  }
  if(n!=2)return;
  auto a=points[0],b=points[1];
  if(along(a)>along(b))std::swap(a,b);
  const double u=along(a),v=along(b);
  if(v<seam.along_min_mm||u>seam.along_max_mm)return;
  if(v-u>eps){
    const auto start=a,end=b;
    a=interpolate(start,end,std::clamp((seam.along_min_mm-u)/(v-u),0.0,1.0));
    b=interpolate(start,end,std::clamp((seam.along_max_mm-u)/(v-u),0.0,1.0));
  }
  const auto normal=cross(p[1]-p[0],p[2]-p[0]);const double length=norm(normal);
  if(norm(b-a)<=eps||length<=eps*eps)return;
  if(!remaining){out.limited=true;return;}
  --remaining;out.segments.push_back({a,b,normal*(1/length)});
}
enum class SeamIssueKind : unsigned { distance=0, normal=1, unopposed_section=2 };
struct SeamIssueSample {
  Vec3 point_mm;
  SeamIssueKind kind;
};
struct SeamComparison {
  TileSeam seam;
  size_t first_segments=0,second_segments=0,first_coplanar=0,second_coplanar=0;
  size_t samples=0,distance_disagreements=0,normal_disagreements=0,normal_samples=0;
  std::optional<double> rms_mm,max_mm,max_normal_deg;
  // Only flagged section samples, not the full seam extent. At most three
  // entries per retained segment; the existing global segment cap bounds
  // this additional storage to 600,000 samples across the job.
  std::vector<SeamIssueSample> issues;
  double distance_limit_mm=0,normal_limit_deg=30;
  bool limited=false;
  const char *state()const{
    if(limited)return "budget_limited";
    if(distance_disagreements||normal_disagreements)return "disagreement";
    if(first_coplanar||second_coplanar)return "coplanar_ambiguous";
    if(!first_segments&&!second_segments)return "both_empty";
    if(!first_segments||!second_segments)return "one_sided";
    return "consistent_samples";
  }
};
inline double pointSegmentDistance(Vec3 p,const SeamSegment &s){
  const auto d=s.b-s.a;const double length2=dot(d,d);
  return norm(p-interpolate(s.a,s.b,length2>0?std::clamp(dot(p-s.a,d)/length2,0.0,1.0):0));
}
// Three samples per segment, both directions. Exhaustive nearest segment
// comparisons, with an explicit global budget; no silently partial score.
// A nearest-distance tie favors the better aligned incident face normal.
inline SeamComparison compareSeamSections(const TileSeam &seam,const SeamSection &a,
    const SeamSection &b,double voxel_mm,size_t &remaining){
  if(!std::isfinite(voxel_mm)||voxel_mm<=0)throw std::invalid_argument("Invalid seam voxel pitch");
  SeamComparison r;r.seam=seam;r.first_segments=a.segments.size();r.second_segments=b.segments.size();
  r.first_coplanar=a.coplanar;r.second_coplanar=b.coplanar;r.distance_limit_mm=voxel_mm*.5;
  r.limited=a.limited||b.limited;
  if(r.limited)return r;
  if(a.segments.empty()||b.segments.empty()){
    // A coplanar area is not an absent opposing section. Never treat
    // ambiguous or budget-truncated geometry as evidence of a defect.
    if(!a.coplanar&&!b.coplanar){
      const auto &observed=a.segments.empty()?b:a;
      for(const auto &s:observed.segments)for(double t:{0.0,.5,1.0})
        r.issues.push_back({interpolate(s.a,s.b,t),SeamIssueKind::unopposed_section});
    }
    return r;
  }
  // 3 samples per direction, each compared against every opposite segment.
  if(a.segments.size()>remaining/6/b.segments.size()){r.limited=true;return r;}
  remaining-=6*a.segments.size()*b.segments.size();
  double sum=0,max_distance=0,max_angle=0;
  const auto compare=[&](const SeamSection &from,const SeamSection &to){
    for(const auto &s:from.segments)for(double t:{0.0,.5,1.0}){
      const auto p=interpolate(s.a,s.b,t);
      double best=std::numeric_limits<double>::infinity(),alignment=-1;
      for(const auto &candidate:to.segments){
        const double distance=pointSegmentDistance(p,candidate);
        const double cosine=std::clamp(dot(s.normal,candidate.normal),-1.0,1.0);
        if(distance<best-1e-8||(std::abs(distance-best)<=1e-8&&cosine>alignment)){
          best=distance;alignment=cosine;
        }
      }
      ++r.samples;sum+=best*best;max_distance=std::max(max_distance,best);
      if(best>r.distance_limit_mm){
        ++r.distance_disagreements;r.issues.push_back({p,SeamIssueKind::distance});continue;
      }
      const double angle=std::acos(alignment)*180/3.14159265358979323846;
      ++r.normal_samples;max_angle=std::max(max_angle,angle);
      if(angle>r.normal_limit_deg){
        ++r.normal_disagreements;r.issues.push_back({p,SeamIssueKind::normal});
      }
    }
  };
  compare(a,b);compare(b,a);
  r.rms_mm=std::sqrt(sum/double(r.samples));r.max_mm=max_distance;
  if(r.normal_samples)r.max_normal_deg=max_angle;
  return r;
}
class SeamGeometryAudit {
  struct Entry { TileSeam seam; SeamSection a,b; };
  std::vector<Entry> entries_;
  size_t segments_=max_seam_segments,visits_=max_seam_triangle_visits;
  double voxel_mm_=0;
public:
  explicit SeamGeometryAudit(const FusionTilePlan &plan){
    if(plan.tiles.empty())throw std::invalid_argument("No seam tiles");
    voxel_mm_=plan.tiles[0].grid.voxel_m*1000;
    for(const auto &s:auditTileSeams(plan,std::vector<size_t>(plan.tiles.size()),[](size_t){return Vec3{};}))
      entries_.push_back({s,{},{}});
  }
  template<class TriangleAt>
  void addTile(size_t tile,size_t triangles,TriangleAt at){
    for(auto &e:entries_){
      if(tile!=e.seam.first&&tile!=e.seam.second)continue;
      auto &section=tile==e.seam.first?e.a:e.b;
      if(triangles>visits_){section.limited=true;continue;}
      visits_-=triangles;
      for(size_t i=0;i<triangles&&!section.limited;++i)addSeamTriangle(section,e.seam,at(i),segments_);
    }
  }
  std::vector<SeamComparison> finish()const{
    size_t remaining=max_seam_distance_checks;
    std::vector<SeamComparison> result;
    for(const auto &e:entries_)result.push_back(compareSeamSections(e.seam,e.a,e.b,voxel_mm_,remaining));
    return result;
  }
};
} // namespace component_finder::scan
