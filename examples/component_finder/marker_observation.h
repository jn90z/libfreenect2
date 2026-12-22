#pragma once
#include "camera_profile.h"
#include "pose_tracking.h"

namespace component_finder::scan {
struct Pixel2 {double x,y;};
struct MarkerPixels {unsigned id;std::array<Pixel2,4> corners;}; // cyclic order
inline Pixel2 subtract(Pixel2 a,Pixel2 b){return {a.x-b.x,a.y-b.y};}
inline double cross2(Pixel2 a,Pixel2 b){return a.x*b.y-a.y*b.x;}
inline std::optional<Pixel2> markerCenter(const CameraProfile &p,const MarkerPixels &marker){
  if(!valid(p))return {};
  const auto &c=marker.corners;
  double orientation=0;
  for(size_t i=0;i<c.size();++i){
    const auto a=c[i],b=c[(i+1)%4],d=c[(i+2)%4];
    if(!std::isfinite(a.x)||!std::isfinite(a.y)||a.x<0||a.y<0||a.x>p.width-1||a.y>p.height-1||
       std::hypot(a.x-b.x,a.y-b.y)<8)return {};
    const double turn=cross2(subtract(b,a),subtract(d,b));
    if(std::abs(turn)<1e-6||(i&&turn*orientation<=0))return {};
    orientation=turn;
  }
  // Perspective-correct square center: intersect diagonals, not average corners.
  const auto r=subtract(c[2],c[0]),s=subtract(c[3],c[1]);
  const auto det=cross2(r,s);
  if(std::abs(det)<1e-6)return {};
  const double t=cross2(subtract(c[1],c[0]),s)/det;
  const double u=cross2(subtract(c[1],c[0]),r)/det;
  if(t<=0||t>=1||u<=0||u>=1)return {};
  return Pixel2{c[0].x+t*r.x,c[0].y+t*r.y};
}
inline std::optional<MarkerObservation> observeMarker(const CameraProfile &p,const std::vector<float> &depth,
                                                    const MarkerPixels &marker,double max_spread_mm=30){
  if(depth.size()!=uint64_t(p.width)*p.height||!std::isfinite(max_spread_mm)||max_spread_mm<=0||max_spread_mm>100)return {};
  auto center=markerCenter(p,marker);
  if(!center)return {};
  const int x=int(std::lround(center->x)),y=int(std::lround(center->y));
  if(x<1||y<1||x>=int(p.width)-1||y>=int(p.height)-1)return {};
  std::array<float,9> samples{};size_t count=0;
  for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
    // The complete sampling neighborhood must stay inside the marker;
    // oblique/sliver detections should not sample neighboring board geometry.
    const Pixel2 pixel{double(x+dx),double(y+dy)};
    const auto &c=marker.corners;
    const double turn=cross2(subtract(c[1],c[0]),subtract(c[2],c[1]));
    for(size_t i=0;i<4;++i)
      if(cross2(subtract(c[(i+1)%4],c[i]),subtract(pixel,c[i]))*turn<=0)return {};
    const auto z=depth[size_t(y+dy)*p.width+size_t(x+dx)];
    if(std::isfinite(z)&&z>1&&z<=20000)samples[count++]=z;
  }
  if(count<5)return {};
  std::sort(samples.begin(),samples.begin()+count);
  if(samples[count-1]-samples[0]>max_spread_mm)return {}; // depth discontinuity / occlusion
  const double median=(double(samples[(count-1)/2])+samples[count/2])/2;
  auto xyz=unprojectRectified(p,center->x,center->y,median);
  if(!xyz)return {};
  return MarkerObservation{marker.id,*xyz};
}
} // namespace component_finder::scan
