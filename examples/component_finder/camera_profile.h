#pragma once
// Calibrated optical coordinate contract. Projection below accepts rectified
// depth pixels ONLY. Distortion coefficients are provenance for the raw camera;
// applying them again to rectified pixels would double-correct the image.
#include "scan_session.h"
#include <string>

namespace component_finder::scan {
struct CameraProfile {
  std::string sensor_id="unknown",calibration_date="unknown",source="factory";
  unsigned revision=1,width=512,height=424;
  double fx=0,fy=0,cx=0,cy=0,pixel_center=.5;
  std::array<double,5> distortion{}; // k1,k2,p1,p2,k3
};
inline bool validDate(const std::string &s){
  if(s.size()!=10||s[4]!='-'||s[7]!='-')return false;
  for(size_t i=0;i<s.size();++i)if(i!=4&&i!=7&&(s[i]<'0'||s[i]>'9'))return false;
  const int y=(s[0]-'0')*1000+(s[1]-'0')*100+(s[2]-'0')*10+s[3]-'0';
  const int m=(s[5]-'0')*10+s[6]-'0',d=(s[8]-'0')*10+s[9]-'0';
  if(y<1900||m<1||m>12||d<1)return false;
  const int days[]={31,28,31,30,31,30,31,31,30,31,30,31};
  return d<=days[m-1]+(m==2&&y%4==0&&(y%100!=0||y%400==0)?1:0);
}
inline bool valid(const CameraProfile &p){
  const auto range=[](double x,double lo,double hi){return std::isfinite(x)&&x>=lo&&x<=hi;};
  if(p.sensor_id.empty()||p.sensor_id.size()>128||!p.revision||p.revision>1000000000u||
     (p.source!="factory"&&p.source!="measured")||
     (!validDate(p.calibration_date)&&(p.source!="factory"||p.calibration_date!="unknown"))||
     p.width<16||p.height<16||p.width>8192||p.height>8192||
     uint64_t(p.width)*p.height>16000000||
     !range(p.fx,1,100000)||!range(p.fy,1,100000)||
     !range(p.cx,0,p.width)||!range(p.cy,0,p.height)||
     (p.pixel_center!=0&&p.pixel_center!=.5))return false;
  for(unsigned char c:p.sensor_id)if(c<32||c>126)return false;
  for(auto k:p.distortion)if(!range(k,-100,100))return false;
  return true;
}
inline std::optional<Vec3> unprojectRectified(const CameraProfile &p,double u,double v,double depth_mm){
  if(!valid(p)||!std::isfinite(u)||!std::isfinite(v)||u<0||v<0||
     u>p.width-1||v>p.height-1||!std::isfinite(depth_mm)||depth_mm<=1||depth_mm>20000)return {};
  const double z=depth_mm/1000;
  return Vec3{(u+p.pixel_center-p.cx)*z/p.fx,(v+p.pixel_center-p.cy)*z/p.fy,z};
}
} // namespace component_finder::scan
