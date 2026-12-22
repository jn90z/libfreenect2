#pragma once
#include "camera_profile.h"
#include "scan_io.h"

namespace component_finder::scan {
inline CameraProfile readCameraProfile(std::istream &in){
  if(line(in,100)!="CFCAMERA 1")throw std::runtime_error("Unsupported camera profile");
  CameraProfile p;std::string extra,domain;
  std::istringstream identity(line(in,512));identity.imbue(std::locale::classic());
  if(!(identity>>std::quoted(p.sensor_id)>>p.revision>>p.source>>p.calibration_date)||(identity>>extra))
    throw std::runtime_error("Invalid camera identity");
  std::istringstream optical(line(in,1024));optical.imbue(std::locale::classic());
  if(!(optical>>domain>>p.width>>p.height>>p.fx>>p.fy>>p.cx>>p.cy>>p.pixel_center)||domain!="rectified-depth"||(optical>>extra))
    throw std::runtime_error("Invalid rectified camera intrinsics");
  std::istringstream distortion(line(in,1024,true));distortion.imbue(std::locale::classic());
  for(auto &k:p.distortion)if(!(distortion>>k))throw std::runtime_error("Invalid camera distortion");
  if((distortion>>extra)||in.peek()!=std::char_traits<char>::eof()||in.bad()||!valid(p))
    throw std::runtime_error("Invalid camera profile or trailing data");
  return p;
}
inline bool writeCameraProfile(std::ostream &out,const CameraProfile &p){
  if(!valid(p))return false;
  out.imbue(std::locale::classic());out<<std::setprecision(std::numeric_limits<double>::max_digits10);
  out<<"CFCAMERA 1\n"<<std::quoted(p.sensor_id)<<' '<<p.revision<<' '<<p.source<<' '<<p.calibration_date
     <<"\nrectified-depth "<<p.width<<' '<<p.height<<' '<<p.fx<<' '<<p.fy<<' '<<p.cx<<' '<<p.cy<<' '<<p.pixel_center<<'\n';
  for(size_t i=0;i<p.distortion.size();++i)out<<(i?" ":"")<<p.distortion[i];
  out<<'\n';return bool(out);
}
// Strict viewer format only. PFM itself cannot distinguish raw from
// rectified depth; the synchronized bundle writer guarantees that provenance.
inline std::vector<float> readKinectDepthPfm(std::istream &in,const CameraProfile &p){
  if(!valid(p)||p.width!=512||p.height!=424||line(in,100)!="Pf"||
     line(in,100)!="512 424"||line(in,100)!="-1.0")throw std::runtime_error("Unsupported Kinect depth PFM");
  std::vector<float> depth(size_t(p.width)*p.height);
  for(unsigned y=p.height;y>0;--y)for(unsigned x=0;x<p.width;++x){
    unsigned char bytes[4];
    if(!in.read(reinterpret_cast<char*>(bytes),4))throw std::runtime_error("Truncated depth PFM");
    depth[size_t(y-1)*p.width+x]=readFloat(bytes);
  }
  if(in.peek()!=std::char_traits<char>::eof()||in.bad())throw std::runtime_error("Unexpected depth PFM payload");
  return depth;
}
// Strict bounded viewer BMP, top-down BGRA32. Decode grayscale with no
// third-party image codec or arbitrary untrusted compressed image allocation.
inline std::vector<uint8_t> readRegisteredGray(std::istream &in,const CameraProfile &p){
  if(!valid(p)||p.width!=512||p.height!=424)throw std::runtime_error("Unsupported registered image dimensions");
  unsigned char h[54];
  if(!in.read(reinterpret_cast<char*>(h),54))throw std::runtime_error("Truncated BMP header");
  const auto u32=[&](size_t i){return uint32_t(h[i])|(uint32_t(h[i+1])<<8)|(uint32_t(h[i+2])<<16)|(uint32_t(h[i+3])<<24);};
  const uint32_t bytes=p.width*p.height*4;
  if(h[0]!='B'||h[1]!='M'||u32(2)!=54+bytes||u32(10)!=54||u32(14)!=40||u32(18)!=p.width||
     u32(22)!=uint32_t(0-p.height)||h[26]!=1||h[27]!=0||h[28]!=32||h[29]!=0||u32(30)!=0||u32(34)!=bytes)
    throw std::runtime_error("Unsupported registered viewer BMP");
  std::vector<uint8_t> gray(size_t(p.width)*p.height);
  for(auto &pixel:gray){
    unsigned char b[4];
    if(!in.read(reinterpret_cast<char*>(b),4))throw std::runtime_error("Truncated BMP pixels");
    pixel=uint8_t((29u*b[0]+150u*b[1]+77u*b[2]+128u)>>8);
  }
  if(in.peek()!=std::char_traits<char>::eof()||in.bad())throw std::runtime_error("Unexpected BMP payload");
  return gray;
}
} // namespace component_finder::scan
