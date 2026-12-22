#pragma once
// Bounded adapters for the existing KinectV2Viewer PLY format and a small,
// versioned local scan manifest. No camera or Open3D dependency in the core.
#include "scan_session.h"
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>

namespace component_finder::scan {
inline std::string line(std::istream &in,size_t limit,bool allow_final_line=false){
  std::string s;char c;
  while(in.get(c)){
    if(c=='\n'){if(!s.empty()&&s.back()=='\r')s.pop_back();return s;}
    if(s.size()>=limit)throw std::runtime_error("Input line too long");
    s+=c;
  }
  if(allow_final_line&&in.eof()&&!in.bad()&&!s.empty()){if(s.back()=='\r')s.pop_back();return s;}
  throw std::runtime_error("Unexpected end of input");
}
static_assert(sizeof(float)==4&&std::numeric_limits<float>::is_iec559,"PLY requires IEEE binary32");
inline float readFloat(const unsigned char *b){
  const uint32_t bits=uint32_t(b[0])|(uint32_t(b[1])<<8)|(uint32_t(b[2])<<16)|(uint32_t(b[3])<<24);
  float f;std::memcpy(&f,&bits,4);return f;
}
inline void writeFloat(std::ostream &out,float f){
  uint32_t bits;std::memcpy(&bits,&f,4);
  const unsigned char b[]={static_cast<unsigned char>(bits),static_cast<unsigned char>(bits>>8),
    static_cast<unsigned char>(bits>>16),static_cast<unsigned char>(bits>>24)};
  out.write(reinterpret_cast<const char*>(b),4);
}
// Intentionally accept only the known viewer binary XYZRGB schema; do not
// accidentally interpret a differently scaled third-party mesh as meters.
inline std::vector<Sample> readViewerPly(std::istream &in){
  const auto expect=[&](const char *s){if(line(in,200)!=s)throw std::runtime_error("Unsupported viewer PLY header");};
  expect("ply");expect("format binary_little_endian 1.0");expect("comment units meters; Kinect depth camera coordinates");
  std::istringstream header(line(in,200));header.imbue(std::locale::classic());
  std::string element,vertex,extra;size_t count=0;
  if(!(header>>element>>vertex>>count)||element!="element"||vertex!="vertex"||
    count>max_frame_points||count==0||(header>>extra))throw std::runtime_error("Invalid PLY vertex count");
  expect("property float x");expect("property float y");expect("property float z");
  expect("property uchar red");expect("property uchar green");expect("property uchar blue");expect("end_header");
  std::vector<Sample> points;points.reserve(count);
  for(size_t i=0;i<count;++i){
    unsigned char b[15];
    if(!in.read(reinterpret_cast<char*>(b),sizeof(b)))throw std::runtime_error("Truncated PLY payload");
    points.push_back({{readFloat(b),readFloat(b+4),readFloat(b+8)},{b[12],b[13],b[14]}});
  }
  if(in.peek()!=std::char_traits<char>::eof()||in.bad())throw std::runtime_error("Unexpected PLY payload");
  return points;
}
struct FrameInput { std::filesystem::path path; unsigned view_id; AnchorTriplet anchors; };
struct Manifest { Fixture fixture; std::string side;std::vector<FrameInput> frames; };
inline Manifest readManifest(std::istream &in){
  if(line(in,100)!="CFSCAN 1")throw std::runtime_error("Unsupported scan manifest");
  Manifest m;
  {
    std::istringstream s(line(in,1024));s.imbue(std::locale::classic());auto &f=m.fixture;std::string extra;
    if(!(s>>m.side>>f.width_mm>>f.height_mm>>f.cell_mm>>f.baseline_x_mm>>f.baseline_y_mm>>
         f.baseline_tolerance_mm>>f.below_mm>>f.above_mm>>f.voxel_mm>>f.min_views>>f.coverage_target)||
       (s>>extra)||(m.side!="top"&&m.side!="bottom")||!valid(f))throw std::runtime_error("Invalid fixture parameters");
  }
  // Each line is a local file, a stable view ID, and three measured camera-space
  // anchor positions. Separate manifests for opposite faces prevent accidental
  // top/bottom duplication before board registration support is available.
  while(in.peek()!=std::char_traits<char>::eof()){
    auto row=line(in,16384,true);
    if(row.empty()||row.front()=='#')continue;
    if(m.frames.size()>=256)throw std::runtime_error("Frame count limit");
    std::istringstream s(row);s.imbue(std::locale::classic());
    std::string path,extra;FrameInput f{};auto &a=f.anchors;
    if(!(s>>std::quoted(path)>>f.view_id>>a.origin.x>>a.origin.y>>a.origin.z>>
         a.x_marker.x>>a.x_marker.y>>a.x_marker.z>>a.y_marker.x>>a.y_marker.y>>a.y_marker.z)||
       (s>>extra)||path.empty()||path.find('\0')!=std::string::npos||f.view_id>=64||!estimatePose(m.fixture,a))
      throw std::runtime_error("Invalid frame manifest row or fixture pose");
    f.path=std::filesystem::u8path(path);m.frames.push_back(std::move(f));
  }
  if(in.bad()||m.frames.empty())throw std::runtime_error("No usable frame inputs");
  return m;
}
inline bool writeCoverageCsv(std::ostream &out,const Session &s){
  out.imbue(std::locale::classic());out<<std::setprecision(8);
  out<<"x_mm,y_mm,observed_views,samples,min_height_mm,max_height_mm,status\n";
  for(size_t y=0;y<s.rows();++y)for(size_t x=0;x<s.cols();++x){
    const auto &c=s.cells()[y*s.cols()+x];
    out<<x*s.fixture().cell_mm<<','<<y*s.fixture().cell_mm<<','<<c.views()<<','<<c.samples<<',';
    if(c.samples)out<<c.min_height<<','<<c.max_height;
    else out<<',';
    out<<','<<(c.views()>=s.fixture().min_views?"multi_view":c.samples?"needs_view":"unobserved")<<'\n';
  }
  return bool(out);
}
// Standard 24-bit BMP for immediate offline operator feedback. Pixel (0,0)
// in fixture coordinates is the bottom-left of the displayed map.
inline bool writeCoverageBmp(std::ostream &out,const Session &s){
  const size_t scale=std::clamp(size_t(800)/std::max(s.cols(),s.rows()),size_t(1),size_t(16));
  const size_t width=s.cols()*scale,height=s.rows()*scale,stride=(width*3+3)&~size_t(3);
  const auto le=[&](uint32_t n,unsigned bytes){
    for(unsigned i=0;i<bytes;++i)out.put(static_cast<char>((n>>(8*i))&255));};
  out.put('B');out.put('M');le(uint32_t(54+stride*height),4);le(0,4);le(54,4);
  le(40,4);le(uint32_t(width),4);le(uint32_t(height),4);le(1,2);le(24,2);le(0,4);
  le(uint32_t(stride*height),4);le(0,4);le(0,4);le(0,4);le(0,4);
  std::vector<unsigned char> row(stride,0);
  for(size_t y=0;y<s.rows();++y){
    for(size_t x=0;x<s.cols();++x){
      const auto &cell=s.cells()[y*s.cols()+x];
      // BGR: green multi-view, amber observed, red missing. These encode
      // evidence coverage only, not guaranteed geometric validity.
      const std::array<unsigned char,3> bgr=cell.views()>=s.fixture().min_views?
        std::array<unsigned char,3>{75,175,45}:cell.samples?
        std::array<unsigned char,3>{30,185,245}:std::array<unsigned char,3>{60,60,215};
      for(size_t i=0;i<scale;++i)std::copy(bgr.begin(),bgr.end(),row.begin()+3*(x*scale+i));
    }
    for(size_t i=0;i<scale;++i)out.write(reinterpret_cast<const char*>(row.data()),std::streamsize(row.size()));
  }
  return bool(out);
}
inline bool writeRegisteredPly(std::ostream &out,const Session &s){
  out.imbue(std::locale::classic());
  out<<"ply\nformat binary_little_endian 1.0\ncomment units meters; ComponentFinder fixture coordinates; observed samples only\n"
     <<"element vertex "<<s.cloud().size()<<"\nproperty float x\nproperty float y\nproperty float z\n"
     <<"property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
  for(const auto &entry:s.cloud()){
    const auto &p=entry.second;
    writeFloat(out,float(p.position.x/1000));writeFloat(out,float(p.position.y/1000));writeFloat(out,float(p.position.z/1000));
    out.write(reinterpret_cast<const char*>(p.rgb.data()),3);
  }
  return bool(out);
}
inline bool writeSummary(std::ostream &out,const Session &s,const std::string &side){
  if(side!="top"&&side!="bottom")return false;
  const auto c=s.coverage();
  out.imbue(std::locale::classic());out<<std::setprecision(8)<<std::boolalpha;
  out<<"{\n  \"schema\": 1,\n  \"side\": \""<<side<<"\",\n  \"cells\": "<<c.cells
     <<",\n  \"observed_cells\": "<<c.observed_cells<<",\n  \"multi_view_cells\": "<<c.reviewed_cells
     <<",\n  \"observed_fraction\": "<<c.observedFraction()<<",\n  \"multi_view_fraction\": "<<c.reviewedFraction()
     <<",\n  \"planar_coverage_target_met\": "<<c.target_met
     <<",\n  \"accepted_frames\": "<<s.acceptedFrames()<<",\n  \"registered_voxels\": "<<s.cloud().size()
     <<",\n  \"voxel_budget\": "<<s.voxelLimit()
     <<",\n  \"processed_samples\": "<<s.processedSamples()<<",\n  \"accepted_samples\": "<<s.acceptedSamples()
     <<",\n  \"cloud_limit_reached\": "<<s.cloudLimited()
     <<",\n  \"geometry_complete\": false,\n  \"bom_complete\": false\n}\n";
  return bool(out);
}
} // namespace component_finder::scan
