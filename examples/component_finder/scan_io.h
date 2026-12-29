#pragma once
// Bounded adapters for the existing KinectV2Viewer PLY format and a small,
// versioned local scan manifest. No camera or Open3D dependency in the core.
#include "pose_tracking.h"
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
// Shared numeric contract for legacy manifests and reusable fixture profiles.
inline bool readFixtureFields(std::istream &s,Fixture &f){
  return bool(s>>f.width_mm>>f.height_mm>>f.cell_mm>>f.baseline_x_mm>>f.baseline_y_mm>>
      f.baseline_tolerance_mm>>f.below_mm>>f.above_mm>>f.voxel_mm>>f.min_views>>f.coverage_target)&&valid(f);
}
inline FixtureProfile readFixtureProfile(std::istream &in){
  const auto version=line(in,100);
  if(version!="CFFIXTURE 1"&&version!="CFFIXTURE 2")throw std::runtime_error("Unsupported fixture profile");
  FixtureProfile p;std::string extra;
  std::istringstream identity(line(in,256));identity.imbue(std::locale::classic());
  if(!(identity>>p.id>>p.revision>>p.board_plane_offset_mm)||
     (version=="CFFIXTURE 2"&&!(identity>>p.roi_x_mm>>p.roi_y_mm))||(identity>>extra))
    throw std::runtime_error("Invalid fixture identity");
  std::istringstream fields(line(in,1024));fields.imbue(std::locale::classic());
  if(!readFixtureFields(fields,p.fixture)||(fields>>extra))throw std::runtime_error("Invalid fixture dimensions");
  std::istringstream count_line(line(in,100,true));count_line.imbue(std::locale::classic());
  size_t count=0;
  if(!(count_line>>count)||count>64||(count_line>>extra))throw std::runtime_error("Invalid gauge marker count");
  for(size_t i=0;i<count;++i){
    std::istringstream row(line(in,256,true));row.imbue(std::locale::classic());GaugeMarker m;
    if(!(row>>m.id>>m.x_mm>>m.y_mm>>m.size_mm)||(row>>extra))throw std::runtime_error("Invalid gauge marker");
    p.markers.push_back(m);
  }
  if(in.peek()!=std::char_traits<char>::eof()||in.bad()||!valid(p))
    throw std::runtime_error("Invalid fixture profile or trailing data");
  return p;
}
inline bool writeFixtureProfile(std::ostream &out,const FixtureProfile &p){
  if(!valid(p))return false;
  const auto &f=p.fixture;
  out.imbue(std::locale::classic());out<<std::setprecision(std::numeric_limits<double>::max_digits10);
  out<<"CFFIXTURE 2\n"<<p.id<<' '<<p.revision<<' '<<p.board_plane_offset_mm<<' '<<p.roi_x_mm<<' '<<p.roi_y_mm<<'\n'
     <<f.width_mm<<' '<<f.height_mm<<' '<<f.cell_mm<<' '<<f.baseline_x_mm<<' '<<f.baseline_y_mm<<' '
     <<f.baseline_tolerance_mm<<' '<<f.below_mm<<' '<<f.above_mm<<' '<<f.voxel_mm<<' '<<f.min_views<<' '
     <<f.coverage_target<<'\n'<<p.markers.size()<<'\n';
  for(const auto &m:p.markers)out<<m.id<<' '<<m.x_mm<<' '<<m.y_mm<<' '<<m.size_mm<<'\n';
  return bool(out);
}
struct FrameInput { std::filesystem::path path; unsigned view_id; AnchorTriplet anchors; };
struct PoseEvent { size_t input_index,marker_count;TrackingResult result; };
struct Manifest { Fixture fixture; std::string side;std::vector<FrameInput> frames;
  std::optional<FixtureProfile> profile;std::vector<PoseEvent> pose_events; };
inline Manifest readManifest(std::istream &in,const std::filesystem::path &base={}){
  const auto version=line(in,100);
  if(version!="CFSCAN 1"&&version!="CFSCAN 2"&&version!="CFSCAN 3")throw std::runtime_error("Unsupported scan manifest");
  Manifest m;
  {
    std::istringstream s(line(in,16384));s.imbue(std::locale::classic());std::string extra;
    if(!(s>>m.side)||(m.side!="top"&&m.side!="bottom"))throw std::runtime_error("Invalid scan side");
    if(version=="CFSCAN 1"){
      if(!readFixtureFields(s,m.fixture)||(s>>extra))throw std::runtime_error("Invalid fixture parameters");
    }else{
      std::string path;
      if(!(s>>std::quoted(path))||path.empty()||path.find('\0')!=std::string::npos||(s>>extra))
        throw std::runtime_error("Invalid fixture profile path");
      std::ifstream profile(base/std::filesystem::u8path(path),std::ios::binary);
      if(!profile)throw std::runtime_error("Cannot read fixture profile");
      m.profile=readFixtureProfile(profile);m.fixture=m.profile->fixture;
    }
  }
  std::optional<PoseTracker> tracker;
  if(version=="CFSCAN 3")tracker.emplace(*m.profile);
  size_t input_index=0;
  // Legacy rows contain a local file, a stable view ID, and three measured camera-space
  // anchor positions. Separate manifests for opposite faces prevent accidental
  // top/bottom duplication before board registration support is available.
  while(in.peek()!=std::char_traits<char>::eof()){
    auto row=line(in,16384,true);
    if(row.empty()||row.front()=='#')continue;
    if(input_index>=256)throw std::runtime_error("Frame count limit");
    std::istringstream s(row);s.imbue(std::locale::classic());
    std::string path,extra;FrameInput f{};auto &a=f.anchors;
    ++input_index;
    if(!(s>>std::quoted(path))||path.empty()||path.find('\0')!=std::string::npos)
      throw std::runtime_error("Invalid frame path");
    if(tracker){
      size_t count=0;
      if(!(s>>count)||count>64)throw std::runtime_error("Invalid marker observation count");
      std::vector<MarkerObservation> observations;observations.reserve(count);
      for(size_t i=0;i<count;++i){
        MarkerObservation o{};
        if(!(s>>o.id>>o.camera_m.x>>o.camera_m.y>>o.camera_m.z))
          throw std::runtime_error("Malformed marker observation");
        observations.push_back(o);
      }
      if(s>>extra)throw std::runtime_error("Unexpected marker observation fields");
      auto result=tracker->update(observations);
      m.pose_events.push_back({input_index,count,result});
      // Tracking loss is explicit evidence, not an invented pose. No file
      // decode or integration for a pose-rejected input.
      if(!result.pose)continue;
      a=result.pose->anchors;f.view_id=result.view_id;
    }else{
      if(!(s>>f.view_id>>a.origin.x>>a.origin.y>>a.origin.z>>
           a.x_marker.x>>a.x_marker.y>>a.x_marker.z>>a.y_marker.x>>a.y_marker.y>>a.y_marker.z)||
         (s>>extra)||f.view_id>=64||!estimatePose(m.fixture,a))
        throw std::runtime_error("Invalid frame manifest row or fixture pose");
      if(m.profile){
        auto adjusted=boardAnchors(*m.profile,a);
        if(!adjusted)throw std::runtime_error("Invalid board plane offset for measured pose");
        a=*adjusted;
      }
    }
    f.path=std::filesystem::u8path(path);m.frames.push_back(std::move(f));
  }
  if(in.bad()||m.frames.empty())throw std::runtime_error("No usable frame inputs");
  return m;
}
inline bool writePoseEvents(std::ostream &out,const Manifest &m){
  out.imbue(std::locale::classic());out<<std::setprecision(8);
  out<<"input_index,marker_count,state,view_id,rms_mm,max_error_mm,used_markers,excluded_marker_id,excluded_error_mm\n";
  for(const auto &e:m.pose_events){
    out<<e.input_index<<','<<e.marker_count<<','<<trackingName(e.result.state)<<',';
    if(e.result.pose)out<<e.result.view_id<<','<<e.result.pose->rms_mm<<','<<e.result.pose->max_error_mm;
    else out<<",,";
    writeMarkerPoseAudit(out,e.result.pose);
    out<<'\n';
  }
  return bool(out);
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
inline bool writeSummary(std::ostream &out,const Session &s,const std::string &side,const FixtureProfile *profile=nullptr){
  if((side!="top"&&side!="bottom")||(profile&&!valid(*profile)))return false;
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
     ;
  if(profile)out<<",\n  \"fixture_id\": \""<<profile->id<<"\",\n  \"fixture_revision\": "<<profile->revision
    <<",\n  \"board_plane_offset_mm\": "<<profile->board_plane_offset_mm
    <<",\n  \"roi_x_mm\": "<<profile->roi_x_mm<<",\n  \"roi_y_mm\": "<<profile->roi_y_mm;
  out<<",\n  \"geometry_complete\": false,\n  \"bom_complete\": false\n}\n";
  return bool(out);
}
} // namespace component_finder::scan
