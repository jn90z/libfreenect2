#pragma once
// Private lossless rectified-frame archive. Explicit little-endian binary32
// depth and packed RGB, per-frame CRC32 and profile checksums. The completion
// marker is committed last; an interrupted/incomplete archive is not replayable
// by this reader. CRC detects accidental corruption, not malicious alteration.
#include "live_scan.h"
#include "camera_io.h"

namespace component_finder::scan {
constexpr uint64_t keyframe_bytes=8+32+8*live_pixels+4;
constexpr uint64_t archive_free_reserve=256ull*1024*1024;
inline uint32_t archiveCrc(const uint8_t *bytes,size_t count){
  static const auto table=[]{
    std::array<uint32_t,256> t{};
    for(uint32_t i=0;i<256;++i){
      uint32_t c=i;for(unsigned b=0;b<8;++b)c=(c>>1)^((c&1)?0xedb88320u:0u);t[i]=c;
    }return t;
  }();
  uint32_t c=0xffffffffu;
  for(size_t i=0;i<count;++i)c=table[(c^bytes[i])&255]^(c>>8);
  return c^0xffffffffu;
}
inline uint32_t archiveCrc(const std::string &s){
  return archiveCrc(reinterpret_cast<const uint8_t*>(s.data()),s.size());
}
inline void appendLE(std::vector<uint8_t> &b,uint64_t n,unsigned bytes){
  for(unsigned i=0;i<bytes;++i)b.push_back(uint8_t(n>>(8*i)));
}
inline uint64_t takeLE(const std::vector<uint8_t> &b,size_t &at,unsigned bytes){
  if(at>b.size()||bytes>b.size()-at)throw std::runtime_error("Truncated keyframe");
  uint64_t n=0;for(unsigned i=0;i<bytes;++i)n|=uint64_t(b[at++])<<(8*i);return n;
}
inline std::vector<uint8_t> encodeKeyframe(const RegisteredFrame &f){
  if(!validFrame(f))throw std::invalid_argument("Invalid keyframe");
  std::vector<uint8_t> bytes;bytes.reserve(size_t(keyframe_bytes));
  const std::string magic="CFKEYFR1";bytes.insert(bytes.end(),magic.begin(),magic.end());
  const auto &id=f.identity;
  appendLE(bytes,id.index,8);appendLE(bytes,id.host_us,8);
  appendLE(bytes,id.color_sequence,4);appendLE(bytes,id.depth_sequence,4);
  appendLE(bytes,id.color_ticks,4);appendLE(bytes,id.depth_ticks,4);
  for(const float &z:f.depth_mm){uint32_t bits;std::memcpy(&bits,&z,4);appendLE(bytes,bits,4);}
  for(uint32_t rgb:f.rgb)appendLE(bytes,rgb,4);
  appendLE(bytes,archiveCrc(bytes.data(),bytes.size()),4);return bytes;
}
inline RegisteredFrame decodeKeyframe(const std::vector<uint8_t> &bytes){
  const std::string magic="CFKEYFR1";
  if(bytes.size()!=keyframe_bytes||!std::equal(magic.begin(),magic.end(),bytes.begin()))
    throw std::runtime_error("Invalid keyframe size or version");
  size_t tail=bytes.size()-4;
  if(takeLE(bytes,tail,4)!=archiveCrc(bytes.data(),bytes.size()-4))throw std::runtime_error("Keyframe checksum mismatch");
  size_t at=8;RegisteredFrame f;
  f.identity.index=takeLE(bytes,at,8);f.identity.host_us=takeLE(bytes,at,8);
  f.identity.color_sequence=uint32_t(takeLE(bytes,at,4));f.identity.depth_sequence=uint32_t(takeLE(bytes,at,4));
  f.identity.color_ticks=uint32_t(takeLE(bytes,at,4));f.identity.depth_ticks=uint32_t(takeLE(bytes,at,4));
  f.depth_mm.resize(live_pixels);f.rgb.resize(live_pixels);
  for(float &z:f.depth_mm){const uint32_t bits=uint32_t(takeLE(bytes,at,4));std::memcpy(&z,&bits,4);}
  for(auto &rgb:f.rgb)rgb=uint32_t(takeLE(bytes,at,4));
  if(!validFrame(f)||at!=bytes.size()-4)throw std::runtime_error("Invalid keyframe fields");
  return f;
}
inline std::string archiveText(const std::filesystem::path &p){
  std::ifstream in(p,std::ios::binary);
  if(!in)throw std::runtime_error("Cannot open archive metadata");
  std::string s;char ch;
  while(in.get(ch)){if(s.size()>=65536)throw std::runtime_error("Archive metadata too large");s+=ch;}
  if(!in.eof()||in.bad())throw std::runtime_error("Cannot read archive metadata");
  return s;
}
inline void archiveWrite(const std::filesystem::path &path,const char *data,size_t len){
  // Write to a fresh temporary file, close and rename in the same directory.
  // Not a power-loss/fsync guarantee; incomplete archives fail replay.
  auto temp=path;temp+=".tmp";
  if(std::filesystem::exists(path)||std::filesystem::exists(temp))throw std::runtime_error("Archive file already exists");
  std::ofstream out(temp,std::ios::binary);
  if(!out||!out.write(data,std::streamsize(len)))throw std::runtime_error("Cannot write archive");
  out.close();if(!out)throw std::runtime_error("Cannot close archive");
  std::filesystem::rename(temp,path);
}
inline void archiveWrite(const std::filesystem::path &path,const std::string &s){archiveWrite(path,s.data(),s.size());}
inline std::string keyframeName(size_t i){return "frame-"+std::to_string(i)+".cfk";}
inline bool validStopReason(const std::string &s){
  return s=="duration"||s=="operator_stop"||s=="capture_timeout"||s=="archive_limit";
}
class KeyframeWriter {
  std::filesystem::path path_;
  size_t limit_,count_=0;
  uint32_t camera_crc_=0,fixture_crc_=0;
  uint64_t last_index_=0,last_host_us_=0;
  bool complete_=false,failed_=false;
public:
  KeyframeWriter(std::filesystem::path path,const FixtureProfile &fixture,const CameraProfile &camera,size_t limit)
    :path_(std::move(path)),limit_(limit){
    if(!validLiveCamera(camera)||!valid(fixture)||fixture.markers.size()<3||!limit||limit>max_live_submissions)
      throw std::invalid_argument("Invalid archive configuration");
    std::ostringstream c,f;
    if(!writeCameraProfile(c,camera)||!writeFixtureProfile(f,fixture))throw std::runtime_error("Cannot serialize archive profiles");
    if(!std::filesystem::create_directory(path_))throw std::runtime_error("Archive folder already exists");
    const auto cs=c.str(),fs=f.str();camera_crc_=archiveCrc(cs);fixture_crc_=archiveCrc(fs);
    archiveWrite(path_/"camera.cfcamera",cs);archiveWrite(path_/"fixture.cffixture",fs);
  }
  KeyframeWriter(const KeyframeWriter&)=delete;
  KeyframeWriter &operator=(const KeyframeWriter&)=delete;
  void append(const RegisteredFrame &frame){
    if(complete_||failed_||count_>=limit_)throw std::logic_error("Archive closed/full");
    try{
      if(frame.identity.index<=last_index_||frame.identity.host_us<last_host_us_)throw std::invalid_argument("Nonmonotonic keyframe");
      const auto available=std::filesystem::space(path_).available;
      if(available==std::uintmax_t(-1)||available<archive_free_reserve+keyframe_bytes)
        throw std::runtime_error("Insufficient free disk space for keyframe");
      const auto bytes=encodeKeyframe(frame);
      archiveWrite(path_/keyframeName(count_+1),reinterpret_cast<const char*>(bytes.data()),bytes.size());
      ++count_;last_index_=frame.identity.index;last_host_us_=frame.identity.host_us;
    }catch(...){failed_=true;throw;}
  }
  size_t count()const{return count_;}
  size_t limit()const{return limit_;}
  void finalize(const std::string &side,const std::string &reason){
    if(complete_||failed_||(side!="top"&&side!="bottom")||!validStopReason(reason))
      throw std::logic_error("Invalid archive finalization");
    std::ostringstream text;text.imbue(std::locale::classic());
    text<<"CFARCHIVE 1\n"<<side<<' '<<reason<<' '<<count_<<' '<<uint64_t(count_)*keyframe_bytes
      <<' '<<camera_crc_<<' '<<fixture_crc_<<'\n';
    try{archiveWrite(path_/"complete.txt",text.str());complete_=true;}
    catch(...){failed_=true;throw;}
  }
};
class KeyframeReader {
  std::filesystem::path path_;
  size_t count_=0,next_=0;
  uint64_t last_index_=0,last_host_us_=0;
  CameraProfile camera_;
  FixtureProfile fixture_;
  std::string side_,reason_;
  bool failed_=false;
  uint32_t last_crc_=0;
  RegisteredFrame load(size_t ordinal,uint32_t &crc)const{
    std::ifstream in(path_/keyframeName(ordinal),std::ios::binary);
    std::vector<uint8_t> bytes(size_t(keyframe_bytes),0);
    if(!in.read(reinterpret_cast<char*>(bytes.data()),std::streamsize(bytes.size()))||
       in.peek()!=std::char_traits<char>::eof()||in.bad())
      throw std::runtime_error("Missing/truncated/extended archive keyframe");
    auto frame=decodeKeyframe(bytes);
    size_t tail=bytes.size()-4;
    crc=uint32_t(takeLE(bytes,tail,4));
    return frame;
  }
public:
  explicit KeyframeReader(std::filesystem::path path):path_(std::move(path)){
    std::istringstream meta(archiveText(path_/"complete.txt"));
    if(line(meta,100)!="CFARCHIVE 1")throw std::runtime_error("Incomplete or unsupported archive");
    std::istringstream fields(line(meta,200));fields.imbue(std::locale::classic());
    uint64_t bytes=0;uint32_t cc=0,fc=0;std::string extra;
    if(!(fields>>side_>>reason_>>count_>>bytes>>cc>>fc)||(fields>>extra)||
       (side_!="top"&&side_!="bottom")||!validStopReason(reason_)||count_>max_live_submissions||
       bytes!=uint64_t(count_)*keyframe_bytes||meta.peek()!=std::char_traits<char>::eof())
      throw std::runtime_error("Invalid archive completion metadata");
    const auto c=archiveText(path_/"camera.cfcamera"),f=archiveText(path_/"fixture.cffixture");
    if(archiveCrc(c)!=cc||archiveCrc(f)!=fc)throw std::runtime_error("Archive profile checksum mismatch");
    std::istringstream ci(c),fi(f);camera_=readCameraProfile(ci);fixture_=readFixtureProfile(fi);
    if(!validLiveCamera(camera_)||fixture_.markers.size()<3)throw std::runtime_error("Invalid archive profiles");
  }
  const CameraProfile &camera()const{return camera_;}
  const FixtureProfile &fixture()const{return fixture_;}
  const std::string &side()const{return side_;}
  const std::string &reason()const{return reason_;}
  size_t count()const{return count_;}
  bool hasNext()const{return !failed_&&next_<count_;}
  uint32_t lastFrameCrc()const{
    if(failed_||!next_)throw std::logic_error("No verified keyframe checksum");
    return last_crc_;
  }
  // Random re-read is permitted only after the complete ordered pass verified
  // all archive frames. The caller supplies that pass's CRC and sensor index,
  // preventing accidental evidence replacement from reusing a stale pose.
  RegisteredFrame reread(size_t ordinal,uint32_t expected_crc,uint64_t expected_index)const{
    if(failed_||next_!=count_||!ordinal||ordinal>count_)
      throw std::logic_error("Reread requires a fully verified archive");
    uint32_t crc=0;
    auto frame=load(ordinal,crc);
    if(crc!=expected_crc||frame.identity.index!=expected_index)
      throw std::runtime_error("Archive evidence changed since selection");
    return frame;
  }
  RegisteredFrame next(){
    if(!hasNext())throw std::logic_error("No remaining keyframe");
    try{
      auto frame=load(next_+1,last_crc_);
      if(frame.identity.index<=last_index_||frame.identity.host_us<last_host_us_)throw std::runtime_error("Nonmonotonic archive");
      ++next_;last_index_=frame.identity.index;last_host_us_=frame.identity.host_us;return frame;
    }catch(...){failed_=true;throw;}
  }
};
} // namespace component_finder::scan
