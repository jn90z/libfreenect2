#pragma once
// Camera-independent inspection records. Measurements are planar estimates,
// not metrology. A component is an identity with one or more observations.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <istream>
#include <ostream>
#include <locale>
#include <sstream>
#include <string>
#include <vector>
#include <optional>
#include <utility>
#include <functional>

namespace component_finder {
constexpr int max_dimension = 20000;
constexpr size_t max_images = 512, max_components = 10000, max_observations = 128;
constexpr size_t max_text = 4096, max_project_bytes = 16 * 1024 * 1024;
enum class Side { top, bottom };
struct Image { std::string path; int width = 0, height = 0; Side side = Side::top; double mm_per_pixel = 0; };
struct Box { int x = 0, y = 0, w = 0, h = 0; };
struct Observation { size_t image = 0; Box box; };
struct Component {
  std::string refdes, kind, marking, mpn, manufacturer, notes;
  bool verified = false;
  std::vector<Observation> observations;
};
struct Project { std::vector<Image> images; std::vector<Component> components; };

inline bool textOk(const std::string &s) {
  return s.size() <= max_text && s.find_first_of("\r\n\0", 0, 3) == std::string::npos;
}
inline bool validImage(const Image &i) {
  return !i.path.empty() && textOk(i.path) && i.width > 0 && i.height > 0 &&
      i.width <= max_dimension && i.height <= max_dimension &&
      uint64_t(i.width) * i.height <= 100000000 &&
      (i.side == Side::top || i.side == Side::bottom) &&
      std::isfinite(i.mm_per_pixel) && i.mm_per_pixel >= 0 && i.mm_per_pixel <= 100;
}
inline bool validBox(const Image &i, const Box &b) {
  return b.x >= 0 && b.y >= 0 && b.w > 0 && b.h > 0 &&
      b.x < i.width && b.y < i.height && b.w <= i.width-b.x && b.h <= i.height-b.y;
}
inline bool validObservation(const Project &p, const Observation &o) {
  return o.image < p.images.size() && validBox(p.images[o.image], o.box);
}
inline bool addObservation(Project &p, size_t component, Observation o) {
  if (component >= p.components.size() || !validObservation(p,o)) return false;
  auto &v = p.components[component].observations;
  if (v.size() >= max_observations) return false;
  for (const auto &e : v) {
    if (p.images[e.image].side != p.images[o.image].side) return false;
    if (e.image == o.image && e.box.x == o.box.x && e.box.y == o.box.y &&
        e.box.w == o.box.w && e.box.h == o.box.h) return false;
  }
  v.push_back(o);
  return true;
}
inline bool calibrate(Image &i, double pixels, double mm) {
  if (!std::isfinite(pixels) || !std::isfinite(mm) || pixels < 2 || mm <= 0 ||
      mm/pixels > 100 || mm/pixels <= 0) return false;
  i.mm_per_pixel = mm/pixels;
  return true;
}
struct Dimensions { double length, width; };
inline std::optional<Dimensions> dimensions(const Project &p, const Observation &o) {
  if (!validObservation(p,o)) return {};
  const auto scale = p.images[o.image].mm_per_pixel;
  if (scale <= 0) return {};
  return Dimensions{std::max(o.box.w,o.box.h)*scale, std::min(o.box.w,o.box.h)*scale};
}
// Only suggest common imperial chip-passive sizes for a user-classified passive.
// Bounding rectangles are not reliable for angled parts or leaded packages.
inline std::string packageHint(Dimensions d) {
  struct Nominal { const char *name; double l,w; };
  constexpr Nominal sizes[] = {{"0201",.6,.3},{"0402",1,.5},{"0603",1.6,.8},
    {"0805",2,1.25},{"1206",3.2,1.6},{"1210",3.2,2.5},{"2010",5,2.5},{"2512",6.3,3.2}};
  double best=1; std::string name;
  for (const auto &s : sizes) {
    const double dl=std::abs(d.length-s.l)/s.l, dw=std::abs(d.width-s.w)/s.w;
    if (dl <= .20 && dw <= .20 && dl+dw < best) { best=dl+dw; name=s.name; }
  }
  return name;
}
inline std::optional<double> resistorOhms(std::string code) {
  // Standard 3/4-digit codes and explicit decimal R notation only.
  // EIA-96 and short semiconductor codes are intentionally not inferred.
  if (code.empty() || code.size()>5) return {};
  auto r=code.find_first_of("Rr");
  if (r!=std::string::npos) {
    if (code.find_first_of("Rr",r+1)!=std::string::npos) return {};
    bool digit=false; double v=0, place=.1;
    for (size_t n=0;n<code.size();++n) {
      if(n==r) continue;
      if(code[n]<'0'||code[n]>'9') return {};
      digit=true;
      if(n<r) v=v*10+(code[n]-'0');
      else { v+=(code[n]-'0')*place; place*=.1; }
    }
    return digit ? std::optional<double>(v) : std::nullopt;
  }
  if(code.size()!=3 && code.size()!=4) return {};
  double v=0;
  for(char c:code) if(c<'0'||c>'9') return {};
  for(size_t n=0;n+1<code.size();++n) v=v*10+(code[n]-'0');
  return v*std::pow(10.0,code.back()-'0');
}
inline bool validProject(const Project &p) {
  if(p.images.size()>max_images || p.components.size()>max_components) return false;
  for(const auto &i:p.images) if(!validImage(i)) return false;
  for(const auto &c:p.components) {
    if(!textOk(c.refdes)||!textOk(c.kind)||!textOk(c.marking)||!textOk(c.mpn)||
        !textOk(c.manufacturer)||!textOk(c.notes)||(c.verified&&(c.mpn.empty()||c.manufacturer.empty()))||
        c.observations.empty()||c.observations.size()>max_observations) return false;
    if(!validObservation(p,c.observations.front())) return false;
    for(const auto &o:c.observations)
      if(!validObservation(p,o)||p.images[o.image].side!=p.images[c.observations.front().image].side) return false;
  }
  return true;
}
inline bool saveProject(std::ostream &out,const Project &p) {
  if(!validProject(p)) return false;
  out.imbue(std::locale::classic());
  out<<"CFPROJECT 1\n"<<p.images.size()<<' '<<p.components.size()<<'\n'<<std::setprecision(17);
  for(const auto &i:p.images) out<<std::quoted(i.path)<<' '<<i.width<<' '<<i.height<<' '<<int(i.side)<<' '<<i.mm_per_pixel<<'\n';
  for(const auto &c:p.components) {
    out<<std::quoted(c.refdes)<<' '<<std::quoted(c.kind)<<' '<<std::quoted(c.marking)<<' '
      <<std::quoted(c.mpn)<<' '<<std::quoted(c.manufacturer)<<' '<<std::quoted(c.notes)<<' '
      <<int(c.verified)<<' '<<c.observations.size()<<'\n';
    for(const auto &o:c.observations) out<<o.image<<' '<<o.box.x<<' '<<o.box.y<<' '<<o.box.w<<' '<<o.box.h<<'\n';
  }
  return bool(out);
}
inline bool loadProject(std::istream &source,Project &result) {
  // Cap the entire input before extraction; never allocate from an unchecked count.
  std::string data; char ch;
  while(source.get(ch)) { if(data.size()==max_project_bytes) return false; data+=ch; }
  if(!source.eof()||source.bad()) return false;
  std::istringstream in(data); in.imbue(std::locale::classic());
  std::string magic; unsigned version; size_t ni,nc;
  if(!(in>>magic>>version>>ni>>nc)||magic!="CFPROJECT"||version!=1||ni>max_images||nc>max_components) return false;
  Project p;
  for(size_t k=0;k<ni;++k) {
    Image i; int side;
    if(!(in>>std::quoted(i.path)>>i.width>>i.height>>side>>i.mm_per_pixel)||(side!=0&&side!=1)) return false;
    i.side=static_cast<Side>(side);
    if(!validImage(i)) return false;
    p.images.push_back(std::move(i));
  }
  for(size_t k=0;k<nc;++k) {
    Component c; int verified; size_t n;
    if(!(in>>std::quoted(c.refdes)>>std::quoted(c.kind)>>std::quoted(c.marking)>>std::quoted(c.mpn)>>
        std::quoted(c.manufacturer)>>std::quoted(c.notes)>>verified>>n)||(verified!=0&&verified!=1)||!n||n>max_observations) return false;
    c.verified=verified!=0; p.components.push_back(std::move(c));
    for(size_t j=0;j<n;++j) {
      Observation o;
      if(!(in>>o.image>>o.box.x>>o.box.y>>o.box.w>>o.box.h)||!addObservation(p,k,o)) return false;
    }
  }
  in>>std::ws;
  if(!in.eof()||!validProject(p)) return false;
  result=std::move(p); return true;
}
inline std::string csvCell(std::string s) {
  // Prevent spreadsheet formula execution from user or future OCR text.
  auto first=s.find_first_not_of(" \t");
  if(first!=std::string::npos && std::string("=+-@").find(s[first])!=std::string::npos) s.insert(s.begin(),'\'');
  std::string q="\""; for(char c:s) { if(c=='"') q+='"'; q+=c; } return q+'"';
}
inline std::string number(double d) { std::ostringstream out; out.imbue(std::locale::classic()); out<<std::setprecision(8)<<d; return out.str(); }
inline bool exportBom(std::ostream &out,const Project &p,
    const std::function<std::string(Dimensions,const std::string&)> &catalogHint = {}) {
  if(!validProject(p)) return false;
  out<<"Component ID,Reference,Side,Quantity,Type,Marking,Manufacturer,MPN,Identification,Length mm,Width mm,Package hint,Resistor ohms hint,Observations,Notes\r\n";
  for(size_t k=0;k<p.components.size();++k) {
    const auto &c=p.components[k];
    // Prefer the largest calibrated crop by pixel area; evidence remains in the project.
    const Observation *best=nullptr;
    for(const auto &o:c.observations) if(dimensions(p,o)&&(!best||uint64_t(o.box.w)*o.box.h>uint64_t(best->box.w)*best->box.h)) best=&o;
    auto d=best?dimensions(p,*best):std::nullopt;
    const bool passive=c.kind=="Resistor"||c.kind=="Capacitor";
    auto ohms=c.kind=="Resistor"?resistorOhms(c.marking):std::nullopt;
    out<<k+1<<','<<csvCell(c.refdes)<<','<<(p.images[c.observations.front().image].side==Side::top?"Top":"Bottom")
       <<",1,"<<csvCell(c.kind)<<','<<csvCell(c.marking)<<','<<csvCell(c.manufacturer)<<','<<csvCell(c.mpn)<<','
       <<(c.verified?"Verified by user":c.mpn.empty()?"Unknown":"Candidate")<<','
       <<(d?number(d->length):"")<<','<<(d?number(d->width):"")<<','<<csvCell(d?(catalogHint?catalogHint(*d,c.kind):passive?packageHint(*d):""):"")<<','
       <<(ohms?number(*ohms):"")<<','<<c.observations.size()<<','<<csvCell(c.notes)<<"\r\n";
  }
  return bool(out);
}
} // namespace component_finder
