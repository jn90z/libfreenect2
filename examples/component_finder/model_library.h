#pragma once
// Geometry evidence and model metadata are deliberately independent of the camera.
// A CAD file is a reference, not a verified installed part.
#include "project.h"
#include <limits>
namespace component_finder {
struct ModelReference {
  std::string label, kind, manufacturer, mpn, path, source, package;
  double length=0,width=0,height=0,pitch=0;
  int pins=0;
};
struct ModelEvidence {
  std::vector<Dimensions> views; // calibrated, approximately orthographic bounds
  double height=0,pitch=0; // zero = not measured
  int pins=0; // zero = unknown
};
struct ModelCandidate { ModelReference model; double error=0; };
inline bool validModel(const ModelReference &m) {
  const auto label=[](const std::string &s){return textOk(s)&&s.find('\t')==std::string::npos;};
  const auto numeric=[](double x){return std::isfinite(x)&&x>=0&&x<=1000;};
  return !m.label.empty()&&!m.path.empty()&&!m.source.empty()&&label(m.label)&&label(m.kind)&&
    label(m.manufacturer)&&label(m.mpn)&&label(m.path)&&label(m.source)&&label(m.package)&&
    numeric(m.length)&&numeric(m.width)&&numeric(m.height)&&numeric(m.pitch)&&m.pins>=0&&m.pins<=10000&&
    ((m.length==0&&m.width==0)||(m.length>=m.width&&m.width>0));
}
inline std::optional<double> modelError(const ModelReference &m,const ModelEvidence &e) {
  if(!validModel(m)||e.views.empty()||m.width<=0)return {};
  double error=0;size_t count=0;
  // Each new independently calibrated view participates. A conflicting view
  // removes the candidate rather than silently hiding uncertainty.
  for(auto d:e.views) {
    if(!std::isfinite(d.length)||!std::isfinite(d.width)||d.width<=0||d.length<d.width)return {};
    const double a=std::abs(d.length-m.length)/m.length,b=std::abs(d.width-m.width)/m.width;
    if(a>.25||b>.25)return {};
    error+=a+b; count+=2;
  }
  const auto compare=[&](double measured,double reference,double tolerance){
    if(!std::isfinite(measured)||measured<0)return false;
    if(measured==0)return true;
    if(reference==0){error+=tolerance;++count;return true;} // unknown is not a match
    const double delta=std::abs(measured-reference)/reference;
    if(delta>tolerance)return false;
    error+=delta;++count;return true;
  };
  if(!compare(e.height,m.height,.25)||!compare(e.pitch,m.pitch,.15)||e.pins<0)return {};
  if(e.pins>0) {
    if(m.pins>0&&e.pins!=m.pins)return {};
    error+=m.pins==0?.25:0;++count;
  }
  return error/double(count);
}
inline ModelEvidence componentEvidence(const Project &p,const Component &c) {
  ModelEvidence e;
  for(const auto &o:c.observations)if(auto d=dimensions(p,o))e.views.push_back(*d);
  return e;
}
} // namespace component_finder
