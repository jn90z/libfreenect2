#include "component_finder/model_library.h"
#include <iostream>
#include <stdexcept>
using namespace component_finder;
static void check(bool valid,const char *message){if(!valid)throw std::runtime_error(message);}
int main(){
  try {
    ModelReference a{"A","Connector","Vendor A","A1","A.step","Fixture","2-pin",20,8,10,5,2};
    ModelReference b{"B","Connector","Vendor B","B1","B.step","Fixture","3-pin",20,8,15,3,3};
    ModelEvidence e{{{20,8}},0,0,0};
    check(modelError(a,e)==modelError(b,e)&&modelError(a,e).has_value(),"geometry ambiguity");
    e.height=10;e.pins=2;e.pitch=5;
    check(modelError(a,e).has_value()&&!modelError(b,e),"additional evidence narrows");
    auto unknown=a;unknown.height=unknown.pitch=0;unknown.pins=0;
    check(modelError(unknown,e)>modelError(a,e),"missing evidence must not outrank known match");
    e.views.push_back({40,20});
    check(!modelError(a,e),"contradictory view");
    e.views.pop_back();e.height=std::numeric_limits<double>::quiet_NaN();
    check(!modelError(a,e),"invalid evidence");
    Project p;
    p.images.push_back({"top.bmp",100,100,Side::top,.2});
    Component c;c.observations.push_back({0,{0,0,100,40}});
    auto calculated=componentEvidence(p,c);
    check(calculated.views.size()==1&&calculated.views[0].length==20&&calculated.views[0].width==8,"image evidence");
    std::cout<<"Model evidence regression passed\n";
    return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<"\n";return 1;}
}
