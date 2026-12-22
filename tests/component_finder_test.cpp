#include "component_finder/project.h"
#include <iostream>
#include <limits>
using namespace component_finder;
int main() {
  Project p;
  p.images={{"top image.png",1000,800,Side::top,0},{"macro.jpg",2000,1600,Side::top,0},{"bottom.png",600,400,Side::bottom,0}};
  if(!calibrate(p.images[0],100,10)||!calibrate(p.images[1],1000,10)||calibrate(p.images[0],0,10)||
     calibrate(p.images[0],100,-1)||calibrate(p.images[0],100,std::numeric_limits<double>::infinity()))return 1;
  p.components.emplace_back();
  if(!addObservation(p,0,{0,{10,10,16,8}})||!addObservation(p,0,{1,{20,20,160,80}})||
     addObservation(p,0,{2,{0,0,10,10}})||addObservation(p,0,{1,{20,20,160,80}})||
     addObservation(p,0,{0,{999,0,2,2}}))return 2;
  auto d=dimensions(p,p.components[0].observations[0]);
  if(!d||std::abs(d->length-1.6)>1e-8||packageHint(*d)!="0603"||!packageHint({100,100}).empty())return 3;
  if(resistorOhms("104")!=100000||resistorOhms("1002")!=10000||!resistorOhms("R30")||std::abs(*resistorOhms("R30")-.3)>1e-9||
     !resistorOhms("4R7")||std::abs(*resistorOhms("4R7")-4.7)>1e-9||resistorOhms("01C")||resistorOhms("x")||resistorOhms("R"))return 4;
  auto &c=p.components[0];c.kind="Resistor";c.refdes="R1";c.marking="104";c.notes="quoted, \"note\"";
  c.mpn="=formula";c.manufacturer="Example";c.verified=false;
  std::ostringstream out;if(!saveProject(out,p))return 5;
  Project q;std::istringstream in(out.str());if(!loadProject(in,q)||q.components.size()!=1||
    q.components[0].observations.size()!=2||q.components[0].notes!=c.notes||q.images[0].path!=p.images[0].path)return 6;
  std::ostringstream csv;if(!exportBom(csv,q)||csv.str().find("\"'=formula\"")==std::string::npos||
    csv.str().find("Candidate")==std::string::npos||csv.str().find("0603")==std::string::npos||
    csv.str().find("100000")==std::string::npos)return 7;
  std::istringstream truncated(out.str().substr(0,out.str().size()-5));if(loadProject(truncated,q)||q.components.size()!=1)return 8;
  std::istringstream huge("CFPROJECT 1\n99999999999 0\n");if(loadProject(huge,q))return 9;
  std::istringstream trailing(out.str()+"bad");if(loadProject(trailing,q))return 10;
  c.verified=true;c.mpn.clear();if(validProject(p))return 11;
  std::cout<<"ComponentFinder calibration, evidence, package hints, resistor decoding, project and BOM tests passed\n";
}
