#include "component_finder/mesh_evidence.h"
#include <iostream>
using namespace component_finder::scan;
static void check(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
static Sample sample(double x,double y,double z){return {{x/1000,-y/1000,1-z/1000},{}};}
static std::vector<Sample> shifted(std::vector<Sample> points){
  for(auto &p:points)p.position.x+=.5;
  return points;
}
int main(){
  try{
    const Fixture f{100,100,5,100,100,1,5,50,5,2,.75};
    const AnchorTriplet a{{0,0,1},{.1,0,1},{0,-.1,1}};
    const AnchorTriplet b{{.5,0,1},{.6,0,1},{.5,-.1,1}};
    SurfaceConsensus m(f,{5,.5,2,100});
    m.addFrame({sample(2,2,0),sample(22,2,0),sample(41,2,0),sample(62,2,-2)},a,0);
    m.addFrame(shifted({sample(2,2,0),sample(43,2,0),sample(62,2,-2)}),b,1);
    MeshEvidenceIndex index(f,m);
    check(index.nearest({2,2,0}).status==MeshSupport::supported,"multiview");
    check(index.nearest({22,2,0}).status==MeshSupport::insufficient,"single view");
    check(index.nearest({42,2,0}).status==MeshSupport::disagreement,"conflicting views");
    check(index.nearest({80,80,0}).status==MeshSupport::unknown,"hidden area");
    check(!index.nearest({2,2,6}).distance_mm,"height mismatch");
    check(index.nearest({62,2,-2}).status==MeshSupport::supported,"negative z cell");
    const auto crosscell=index.nearest({6,2,0});
    check(crosscell.status==MeshSupport::supported&&std::abs(*crosscell.distance_mm-4)<1e-8,"neighbor cell lookup");
    check(!index.nearest({-1,2,0}).distance_mm,"outside ROI");
    SurfaceConsensus neighboring(f,{5,.5,2,100});
    neighboring.addFrame({sample(4,2,0),sample(6,2,0)},a,0);
    neighboring.addFrame(shifted({sample(4,2,0),sample(8,2,0)}),b,1);
    MeshEvidenceIndex closer(f,neighboring);
    check(closer.nearest({6.9,2,0}).status==MeshSupport::disagreement,
          "closer conflicting voxel cannot be hidden by nearby supported voxel");
    auto good=assessTriangle(index,{1,1,0},{3,1,0},{2,3,0});
    check(good.status==MeshSupport::supported&&good.sample_counts[0]==7&&good.area_mm2==2,"supported face");
    auto bridge=assessTriangle(index,{2,2,0},{62,2,-2},{2,3,0});
    check(bridge.status==MeshSupport::unknown&&bridge.sample_counts[2]>0,"bridge unsupported");
    auto conflict=assessTriangle(index,{2,2,0},{42,2,0},{42,3,0});
    check(conflict.status==MeshSupport::disagreement,"conflict outranks missing");
    std::ostringstream csv,ply;
    const auto totals=writeMeshEvidence(csv,ply,index,2,[](size_t i){
      return i==0?std::array<Vec3,3>{{{1,1,0},{3,1,0},{2,3,0}}}:
                  std::array<Vec3,3>{{{80,80,0},{82,80,0},{81,82,0}}};
    });
    check(totals.faces[0]==1&&totals.faces[2]==1&&totals.area_mm2[0]==2,"counts and area");
    check(csv.str().find("near_multiview_consensus")!=std::string::npos&&
          csv.str().find("no_nearby_evidence")!=std::string::npos,"CSV labels");
    check(ply.str().find("element vertex 2\n")!=std::string::npos&&
          ply.str().size()-ply.str().find("end_header\n")-11==30,"PLY 15 bytes per centroid");
    bool rejected=false;
    try{writeMeshEvidence(csv,ply,index,max_mesh_audit_triangles+1,[](size_t){return std::array<Vec3,3>{};});}
    catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"audit budget");
    std::cout<<"Mesh evidence proximity, disagreement, missing surface, triangle area and PLY/CSV tests passed\n";
    return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
