#include "component_finder/rescan_guidance.h"
#include <iostream>
using namespace component_finder::scan;
static void check(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
static Sample sample(double x,double y,double z=0){return {{x/1000,-y/1000,1-z/1000},{}};}
static TriangleEvidence face(double x,double y,MeshSupport status){
  TriangleEvidence f;f.center_mm={x,y,0};f.status=status;return f;
}
int main(){
  try{
    const Fixture fixture{100,75,5,100,100,1,5,50,5,2,.75};
    const AnchorTriplet anchors{{0,0,1},{.1,0,1},{0,-.1,1}};
    SurfaceConsensus model(fixture,{5,.5,2,100});
    model.addFrame({sample(2,2),sample(27,2),sample(52,2),sample(77,2),
      sample(2,27),sample(27,27),sample(77,52),sample(2,52)},anchors,0);
    model.addFrame({sample(4,2),sample(27,2),sample(52,2),
      sample(2,27),sample(27,27),sample(77,52),sample(2,52)},anchors,1);
    RescanMap map(fixture,model);
    // Cell (0,0) has contradictory consensus even though its face is green.
    map.addFace(face(2,2,MeshSupport::supported));
    map.addFace(face(27,2,MeshSupport::unknown));
    map.addFace(face(52,2,MeshSupport::unknown));
    map.addFace(face(77,2,MeshSupport::supported)); // single-view consensus
    map.addFace(face(2,27,MeshSupport::supported));
    map.addFace(face(27,27,MeshSupport::unknown)); // L-shaped group
    map.addFace(face(77,52,MeshSupport::unknown)); // separate region
    map.addFace(face(52,52,MeshSupport::supported)); // mesh alone cannot erase missing observation
    map.finalize();
    check(map.columns()==4&&map.rows()==3,"fixture grid");
    const auto &c=map.cells();
    check(c[0].reason()==RescanReason::disagreement&&c[3].reason()==RescanReason::insufficient,"voxel evidence retained");
    check(c[4].reason()==RescanReason::no_flag&&c[4].region_rank==0,"no local flag");
    check(c[8].reason()==RescanReason::no_mesh,"observed without mesh");
    check(c[10].reason()==RescanReason::unobserved,"unobserved despite mesh");
    check(c[1].region_rank==c[2].region_rank&&c[1].region_rank==c[5].region_rank&&c[1].region_rank!=c[11].region_rank,
      "group adjacent same reason, not distant cells");
    const auto &regions=map.regions();
    check(regions.front().reason==RescanReason::disagreement,"priority ordering");
    const auto &group=regions.at(c[1].region_rank-1);
    check(group.cells.size()==3&&std::find(group.cells.begin(),group.cells.end(),group.target)!=group.cells.end(),"target inside actual region");
    size_t total=0;for(const auto &r:regions)total+=r.cells.size();
    check(total==11,"all flagged cells assigned exactly once");
    std::ostringstream cells,plan,bmp;
    check(writeRescanCells(cells,map)&&writeRescanRegions(plan,map)&&writeRescanBmp(bmp,map),"exports");
    check(cells.str().find("observed_without_mesh")!=std::string::npos&&plan.str().find("check_board_extent_and_capture_if_present")!=std::string::npos,"useful action labels");
    check(bmp.str().substr(0,2)=="BM"&&bmp.str().size()==54+64*48*3,"BMP geometry");
    bool rejected=false;try{map.addFace(face(2,2,MeshSupport::supported));}catch(const std::logic_error&){rejected=true;}
    check(rejected,"final map immutable");
    // Exercise the actual streamed audit callback used by the mesh CLI.
    MeshEvidenceIndex index(fixture,model);
    RescanMap from_audit(fixture,model);
    std::ostringstream audit_csv,audit_ply;
    const auto totals=writeMeshEvidence(audit_csv,audit_ply,index,1,
      [](size_t){return std::array<Vec3,3>{{{26,1,0},{28,1,0},{27,3,0}}};},
      [&](const TriangleEvidence &e){from_audit.addFace(e);});
    from_audit.finalize();
    check(totals.faces[0]==1&&from_audit.cells()[1].faces[0]==1&&
          from_audit.cells()[1].reason()==RescanReason::no_flag,"streamed face audit integration");
    // Empty input still marks every cell unobserved, not complete.
    SurfaceConsensus empty(fixture,{5,.5,2,100});
    RescanMap missing(fixture,empty);missing.finalize();
    check(missing.regions().size()==1&&missing.regions()[0].cells.size()==12,"empty coverage");
    std::cout<<"Rescan map priority, missing geometry, grouping, target and exports passed\n";return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
