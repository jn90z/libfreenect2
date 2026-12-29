#include "component_finder/rescan_guidance.h"
#include <iostream>
using namespace component_finder::scan;
static void check(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
static Sample sample(double x,double y,double z=0){return {{x/1000,-y/1000,1-z/1000},{}};}
static TriangleEvidence face(double x,double y,MeshSupport status){
  TriangleEvidence f;f.center_mm={x,y,0};f.status=status;return f;
}
static std::vector<Sample> shifted(std::vector<Sample> points){
  for(auto &p:points)p.position.x+=.5;
  return points;
}
int main(){
  try{
    const Fixture fixture{100,75,5,100,100,1,5,50,5,2,.75};
    const AnchorTriplet anchors{{0,0,1},{.1,0,1},{0,-.1,1}};
    const AnchorTriplet translated{{.5,0,1},{.6,0,1},{.5,-.1,1}};
    SurfaceConsensus model(fixture,{5,.5,2,100});
    model.addFrame({sample(2,2),sample(27,2),sample(52,2),sample(77,2),
      sample(2,27),sample(27,27),sample(77,52),sample(2,52)},anchors,0);
    model.addFrame(shifted({sample(4,2),sample(27,2),sample(52,2),
      sample(2,27),sample(27,27),sample(77,52),sample(2,52)}),translated,1);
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
    // Real section comparison -> localized rescan cells, not whole seams.
    RescanMap seam_map(fixture,model);
    for(auto p:{Vec3{27,2,0},Vec3{52,2,0},Vec3{27,27,0},Vec3{2,2,0},Vec3{77,2,0}})
      seam_map.addFace(face(p.x,p.y,MeshSupport::supported));
    TileSeam seam;seam.coordinate_mm=50;seam.along_min_mm=0;seam.along_max_mm=75;
    SeamSection a,b;
    a.segments={{{50,3,0},{50,8,0},{0,0,1}},{{50,53,0},{50,58,0},{0,0,1}}};
    b.segments={{{50,3,3},{50,8,3},{0,0,1}},{{50,53,0},{50,58,0},{0,0,1}}};
    size_t budget=1000;
    const auto offset=compareSeamSections(seam,a,b,5,budget);
    check(offset.distance_disagreements==6&&offset.issues.size()==6,"only discrepant section samples retained");
    seam_map.addSeam(offset);
    // Normal-only disagreement and precedence over a seam flag when
    // independent measured consensus itself disagrees.
    seam.coordinate_mm=25;
    a.segments={{{25,3,0},{25,8,0},{0,0,1}}};b=a;b.segments[0].normal={0,0,-1};
    seam_map.addSeam(compareSeamSections(seam,a,b,5,budget));
    // A one-sided section on a Y boundary: an unobserved cell remains
    // unobserved but retains the explicit unopposed sample count.
    seam.axis='y';seam.coordinate_mm=25;seam.along_max_mm=100;
    a.segments={{{77,25,0},{82,25,0},{0,0,1}}};
    seam_map.addSeam(compareSeamSections(seam,a,{},5,budget));
    // Ambiguous/limited comparisons must not produce localized defects.
    SeamSection coplanar;coplanar.coplanar=1;
    check(compareSeamSections(seam,a,coplanar,5,budget).issues.empty(),"coplanar no hint");
    size_t exhausted=0;
    const auto limited=compareSeamSections(seam,a,a,5,exhausted);
    check(limited.limited&&limited.issues.empty(),"limited no hint");
    seam_map.addSeam(limited);
    seam_map.finalize();
    const auto &sc=seam_map.cells();
    check(sc[1].seam_issues[0]==6&&sc[2].seam_issues[0]==6&&
      sc[1].reason()==RescanReason::seam_disagreement&&sc[2].reason()==RescanReason::seam_disagreement,
      "both cells across seam flagged");
    check(sc[9].seam_issues[0]==0&&sc[10].seam_issues[0]==0&&sc[5].seam_issues[0]==0,
      "matched and unobserved portions not mislabeled");
    check(sc[0].seam_issues[1]==6&&sc[1].seam_issues[1]==6&&sc[0].reason()==RescanReason::disagreement,
      "normal hints preserve primary measured disagreement");
    check(sc[3].seam_issues[2]==3&&sc[7].seam_issues[2]==3&&
      sc[3].reason()==RescanReason::seam_one_sided&&sc[7].reason()==RescanReason::unobserved,
      "y seam one-sided, independent missing observation retained");
    check(sc[1].region_rank==sc[2].region_rank&&seam_map.regions()[0].reason==RescanReason::disagreement,
      "seam region grouped and prioritized");
    std::ostringstream seam_csv,seam_regions,seam_bmp;
    check(writeRescanCells(seam_csv,seam_map)&&writeRescanRegions(seam_regions,seam_map)&&
      writeRescanBmp(seam_bmp,seam_map),"seam exports");
    check(seam_csv.str().find("seam_distance_samples,seam_normal_samples,seam_unopposed_samples")!=std::string::npos&&
      seam_regions.str().find("check_registration_and_capture_overlapping_views")!=std::string::npos&&
      seam_regions.str().find("inspect_boundary_and_capture_overlap_if_needed")!=std::string::npos,"seam export labels");
    rejected=false;try{seam_map.addSeam(offset);}catch(const std::logic_error&){rejected=true;}
    check(rejected,"finalized map rejects seam additions");
    // Empty input still marks every cell unobserved, not complete.
    SurfaceConsensus empty(fixture,{5,.5,2,100});
    RescanMap missing(fixture,empty);missing.finalize();
    check(missing.regions().size()==1&&missing.regions()[0].cells.size()==12,"empty coverage");
    std::cout<<"Rescan map priority, missing geometry, grouping, target and exports passed\n";return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
