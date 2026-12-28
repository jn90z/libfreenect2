#include "component_finder/seam_geometry.h"
#include "component_finder/mesh_evidence.h"
#include <iostream>
using namespace component_finder::scan;
static void check(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
int main(){
  try{
    const Fixture small{200,160,10,200,160,5,10,60,5,2,.75};
    const auto one=planFusionTiles(small,5);
    check(one.tiles.size()==1&&one.peak_voxels==planFusionGrid(small,5).voxels,"small path unchanged");
    const Fixture board{1219.2,50,10,200,160,5,5,100,3,2,.75};
    const auto plan=planFusionTiles(board,3);
    check(plan.tiles.size()>1&&plan.total_voxels<max_fusion_voxels&&plan.peak_voxels<plan.total_voxels,"long narrow board bounded");
    plan.validateWork(256);
    for(int x=0;x<1219;++x){
      size_t owners=0;for(const auto &t:plan.tiles)owners+=t.owns({double(x),20,0});
      check(owners==1,"exactly one core owner");
    }
    for(const auto &t:plan.tiles){
      check(t.grid.voxel_m==.003&&t.grid.voxels<=max_fusion_voxels,"no implicit coarsening");
      check(t.grid.origin_m.x*1000<=t.x0_mm-11.999&&
        (t.grid.origin_m.x+t.grid.length_m)*1000>=t.x1_mm+11.999,"halo around both sides");
    }
    bool rejected=false;try{planFusionTiles(board,.5);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"unbounded height rejected");
    rejected=false;try{plan.validateWork(257);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"frame cap");
    FusionTilePlan costly=plan;costly.total_voxels=max_tiled_voxel_integrations;
    rejected=false;try{costly.validateWork(2);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"total work cap");
    CameraProfile camera;camera.fx=camera.fy=400;camera.cx=256;camera.cy=212;
    const auto pose=estimatePose(board,{{-.25,.025,.5},{-.05,.025,.5},{-.25,-.135,.5}});
    check(bool(pose),"valid camera pose");
    check(tileMayIntersectCamera(plan.tiles.front(),camera,*pose)&&
      !tileMayIntersectCamera(plan.tiles.back(),camera,*pose),"near and far frustum admission");
    const auto admitted=planTileAdmissions(plan,1,[&](const FusionTile &tile,size_t){
      return tileMayIntersectCamera(tile,camera,*pose);
    });
    check(admitted.integrations>0&&admitted.integrations<plan.tiles.size()&&
      admitted.voxel_frame_visits<plan.total_voxels,"work accounting");
    rejected=false;try{planTileAdmissions(plan,1,[](const FusionTile&,size_t){return false;});}
    catch(const std::runtime_error&){rejected=true;}
    check(rejected,"unrepresented selected frame rejected");
    std::vector<size_t> faces(plan.tiles.size(),0);faces[0]=1;
    const auto seams=auditTileSeams(plan,faces,[&](size_t){return Vec3{plan.tiles[0].x1_mm-1,20,0};});
    check(seams.size()==plan.tiles.size()-1&&std::string(seams[0].state())=="one_sided"&&
      std::string(seams.back().state())=="both_empty","seam presence diagnostics");
    // Shared x=10 plane, clipped to along-edge y=2..8.
    TileSeam seam;seam.coordinate_mm=10;seam.along_min_mm=2;seam.along_max_mm=8;
    const std::array<Vec3,3> triangle{{{5,-10,0},{15,10,0},{5,30,0}}};
    const auto sectionAt=[&](double height,bool flip=false){
      SeamSection section;auto vertices=triangle;
      for(auto &v:vertices)v.z+=height;
      if(flip)std::swap(vertices[0],vertices[1]);
      size_t budget=1;addSeamTriangle(section,seam,vertices,budget);
      return section;
    };
    const auto a=sectionAt(0),b=sectionAt(3),flipped=sectionAt(0,true);
    check(a.segments.size()==1&&a.segments[0].a.y==2&&a.segments[0].b.y==8,"clipped section");
    size_t checks=100;
    const auto identical=compareSeamSections(seam,a,a,3,checks);
    check(std::string(identical.state())=="consistent_samples"&&identical.samples==6&&
      identical.max_mm&&*identical.max_mm<1e-8,"identical sections");
    const auto offset=compareSeamSections(seam,a,b,3,checks);
    check(offset.distance_disagreements==6&&offset.max_mm&&std::abs(*offset.max_mm-3)<1e-8&&
      !offset.max_normal_deg,"height discontinuity");
    const auto reversed=compareSeamSections(seam,a,flipped,3,checks);
    check(reversed.normal_disagreements==6&&reversed.max_normal_deg&&*reversed.max_normal_deg>179,"normal disagreement");
    check(std::string(compareSeamSections(seam,a,{},3,checks).state())=="one_sided","missing section");
    SeamSection coplanar;size_t segment_budget=2;
    addSeamTriangle(coplanar,seam,{{{10,2,0},{10,8,1},{10,5,3}}},segment_budget);
    check(std::string(compareSeamSections(seam,a,coplanar,3,checks).state())=="coplanar_ambiguous","coplanar surface");
    size_t tiny=5;const auto limited=compareSeamSections(seam,a,a,3,tiny);
    check(limited.limited&&!limited.max_mm&&limited.samples==0,"atomic distance budget");
    // A y-axis seam uses x for along-edge clipping.
    seam.axis='y';auto transposed=triangle;
    for(auto &v:transposed)std::swap(v.x,v.y);
    SeamSection y_section;addSeamTriangle(y_section,seam,transposed,segment_budget);
    check(y_section.segments.size()==1&&y_section.segments[0].a.x==2&&y_section.segments[0].b.x==8,"y seam clipping");
    SurfaceConsensus model(board,{3,1.5,2,100});
    MeshEvidenceIndex evidence(board,model);
    check(!evidence.nearest({1200,10,0}).distance_mm,"rectangular audit accepts long board");
    std::cout<<"Tiled 1219.2 mm board: "<<plan.tiles.size()<<" tiles, peak "<<plan.peak_voxels
      <<" voxels, total "<<plan.total_voxels<<" voxels\n";return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
