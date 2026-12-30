#include "component_finder/mesh_visibility.h"
#include <iostream>
using namespace component_finder::scan;
static void check(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
int main(){
  try{
    const Fixture f{200,160,10,200,160,5,10,60,5,2,.75};
    CameraProfile camera;camera.fx=camera.fy=400;camera.cx=256;camera.cy=212;
    const AnchorTriplet anchors{{-.1,.08,1},{.1,.08,1},{-.1,-.08,1}};
    const auto pose=estimatePose(f,anchors);check(bool(pose),"valid pose");
    const auto eye=pose->toFixtureMm({});
    const std::array<Vec3,3> front{{{90,70,0},{110,70,0},{100,100,0}}},
      grazing{{{100,70,-10},{100,90,-10},{99,80,20}}};
    auto back=front;std::swap(back[0],back[1]);
    auto frame=RegisteredFrame{};frame.identity.index=1;
    frame.depth_mm.assign(live_pixels,1000);frame.rgb.assign(live_pixels,0);
    const auto observe=[&](const auto &triangle){return observeMeshCentroid(triangle,camera,frame,*pose,eye,5);};
    const auto frontal=observe(front);
    check(frontal.kind==VisibilityKind::front&&frontal.front_cos>.99999,"front matched");
    check(observe(grazing).kind==VisibilityKind::grazing,"grazing match");
    check(observe(back).kind==VisibilityKind::backface,"backface match");
    auto hidden=front;for(auto &p:hidden)p.x+=2000;
    check(observe(hidden).kind==VisibilityKind::outside,"off image");
    auto degenerate=front;degenerate[2]=degenerate[1];
    check(observe(degenerate).kind==VisibilityKind::degenerate,"degenerate triangle");
    std::fill(frame.depth_mm.begin(),frame.depth_mm.end(),800);
    check(observe(front).kind==VisibilityKind::occluded,"nearer raw depth occludes");
    std::fill(frame.depth_mm.begin(),frame.depth_mm.end(),1200);
    check(observe(front).kind==VisibilityKind::depth_conflict,"farther raw depth contradicts");
    std::fill(frame.depth_mm.begin(),frame.depth_mm.end(),0);
    check(observe(front).kind==VisibilityKind::missing_depth,"missing depth not free space");
    std::fill(frame.depth_mm.begin(),frame.depth_mm.end(),1000);
    frame.depth_mm[212*live_width+256]=800;
    check(observe(front).kind==VisibilityKind::depth_edge,"mixed depth not a confident match");
    // Actual audit callback: one raw observation per triangle per audited
    // frame. A conflict can coexist with a good match; preserve both.
    const std::array<float,4> z{1000,900,1100,0};
    const auto result=auditMeshVisibility(f,camera,2,z.size(),5,[&](size_t i){
      auto copy=frame;std::fill(copy.depth_mm.begin(),copy.depth_mm.end(),z[i]);copy.identity.index=i+1;
      return std::make_pair(std::move(copy),anchors);
    },[&](size_t i){return i?grazing:front;});
    check(!result.budgetLimited()&&result.faces[0].counts[0]==1&&result.faces[0].counts[3]==1&&
      result.faces[0].counts[4]==1&&result.faces[0].counts[5]==1&&result.faces[1].counts[1]==1,
      "face evidence preserved independently");
    std::ostringstream csv;const auto totals=writeMeshVisibility(csv,result);
    check(totals.front_faces==1&&totals.grazing_only_faces==1&&totals.conflict_faces==2&&totals.occluded_faces==2,
      "summary preserves conflict and occlusion");
    check(csv.str().find("best_front_incidence_deg")!=std::string::npos,"visibility CSV");
    check(visibilityFrameIndices(10,10,30)==std::vector<size_t>{0,4,9},"uniform budget selection");
    check(visibilityFrameIndices(10,10,10)==std::vector<size_t>{4},"one frame midpoint");
    const auto limited=auditMeshVisibility(f,camera,2,z.size(),5,[&](size_t j){
      auto copy=frame;std::fill(copy.depth_mm.begin(),copy.depth_mm.end(),z[j]);
      return std::make_pair(std::move(copy),anchors);
    },[&](size_t i){return i?grazing:front;},4);
    check(limited.budgetLimited()&&limited.selected_indices==std::vector<size_t>{0,3}&&
      limited.faces[0].counts[0]==1&&limited.faces[0].counts[5]==1,"explicit partial audit across all faces");
    bool rejected=false;try{visibilityFrameIndices(11,10,10);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"work budget cannot omit faces");
    rejected=false;
    try{auditMeshVisibility(f,camera,1,1,5,[&](size_t){
      auto bad=anchors;bad.x_marker=bad.origin;return std::make_pair(frame,bad);
    },[&](size_t){return front;});}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"invalid pose never reused");
    std::cout<<"Mesh projective visibility, incidence, occlusion, depth conflict, unknown and budget tests passed\n";
    return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
