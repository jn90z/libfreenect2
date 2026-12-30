// Exercise the actual Open3D CPU backend with analytically rendered depth,
// not a hardware recording. Units and transforms are intentionally tested
// on two surfaces at known heights and two differently positioned views.
#include "component_finder/open3d_fusion.h"
#include "component_finder/mesh_visibility.h"
#include <iostream>
using namespace component_finder::scan;
namespace {
void check(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
RegisteredFrame render(const Fixture &fixture,const CameraProfile &camera,
                       const AnchorTriplet &anchors,uint64_t index){
  const auto pose=estimatePose(fixture,anchors);
  check(bool(pose),"synthetic pose");
  RegisteredFrame frame;
  frame.identity.index=index;
  frame.depth_mm.resize(live_pixels);
  frame.rgb.resize(live_pixels);
  // Ray-plane intersection in fixture coordinates: the PCB is z=0 mm,
  // with an 80 x 60 mm raised rectangle at z=20 mm. The first visible
  // intersection wins. Vertical sidewalls are deliberately not rendered.
  const Vec3 eye=pose->toFixtureMm({});
  for(size_t y=0;y<live_height;++y)for(size_t x=0;x<live_width;++x){
    const Vec3 ray{(double(x)+camera.pixel_center-camera.cx)/camera.fx,
                   (double(y)+camera.pixel_center-camera.cy)/camera.fy,1};
    const Vec3 direction{1000*dot(ray,pose->x_axis),1000*dot(ray,pose->y_axis),1000*dot(ray,pose->z_axis)};
    if(direction.z>=0)continue;
    const auto t=(20-eye.z)/direction.z;
    const double px=eye.x+t*direction.x,py=eye.y+t*direction.y;
    const bool raised=t>0&&px>=60&&px<=140&&py>=50&&py<=110;
    const double z=raised?t:-eye.z/direction.z;
    if(z<=0)continue;
    const size_t i=y*live_width+x;
    frame.depth_mm[i]=float(z*1000);
    frame.rgb[i]=raised?0x00ff0000:0x0000ff00;
  }
  return frame;
}
}
int main(){
  try{
    const Fixture fixture{200,160,10,200,160,5,10,60,5,2,.75};
    CameraProfile camera;camera.fx=camera.fy=400;camera.cx=256;camera.cy=212;
    Open3DFusion fusion(fixture,5);
    const AnchorTriplet a{{-.1,.08,1},{.1,.08,1},{-.1,-.08,1}};
    // Second view uses genuine rotation around camera y as well as offset.
    const double angle=.12;
    const Vec3 origin{-.15,.08,.9},x{std::cos(angle),0,std::sin(angle)},y{0,-1,0};
    const AnchorTriplet b{origin,origin-x*(-.2),origin-y*(-.16)};
    fusion.add(camera,render(fixture,camera,a,1),a);
    fusion.add(camera,render(fixture,camera,b,2),b);
    check(fusion.frames()==2,"two integrated frames");
    auto blank=render(fixture,camera,a,3);
    std::fill(blank.depth_mm.begin(),blank.depth_mm.end(),0.f);
    fusion.add(camera,blank,a);
    check(fusion.frames()==2,"empty depth must not count as integrated");
    auto invalid=a;invalid.y_marker=invalid.x_marker;
    bool rejected=false;
    try{fusion.add(camera,blank,invalid);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected&&fusion.frames()==2,"invalid pose must not reuse a previous pose");
    auto mesh=fusion.extract();
    check(!mesh->triangles_.empty(),"empty surface");
    size_t base=0,raised=0;
    double max_error=0;
    for(const auto &v:mesh->vertices_){
      const Vec3 p{v.x()*1000,v.y()*1000,v.z()*1000};
      check(insideFusionRoi(fixture,p),"mesh escaped fixture ROI");
      // Exclude a 20 mm boundary band where absent sidewalls and the
      // truncation band make height ambiguous. Check only known interiors.
      if(p.x>80&&p.x<120&&p.y>70&&p.y<90){
        ++raised;max_error=std::max(max_error,std::abs(p.z-20));
      }else if(p.x>20&&p.x<40&&p.y>20&&p.y<140){
        ++base;max_error=std::max(max_error,std::abs(p.z));
      }
    }
    check(base>=20&&raised>=10,"missing known surface interiors");
    check(max_error<=5,"synthetic height error exceeds one voxel");
    std::cout<<"Open3D mesh: "<<mesh->vertices_.size()<<" vertices, "<<mesh->triangles_.size()
      <<" triangles; "<<base<<" base and "<<raised<<" raised interior vertices; max error "
      <<max_error<<" mm\n";
    // Long narrow geometry exceeds the old uniform cubic cap. A flat
    // analytic plane deliberately spans each adjacent tile boundary.
    const Fixture long_board{1100,100,10,200,160,5,10,60,5,2,.75};
    const auto plan=planFusionTiles(long_board,5);
    check(plan.tiles.size()>1,"long board requires tiles");
    const AnchorTriplet long_a{{-.55,.05,1},{-.35,.05,1},{-.55,-.11,1}};
    const AnchorTriplet long_b{{-.50,.05,1},{-.30,.05,1},{-.50,-.11,1}};
    auto fa=render(long_board,camera,long_a,1),fb=render(long_board,camera,long_b,2);
    // Remove the raised feature for a uniform plane seam regression.
    std::fill(fa.depth_mm.begin(),fa.depth_mm.end(),1000.f);
    std::fill(fb.depth_mm.begin(),fb.depth_mm.end(),1000.f);
    auto tiled=reconstructTiles(long_board,camera,plan,2,[&](size_t i){
      return i?std::make_pair(fb,long_b):std::make_pair(fa,long_a);
    },2000000);
    check(tiled.unique_frames==2&&tiled.tile_faces.size()==plan.tiles.size(),"tiled replay accounting");
    check(tiled.mesh->HasVertexColors(),"tile assembly retains vertex colors");
    for(auto n:tiled.tile_faces)check(n>0,"missing tile plane");
    for(const auto &v:tiled.mesh->vertices_){
      check(insideFusionRoi(long_board,{v.x()*1000,v.y()*1000,v.z()*1000}),"tile escaped fixture");
      check(std::abs(v.z()*1000)<=5,"tile plane height");
    }
    const auto visibility=auditMeshVisibility(long_board,camera,tiled.mesh->triangles_.size(),2,5,
      [&](size_t i){return i?std::make_pair(fb,long_b):std::make_pair(fa,long_a);},[&](size_t i){
        std::array<Vec3,3> points;
        for(int j=0;j<3;++j){
          const auto &v=tiled.mesh->vertices_.at(size_t(tiled.mesh->triangles_.at(i)[j]));
          points[size_t(j)]={v.x()*1000,v.y()*1000,v.z()*1000};
        }
        return points;
      });
    size_t matched=0;
    for(const auto &face:visibility.faces){
      if(face.counts[0]||face.counts[1]||face.counts[2])++matched;
      check(!face.counts[4],"flat plane has no depth conflict");
    }
    check(matched*100>=visibility.faces.size()*95,"reconstructed plane depth agreement");
    std::cout<<"Visibility audit: "<<matched<<" of "<<visibility.faces.size()<<" plane faces depth-matched\n";
    // Check a centerline band on each side of every seam contains
    // reconstructed triangles. This is not a watertight seam guarantee.
    for(size_t i=1;i<plan.tiles.size();++i){
      const double seam=plan.tiles[i].x0_mm;
      if(seam<=0)continue;
      size_t left=0,right=0;
      for(const auto &t:tiled.mesh->triangles_){
        const Eigen::Vector3d c=(tiled.mesh->vertices_[t[0]]+tiled.mesh->vertices_[t[1]]+
          tiled.mesh->vertices_[t[2]])*(1000.0/3.0);
        if(c.y()<30||c.y()>70)continue;
        if(c.x()>=seam-5&&c.x()<seam)++left;
        if(c.x()>=seam&&c.x()<seam+5)++right;
      }
      check(left&&right,"missing seam-adjacent triangles");
    }
    check(tiled.seams.size()==plan.tiles.size()-1,"seam report count");
    for(const auto &seam:tiled.seams)check(seam.first_faces&&seam.second_faces,"seam report presence");
    check(tiled.seam_geometry.size()==plan.tiles.size()-1,"section count");
    double max_seam_mm=0,max_seam_normal=0;
    for(const auto &r:tiled.seam_geometry){
      check(r.issues.empty(),"aligned plane has no localized seam issues");
      check(std::string(r.state())=="consistent_samples"&&r.samples&&r.max_mm&&r.max_normal_deg,
        "analytic plane seam sections consistent");
      max_seam_mm=std::max(max_seam_mm,*r.max_mm);
      max_seam_normal=std::max(max_seam_normal,*r.max_normal_deg);
    }
    std::cout<<"Shared plane sections: "<<tiled.seam_geometry.size()<<" seams, max separation "
      <<max_seam_mm<<" mm, max normal disagreement "<<max_seam_normal<<" deg\n";
    // Two closer, complementary views of the long board. Compare the
    // admitted path against full replay on the actual SDK, not just math.
    const AnchorTriplet left{{-.25,.05,.5},{-.05,.05,.5},{-.25,-.11,.5}},
      right{{-.85,.05,.5},{-.65,.05,.5},{-.85,-.11,.5}};
    auto fl=render(long_board,camera,left,3),fr=render(long_board,camera,right,4);
    std::fill(fl.depth_mm.begin(),fl.depth_mm.end(),500.f);
    std::fill(fr.depth_mm.begin(),fr.depth_mm.end(),500.f);
    const auto pl=estimatePose(long_board,left),pr=estimatePose(long_board,right);
    check(pl&&pr,"admission poses");
    const auto frameAt=[&](size_t i){return i?std::make_pair(fr,right):std::make_pair(fl,left);};
    const auto full=reconstructTiles(long_board,camera,plan,2,frameAt,2000000);
    const auto culled=reconstructTiles(long_board,camera,plan,2,frameAt,2000000,
      [&](const FusionTile &tile,size_t i){return tileMayIntersectCamera(tile,camera,i?*pr:*pl);});
    check(culled.total_integrations<full.total_integrations&&culled.voxel_frame_visits<full.voxel_frame_visits,
      "admission must reduce work");
    check(culled.tile_faces==full.tile_faces&&culled.mesh->vertices_.size()==full.mesh->vertices_.size()&&
      culled.mesh->triangles_==full.mesh->triangles_,"culled geometry topology differs from full replay");
    for(size_t i=0;i<full.mesh->vertices_.size();++i)
      check((culled.mesh->vertices_[i]-full.mesh->vertices_[i]).norm()<1e-9,
        "culled vertex differs from full replay");
    for(size_t i=0;i<full.seam_geometry.size();++i){
      const auto &a_section=full.seam_geometry[i],&b_section=culled.seam_geometry[i];
      check(a_section.samples==b_section.samples&&a_section.max_mm==b_section.max_mm&&
        std::string(a_section.state())==b_section.state(),"culled seam geometry differs");
    }
    std::cout<<"Frustum admission: "<<culled.total_integrations<<" of "<<full.total_integrations
      <<" tile-frame integrations; identical mesh geometry; full "<<full.elapsed_ms
      <<" ms, admitted "<<culled.elapsed_ms<<" ms\n";
    // A partial observation must leave empty tiles, not fill unseen areas.
    for(size_t y=0;y<live_height;++y)for(size_t x=150;x<live_width;++x)
      fa.depth_mm[y*live_width+x]=0;
    auto partial=reconstructTiles(long_board,camera,plan,1,[&](size_t){
      return std::make_pair(fa,long_a);
    },2000000);
    check(partial.tile_faces.front()>0&&partial.tile_faces.back()==0,"unobserved tile remains empty");
    check(std::string(partial.seam_geometry.back().state())=="both_empty","empty seam not scored");
    std::cout<<"Tiled mesh: "<<plan.tiles.size()<<" tiles, "<<tiled.mesh->triangles_.size()<<" triangles\n";
    return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
