#include "component_finder/fusion_input.h"
#include <iostream>
using namespace component_finder::scan;
static void check(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
int main(){
  try{
    const Fixture f{200,200,10,200,200,5,5,100,10,2,.75};
    const auto grid=planFusionGrid(f,10);
    check(grid.resolution==22&&grid.voxels==10648&&std::abs(grid.length_m-.22)<1e-12,"grid padding and units");
    bool rejected=false;try{planFusionGrid(f,.5);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"hard voxel cap");
    CameraProfile camera;camera.fx=camera.fy=400;camera.cx=256;camera.cy=212;
    RegisteredFrame frame;frame.identity.index=1;frame.depth_mm.assign(live_pixels,0);frame.rgb.assign(live_pixels,0);
    const AnchorTriplet anchors{{-.1,.1,1},{.1,.1,1},{-.1,-.1,1}};
    const size_t center=212*live_width+256;
    frame.depth_mm[center]=1000;frame.rgb[center]=0x12abcdef;
    frame.depth_mm[0]=1000; // outside ROI
    frame.depth_mm[center+1]=std::numeric_limits<float>::quiet_NaN();
    frame.depth_mm[center+2]=2000; // below board
    auto input=prepareFusionInput(f,camera,frame,anchors);
    check(input.valid_pixels==1&&input.depth_m[center]==1&&input.depth_m[0]==0&&input.depth_m[center+1]==0&&input.depth_m[center+2]==0,"ROI mask and invalid depth");
    check(input.rgb[3*center]==0xab&&input.rgb[3*center+1]==0xcd&&input.rgb[3*center+2]==0xef,"RGB order");
    check(input.cx==255.5&&input.cy==211.5,"half-pixel correction");
    const auto pose=*estimatePose(f,anchors);
    const auto point=*unprojectRectified(camera,256,212,1000);
    const auto world=pose.toFixtureMm(point)*.001;
    const auto &m=input.world_to_camera;
    check(norm(Vec3{m[0]*world.x+m[1]*world.y+m[2]*world.z+m[3],
      m[4]*world.x+m[5]*world.y+m[6]*world.z+m[7],
      m[8]*world.x+m[9]*world.y+m[10]*world.z+m[11]}-point)<1e-12,"world-to-camera transform direction");
    auto bad=anchors;bad.y_marker=bad.x_marker;
    rejected=false;try{prepareFusionInput(f,camera,frame,bad);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"reject invalid pose");
    std::cout<<"Fusion adapter grid, transform, pixel convention, depth and RGB passed\n";return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
