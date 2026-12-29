// Offline detector for synchronized viewer bundles. Emits one CFSCAN 3 row;
// the main scan engine owns tracking continuity and the decision to integrate.
#include "camera_io.h"
#include "aruco_observer.h"
#include <iostream>

namespace {
using namespace component_finder::scan;
void check(bool ok,const char *message){if(!ok)throw std::runtime_error(message);}
int selfTest(){
  CameraProfile camera;camera.fx=camera.fy=400;camera.cx=256;camera.cy=212;
  FixtureProfile fixture{"synthetic",1,{200,200,10,200,200,5,5,100,2,2,.75},0,
    {{10,0,0,80},{11,200,0,80},{12,0,200,80},{13,200,200,80},{14,400,100,80}}};
  std::vector<uint8_t> gray(size_t(camera.width)*camera.height,255);
  std::vector<float> depth(gray.size(),1000);
  const auto dictionary=cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_1000);
  // Marker centers 80 pixels apart = 200 mm at 1 m depth and fx=400.
  const auto draw=[&](int id,int x,int y){
    cv::Mat image;cv::aruco::drawMarker(dictionary,id,32,image,1);
    for(int r=0;r<32;++r)for(int c=0;c<32;++c)
      gray[size_t(y+r)*camera.width+size_t(x+c)]=image.at<uint8_t>(r,c);
  };
  draw(10,150,230);draw(11,230,230);draw(12,150,150);draw(13,230,150);draw(14,310,190);
  auto observations=detectFixtureMarkers(fixture,camera,gray,depth);
  check(observations.size()==5,"Synthetic ArUco detection");
  check(bool(fitMarkerPose(fixture,observations)),"Synthetic detector-to-pose fit");
  // One marker has a consistent but wrong depth patch. The detector
  // must preserve it as evidence; the redundant metric fit excludes it.
  for(int y=150;y<182;++y)for(int x=230;x<262;++x)depth[size_t(y)*camera.width+size_t(x)]=1050;
  observations=detectFixtureMarkers(fixture,camera,gray,depth);
  const auto recovered=fitMarkerPoseRobust(fixture,observations);
  check(observations.size()==5&&recovered&&recovered->used_markers==4&&
    recovered->excluded_marker==13,"Synthetic detector-to-robust-pose fit");
  std::fill(depth.begin(),depth.end(),0);
  check(detectFixtureMarkers(fixture,camera,gray,depth).empty(),"Invalid depth rejected");
  std::cout<<"OpenCV detector-to-pose self-test passed\n";return 0;
}
int run(const std::vector<std::filesystem::path> &args){
  try{
    if(args.size()==1&&args[0]=="--self-test")return selfTest();
    if(args.size()==1&&args[0]=="--help"){
      std::cout<<"ComponentFinderObserve <fixture.cffixture> <frame.cfbundle>\n"
        <<"Emits one CFSCAN 3 manifest row from a completed local viewer bundle (DICT_4X4_1000).\n";return 0;
    }
    if(args.size()!=2){std::cerr<<"Use --help for usage.\n";return 2;}
    std::ifstream fixture_file(args[0],std::ios::binary);
    const auto fixture=readFixtureProfile(fixture_file);
    const auto bundle=std::filesystem::absolute(args[1]);
    std::ifstream complete(bundle/"complete.txt",std::ios::binary);
    if(line(complete,100)!="CFBUNDLE 1"||complete.peek()!=std::char_traits<char>::eof()||complete.bad())
      throw std::runtime_error("Incomplete or unsupported synchronized bundle");
    std::ifstream camera_file(bundle/"camera.cfcamera",std::ios::binary);
    const auto camera=readCameraProfile(camera_file);
    std::ifstream depth_file(bundle/"undistorted.pfm",std::ios::binary),image_file(bundle/"registered.bmp",std::ios::binary);
    const auto depth=readKinectDepthPfm(depth_file,camera);
    const auto gray=readRegisteredGray(image_file,camera);
    const auto cloud=bundle/"cloud.ply";
    if(!std::filesystem::is_regular_file(cloud))throw std::runtime_error("Missing bundle cloud");
    const auto observations=detectFixtureMarkers(fixture,camera,gray,depth);
    const auto fit=fitMarkerPoseRobust(fixture,observations);
    std::cerr<<observations.size()<<" usable detected marker centers; pose "
      <<(fit?"accepted":"unavailable (scan will skip this row)");
    if(fit&&fit->excluded_marker)std::cerr<<"; excluded marker "<<*fit->excluded_marker
      <<" ("<<*fit->excluded_error_mm<<" mm residual)";
    std::cerr<<'\n';
    std::cout.imbue(std::locale::classic());std::cout<<std::setprecision(std::numeric_limits<double>::max_digits10)
      <<std::quoted(cloud.u8string())<<' '<<observations.size();
    for(const auto &o:observations)std::cout<<' '<<o.id<<' '<<o.camera_m.x<<' '<<o.camera_m.y<<' '<<o.camera_m.z;
    std::cout<<'\n';
    return std::cout?0:1;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
}
#ifdef _WIN32
int wmain(int argc,wchar_t **argv){
  std::vector<std::filesystem::path> args;for(int i=1;i<argc;++i)args.emplace_back(argv[i]);return run(args);
}
#else
int main(int argc,char **argv){
  std::vector<std::filesystem::path> args;for(int i=1;i<argc;++i)args.emplace_back(argv[i]);return run(args);
}
#endif
