// First real-data scan-session entry point: deterministic offline processing of
// captured Kinect PLY frames. The same Session API will serve the live adapter.
// No user data is uploaded; no network or heavyweight reconstruction dependency.
#include "scan_io.h"
#include <iostream>
namespace {
using namespace component_finder::scan;
int run(const std::vector<std::filesystem::path> &args){
  if(args.size()==1&&args[0]=="--help"){
    std::cout<<"ComponentFinderScan <fixture-manifest.cfscan> <new-output-folder>\n"
      <<"Local Kinect PLY registration and planar coverage; not a complete 3D reconstruction.\n";return 0;
  }
  if(args.size()!=2){std::cerr<<"Use --help for usage.\n";return 2;}
  try{
    std::ifstream config(args[0],std::ios::binary);
    if(!config)throw std::runtime_error("Cannot read scan manifest");
    auto manifest=readManifest(config);Session session(manifest.fixture);
    for(const auto &f:manifest.frames){
      const auto path=f.path.is_absolute()?f.path:args[0].parent_path()/f.path;
      std::ifstream input(path,std::ios::binary);
      if(!input)throw std::runtime_error("Cannot read frame: "+path.u8string());
      auto points=readViewerPly(input);
      const auto accepted=session.addFrame(points,f.anchors,f.view_id);
      const auto c=session.coverage();
      std::cout<<"Frame "<<path.filename().u8string()<<": "<<accepted<<" ROI samples; planar coverage "
        <<100*c.observedFraction()<<"%, multi-view "<<100*c.reviewedFraction()<<"%\n";
    }
    if(!session.acceptedFrames())throw std::runtime_error("No measured points within fixture ROI");
    // Create a fresh destination only after all inputs have been validated.
    // Never overwrite an existing project or source scan.
    if(!std::filesystem::create_directory(args[1]))throw std::runtime_error("Output folder already exists");
    const auto write=[&](const char *name,auto emit){
      std::ofstream out(args[1]/name,std::ios::binary);
      if(!out||!emit(out))throw std::runtime_error(std::string("Cannot write ")+name);
      out.close();if(!out)throw std::runtime_error(std::string("Cannot finish ")+name);
    };
    write("coverage.csv",[&](auto &out){return writeCoverageCsv(out,session);});
    write("coverage.bmp",[&](auto &out){return writeCoverageBmp(out,session);});
    write("registered.ply",[&](auto &out){return writeRegisteredPly(out,session);});
    // Summary last: its presence means the prior output writes succeeded.
    write("summary.json",[&](auto &out){return writeSummary(out,session,manifest.side);});
    std::cout<<"Local outputs saved. A coverage target is not proof of complete geometry or BOM.\n";
    return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<"\n";return 1;}
}
}
#ifdef _WIN32
// Use wide command-line paths on Windows; the native CRT narrow argv is lossy.
int wmain(int argc,wchar_t **argv){
  std::vector<std::filesystem::path> args;for(int i=1;i<argc;++i)args.emplace_back(argv[i]);return run(args);
}
#else
int main(int argc,char **argv){
  std::vector<std::filesystem::path> args;for(int i=1;i<argc;++i)args.emplace_back(argv[i]);return run(args);
}
#endif
