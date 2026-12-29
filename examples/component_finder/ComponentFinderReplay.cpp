// Offline replay of a finalized acquisition archive. This executable has
// no sensor dependency; it runs the same pose/registration worker without
// preview drops. It still exports observed points, not a finalized mesh/BOM.
#include "keyframe_archive.h"
#include "aruco_observer.h"
#include <charconv>
#include <iostream>

namespace {
using namespace component_finder::scan;
int run(const std::vector<std::filesystem::path> &args){
  if(args.size()==1&&args[0]=="--help"){
    std::cout<<"ComponentFinderReplay <evidence-folder> <new-output-folder> [--max-voxels N]\n"
      <<"Replay a completed CFARCHIVE 1 through the same ordered tracking worker; no sensor needed.\n";return 0;
  }
  if(args.size()!=2&&(args.size()!=4||args[2]!="--max-voxels")){std::cerr<<"Use --help for usage.\n";return 2;}
  try{
    size_t budget=max_voxels;
    if(args.size()==4){
      const auto s=args[3].u8string();const auto n=std::from_chars(s.data(),s.data()+s.size(),budget);
      if(n.ec!=std::errc{}||n.ptr!=s.data()+s.size()||!budget||budget>max_voxels)
        throw std::runtime_error("Invalid voxel budget");
    }
    if(std::filesystem::exists(args[1]))throw std::runtime_error("Output folder already exists");
    KeyframeReader reader(args[0]);
    if(!reader.count())throw std::runtime_error("No archived frames");
    LiveScanWorker worker(reader.fixture(),reader.camera(),detectFixtureMarkers,budget);
    size_t submitted=0;
    while(reader.hasNext()){
      if(!worker.submitWait(reader.next()))break;
      ++submitted;
    }
    worker.finish();
    const auto s=worker.snapshot();
    if(submitted!=reader.count()||s.processed!=submitted||s.superseded||s.abandoned)
      throw std::runtime_error("Replay did not process every archived frame");
    const auto &session=worker.session();
    if(!std::filesystem::create_directory(args[1]))throw std::runtime_error("Output folder already exists");
    const auto write=[&](const char *name,auto emit){
      std::ofstream out(args[1]/name,std::ios::binary);
      if(!out||!emit(out))throw std::runtime_error(std::string("Cannot write ")+name);
      out.close();if(!out)throw std::runtime_error(std::string("Cannot finish ")+name);
    };
    write("camera.cfcamera",[&](auto &out){return writeCameraProfile(out,reader.camera());});
    write("fixture.cffixture",[&](auto &out){return writeFixtureProfile(out,reader.fixture());});
    write("coverage.csv",[&](auto &out){return writeCoverageCsv(out,session);});
    write("coverage.bmp",[&](auto &out){return writeCoverageBmp(out,session);});
    write("registered.ply",[&](auto &out){return writeRegisteredPly(out,session);});
    write("replay_frames.csv",[&](auto &out){
      out.imbue(std::locale::classic());out<<std::setprecision(8);
      out<<"frame_index,host_us,color_sequence,depth_sequence,color_ticks,depth_ticks,marker_count,state,view_id,rms_mm,max_error_mm,roi_points,analysis_ms,used_markers,excluded_marker_id,excluded_error_mm\n";
      for(const auto &e:worker.events()){
        const auto &id=e.identity;
        out<<id.index<<','<<id.host_us<<','<<id.color_sequence<<','<<id.depth_sequence<<','<<id.color_ticks<<','<<id.depth_ticks
           <<','<<e.markers<<','<<trackingName(e.tracking.state)<<',';
        if(e.tracking.pose)out<<e.tracking.view_id<<','<<e.tracking.pose->rms_mm<<','<<e.tracking.pose->max_error_mm;
        else out<<",,";
        out<<','<<e.roi_points<<','<<e.analysis_ms;
        writeMarkerPoseAudit(out,e.tracking.pose);out<<'\n';
      }
      return bool(out);
    });
    write("replay_stats.json",[&](auto &out){
      out.imbue(std::locale::classic());
      out<<"{\n  \"schema\": 1,\n  \"capture_stop_reason\": \""<<reader.reason()<<"\",\n  \"archived_frames\": "<<reader.count()
        <<",\n  \"processed\": "<<s.processed<<",\n  \"pose_rejected\": "<<s.pose_rejected
        <<",\n  \"integrated_frames\": "<<s.integrated_frames<<"\n}\n";
      return bool(out);
    });
    write("summary.json",[&](auto &out){return writeSummary(out,session,reader.side(),&reader.fixture());});
    std::cout<<"Replayed "<<s.processed<<" archived frames, "<<s.integrated_frames<<" integrated. Observed geometry only.\n";
    return s.integrated_frames?0:1;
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
