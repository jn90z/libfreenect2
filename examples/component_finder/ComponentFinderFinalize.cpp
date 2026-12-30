// Sensor-free post-capture measured surface refinement. Consumes only finalized
// archives; no CAD, part lookup, OCR, or camera acquisition. The derived
// consensus cloud is a quality-gated intermediate, not a finalized mesh.
#include "keyframe_archive.h"
#include "aruco_observer.h"
#include "consensus_io.h"
#ifdef CF_OPEN3D_FUSION
#include "open3d_fusion.h"
#include "fusion_keyframes.h"
#include "mesh_evidence.h"
#include "mesh_visibility.h"
#include "rescan_guidance.h"
#endif
#include <charconv>
#include <iostream>

namespace {
using namespace component_finder::scan;
double number(const std::string &value){
  std::istringstream in(value);in.imbue(std::locale::classic());
  double n=0;std::string tail;
  if(!(in>>n)||(in>>tail)||!std::isfinite(n))throw std::runtime_error("Invalid numeric option");
  return n;
}
size_t integer(const std::string &value){
  size_t n=0;const auto r=std::from_chars(value.data(),value.data()+value.size(),n);
  if(r.ec!=std::errc{}||r.ptr!=value.data()+value.size())throw std::runtime_error("Invalid integer option");
  return n;
}
ConsensusConfig options(const std::vector<std::filesystem::path> &args,const Fixture &fixture){
  ConsensusConfig c;c.voxel_mm=fixture.voxel_mm;c.min_views=std::max(2u,fixture.min_views);
  bool explicit_spread=false;std::vector<std::string> used;
  for(size_t i=2;i<args.size();i+=2){
    if(i+1==args.size())throw std::runtime_error("Option value missing");
    const auto key=args[i].u8string(),value=args[i+1].u8string();
    if(std::find(used.begin(),used.end(),key)!=used.end())throw std::runtime_error("Duplicate option");
    used.push_back(key);
    if(key=="--voxel-mm")c.voxel_mm=number(value);
    else if(key=="--max-spread-mm"){c.max_centroid_deviation_mm=number(value);explicit_spread=true;}
    else if(key=="--min-views"){const auto n=integer(value);if(n>64)throw std::runtime_error("Invalid view count");c.min_views=unsigned(n);}
    else if(key=="--max-pairs")c.pair_budget=integer(value);
    else throw std::runtime_error("Unknown option: "+key);
  }
  if(!explicit_spread)c.max_centroid_deviation_mm=c.voxel_mm*.5;
  if(!valid(c))throw std::runtime_error("Invalid consensus configuration");
  return c;
}
int run(const std::vector<std::filesystem::path> &args);
int selfTest(){
  struct Temp {
    std::filesystem::path path;
    ~Temp(){std::error_code ec;std::filesystem::remove_all(path,ec);}
  };
  const auto root=std::filesystem::temp_directory_path()/("cf-finalize-test-"+std::to_string(
    std::chrono::steady_clock::now().time_since_epoch().count()));
  if(!std::filesystem::create_directory(root))throw std::runtime_error("Test temp folder collision");
  Temp temp{root};
  CameraProfile camera;camera.fx=camera.fy=400;camera.cx=256;camera.cy=212;
  FixtureProfile fixture{"synthetic",1,{200,200,10,200,200,5,5,100,10,2,.75},0,
    {{10,0,0,80},{11,200,0,80},{12,0,200,80}}};
  KeyframeWriter writer(root/"evidence",fixture,camera,3);
  const auto dictionary=cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_1000);
  for(unsigned i=0;i<3;++i){
    RegisteredFrame f;f.identity={i+1,i*1000,0,0,0,0};
    f.depth_mm.assign(live_pixels,1000);f.rgb.assign(live_pixels,0xffffff);
    const auto draw=[&](int id,int x,int y){
      cv::Mat marker;cv::aruco::drawMarker(dictionary,id,32,marker,1);
      for(int r=0;r<32;++r)for(int c=0;c<32;++c){
        const uint32_t intensity=marker.at<uint8_t>(r,c);
        f.rgb[size_t(y+r)*live_width+size_t(x+c)]=intensity*0x010101u;
      }
    };
    const int shift=i==2?200:0; // first two frames are identical views
    draw(10,100+shift,230);draw(11,180+shift,230);draw(12,100+shift,150);
    writer.append(f);
  }
  writer.finalize("top","duration");
  const int result=run({root/"evidence",root/"result"});
  if(result!=0)throw std::runtime_error("Synthetic archive detector-to-consensus failed");
  const auto state=archiveText(root/"result"/"model_state.json");
  if(state.find("\"schema\": 2,")==std::string::npos||
     state.find("\"ready_for_automatic_identification\": false")==std::string::npos||
     state.find("\"frames_with_roi_samples\": 3")==std::string::npos||
     state.find("\"single_marker_recovered_frames\": 0,")==std::string::npos||
     state.find("\"consensus_view_policy\": \"voxel_local_fixed_ray_clusters\"")==std::string::npos)
    throw std::runtime_error("Synthetic finalization state invalid");
#ifdef CF_OPEN3D_FUSION
  if(state.find("\"mesh_is_verified_geometry\": false")==std::string::npos||
     state.find("\"mesh_candidate_frames\": 3")==std::string::npos||
     state.find("\"mesh_selection_budget_limited\": false")==std::string::npos||
     !std::filesystem::is_regular_file(root/"result"/"mesh_keyframes.csv")||
     !std::filesystem::is_regular_file(root/"result"/"mesh_evidence.csv")||
     !std::filesystem::is_regular_file(root/"result"/"mesh_visibility.csv")||
     !std::filesystem::is_regular_file(root/"result"/"mesh_visibility_frames.csv")||
     state.find("\"mesh_visibility_frames\": 2,")==std::string::npos||
     state.find("\"mesh_visibility_budget_limited\": false")==std::string::npos||
     !std::filesystem::is_regular_file(root/"result"/"mesh_evidence.ply")||
     !std::filesystem::is_regular_file(root/"result"/"rescan_cells.csv")||
     !std::filesystem::is_regular_file(root/"result"/"rescan_regions.csv")||
     !std::filesystem::is_regular_file(root/"result"/"rescan_map.bmp")||
     !std::filesystem::is_regular_file(root/"result"/"mesh_tiles.csv")||
     !std::filesystem::is_regular_file(root/"result"/"mesh_seams.csv")||
     !std::filesystem::is_regular_file(root/"result"/"mesh_seam_geometry.csv")||
     state.find("\"mesh_seam_geometry_disagreement_count\": 0,")==std::string::npos||
     state.find("\"mesh_tile_frame_culled\": 0,")==std::string::npos||
     state.find("\"mesh_seam_count\": 0,")==std::string::npos||
     state.find("\"rescan_seam_disagreement_cells\": 0,")==std::string::npos||
     state.find("\"rescan_seam_unopposed_cells\": 0,")==std::string::npos||
     state.find("\"mesh_tile_count\": 1,")==std::string::npos||
     state.find("\"rescan_region_count\": ")==std::string::npos||
     state.find("\"mesh_evidence_supported_faces\": 0,")!=std::string::npos||
     state.find("\"mesh_evidence_supported_faces\": ")==std::string::npos||
     state.find("\"mesh_frames\": 2")==std::string::npos||
     !std::filesystem::is_regular_file(root/"result"/"experimental_mesh.ply"))
    throw std::runtime_error("Synthetic archive did not produce mesh");
#endif
  return 0;
}
int run(const std::vector<std::filesystem::path> &args){
  if(args.size()==1&&args[0]=="--self-test"){
    try{return selfTest();}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
  }
  if(args.size()==1&&args[0]=="--help"){
#ifdef CF_OPEN3D_FUSION
    std::cout<<"ComponentFinderMesh <finalized-evidence-folder> <new-output-folder>\n"
#else
    std::cout<<"ComponentFinderFinalize <finalized-evidence-folder> <new-output-folder>\n"
#endif
      <<"  [--voxel-mm 0.5..100] [--min-views 2..64] [--max-spread-mm N] [--max-pairs N]\n"
      <<"Offline voxel-local angular surface consensus; derived observed points, not a final model or BOM.\n";
#ifdef CF_OPEN3D_FUSION
    std::cout<<"ComponentFinderMesh adds an experimental CPU TSDF mesh (8M voxels per tile, at most 256 spatially selected frames).\n";
#endif
    return 0;
  }
  if(args.size()<2){std::cerr<<"Use --help for usage.\n";return 2;}
  try{
    if(std::filesystem::exists(args[1]))throw std::runtime_error("Output folder already exists");
    KeyframeReader reader(args[0]);
    if(!reader.count())throw std::runtime_error("No archived frames");
    const auto config=options(args,reader.fixture().fixture);
    SurfaceConsensus model(reader.fixture().fixture,config);
    PoseTracker tracker(reader.fixture());
#ifdef CF_OPEN3D_FUSION
    // Validate the requested volume before the expensive first pass.
    const auto tile_plan=planFusionTiles(reader.fixture().fixture,config.voxel_mm);
    const FusionFootprintGrid footprint_grid(reader.fixture().fixture);
    std::vector<FusionCandidate> candidates;candidates.reserve(reader.count());
#endif
    size_t processed=0,rejected=0,recovered_markers=0;
    std::ostringstream frames;frames.imbue(std::locale::classic());frames<<std::setprecision(8);
    frames<<"frame_index,marker_count,state,view_id,rms_mm,max_error_mm,roi_points,used_markers,excluded_marker_id,excluded_error_mm\n";
    while(reader.hasNext()){
      const auto f=reader.next();
      const auto gray=grayImage(f);
      const auto obs=detectFixtureMarkers(reader.fixture(),reader.camera(),gray,f.depth_mm);
      const auto tracking=tracker.update(obs);
      size_t accepted=0;
      if(tracking.pose){
        if(tracking.pose->excluded_marker)++recovered_markers;
        const auto points=sampleRectifiedKinect(reader.camera(),f);
        accepted=model.addFrame(points,tracking.pose->anchors,tracking.view_id);
#ifdef CF_OPEN3D_FUSION
        if(accepted){
          const auto cells=footprint_grid.measure(reader.fixture().fixture,points,tracking.pose->anchors);
          if(footprintCount(cells))candidates.push_back({processed+1,f.identity.index,reader.lastFrameCrc(),
            tracking.pose->anchors,tracking.view_id,tracking.pose->rms_mm,accepted,cells,bool(tracking.pose->excluded_marker)});
        }
#endif
      }
      else ++rejected;
      frames<<f.identity.index<<','<<obs.size()<<','<<trackingName(tracking.state)<<',';
      if(tracking.pose)frames<<tracking.view_id<<','<<tracking.pose->rms_mm<<','<<tracking.pose->max_error_mm;
      else frames<<",,";
      frames<<','<<accepted;writeMarkerPoseAudit(frames,tracking.pose);frames<<'\n';
      ++processed;
      if(processed%50==0)std::cout<<"Processed "<<processed<<'/'<<reader.count()<<" archived frames ("<<model.pairs()<<" voxel/view pairs)\n";
    }
    if(processed!=reader.count())throw std::runtime_error("Incomplete archive processing");
    const auto counts=model.counts();
#ifdef CF_OPEN3D_FUSION
    // Compute mesh before publishing any results. Single-view fusion cannot
    // substitute for the independent measured-consensus quality report.
    if(!counts.supported)throw std::runtime_error("No independently supported measured voxels");
    const auto selection=selectFusionKeyframes(candidates);
    if(selection.indices.empty())throw std::runtime_error("No usable fusion candidates");
    const MeshEvidenceIndex mesh_evidence(reader.fixture().fixture,model);
    std::vector<Pose> selected_poses;
    for(auto i:selection.indices){
      const auto pose=estimatePose(reader.fixture().fixture,candidates[i].anchors);
      if(!pose)throw std::runtime_error("Invalid selected fusion pose");
      selected_poses.push_back(*pose);
    }
    const auto reconstruction=reconstructTiles(reader.fixture().fixture,reader.camera(),tile_plan,
      selection.indices.size(),[&](size_t i){
        const auto &c=candidates[selection.indices[i]];
        return std::make_pair(reader.reread(c.ordinal,c.crc,c.frame_index),c.anchors);
      },max_mesh_audit_triangles,[&](const FusionTile &tile,size_t i){
        return tile_plan.tiles.size()==1||tileMayIntersectCamera(tile,reader.camera(),selected_poses.at(i));
      });
    const auto &mesh=reconstruction.mesh;
    if(mesh->triangles_.size()>max_mesh_audit_triangles)
      throw std::runtime_error("Mesh audit triangle budget exceeded; use coarser voxel size");
    const auto triangleAt=[&](size_t i){
      std::array<Vec3,3> points;
      for(int j=0;j<3;++j){
        const auto &v=mesh->vertices_.at(size_t(mesh->triangles_.at(i)[j]));
        points[size_t(j)]={v.x()*1000,v.y()*1000,v.z()*1000};
      }
      return points;
    };
    const auto visibility=auditMeshVisibility(reader.fixture().fixture,reader.camera(),mesh->triangles_.size(),
      selection.indices.size(),config.voxel_mm,[&](size_t i){
        const auto &c=candidates[selection.indices[i]];
        return std::make_pair(reader.reread(c.ordinal,c.crc,c.frame_index),c.anchors);
      },triangleAt);
    VisibilityTotals visibility_totals;
    MeshEvidenceTotals evidence_totals;
    RescanMap rescan(reader.fixture().fixture,model);
#endif
    // Never create an apparent finalization output if processing failed or
    // the explicit memory budget was exhausted.
    if(!std::filesystem::create_directory(args[1]))throw std::runtime_error("Output folder already exists");
    const auto write=[&](const char *name,auto emit){
      std::ofstream out(args[1]/name,std::ios::binary);
      if(!out||!emit(out))throw std::runtime_error(std::string("Cannot write ")+name);
      out.close();if(!out)throw std::runtime_error(std::string("Cannot finish ")+name);
    };
    write("camera.cfcamera",[&](auto &out){return writeCameraProfile(out,reader.camera());});
    write("fixture.cffixture",[&](auto &out){return writeFixtureProfile(out,reader.fixture());});
    write("source.txt",[&](auto &out){
      out<<std::filesystem::absolute(args[0]).u8string()<<'\n';return bool(out);
    });
    write("consensus_frames.csv",[&](auto &out){out<<frames.str();return bool(out);});
    write("voxel_evidence.csv",[&](auto &out){return writeConsensusCsv(out,model);});
    write("consensus.ply",[&](auto &out){return writeConsensusPly(out,model);});
#ifdef CF_OPEN3D_FUSION
    write("mesh_keyframes.csv",[&](auto &out){
      out.imbue(std::locale::classic());out<<std::setprecision(10);
      out<<"archive_ordinal,frame_index,view_id,rms_mm,roi_points,footprint_cells,greedy_rank,selected,recovered_marker_fit\n";
      for(size_t i=0;i<candidates.size();++i){
        const auto &c=candidates[i];
        out<<c.ordinal<<','<<c.frame_index<<','<<c.view<<','<<c.rms_mm<<','<<c.roi_points<<','
           <<footprintCount(c.footprint)<<','<<selection.rank[i]<<','<<(selection.rank[i]?"true":"false")<<','<<(c.recovered_marker_fit?"true":"false")<<'\n';
      }
      return bool(out);
    });
    {
      std::ofstream csv(args[1]/"mesh_evidence.csv",std::ios::binary);
      std::ofstream ply(args[1]/"mesh_evidence.ply",std::ios::binary);
      if(!csv||!ply)throw std::runtime_error("Cannot open mesh evidence output");
      evidence_totals=writeMeshEvidence(csv,ply,mesh_evidence,mesh->triangles_.size(),triangleAt,
        [&](const TriangleEvidence &face){rescan.addFace(face);});
      csv.close();ply.close();
      if(!csv||!ply)throw std::runtime_error("Cannot finish mesh evidence output");
    }
    write("mesh_visibility.csv",[&](auto &out){visibility_totals=writeMeshVisibility(out,visibility);return bool(out);});
    write("mesh_visibility_frames.csv",[&](auto &out){
      out.imbue(std::locale::classic());out<<"archive_ordinal,frame_index\n";
      for(auto i:visibility.selected_indices){const auto &c=candidates[selection.indices[i]];out<<c.ordinal<<','<<c.frame_index<<'\n';}
      return bool(out);
    });
    write("mesh_tiles.csv",[&](auto &out){
      out.imbue(std::locale::classic());out<<std::setprecision(10);
      out<<"tile_index,x_min_mm,y_min_mm,x_max_mm,y_max_mm,volume_voxels,frame_integrations,owned_triangles,culled_frames,elapsed_ms\n";
      for(size_t i=0;i<tile_plan.tiles.size();++i){
        const auto &t=tile_plan.tiles[i];
        out<<i<<','<<t.x0_mm<<','<<t.y0_mm<<','<<t.x1_mm<<','<<t.y1_mm<<','<<t.grid.voxels<<','
           <<reconstruction.tile_integrations[i]<<','<<reconstruction.tile_faces[i]<<','
           <<reconstruction.unique_frames-reconstruction.tile_integrations[i]<<','<<reconstruction.tile_elapsed_ms[i]<<'\n';
      }
      return bool(out);
    });
    write("mesh_seams.csv",[&](auto &out){
      out.imbue(std::locale::classic());out<<std::setprecision(10);
      out<<"first_tile,second_tile,axis,coordinate_mm,along_min_mm,along_max_mm,first_strip_faces,second_strip_faces,state\n";
      for(const auto &s:reconstruction.seams)
        out<<s.first<<','<<s.second<<','<<s.axis<<','<<s.coordinate_mm<<','<<s.along_min_mm<<','
           <<s.along_max_mm<<','<<s.first_faces<<','<<s.second_faces<<','<<s.state()<<'\n';
      return bool(out);
    });
    write("mesh_seam_geometry.csv",[&](auto &out){
      out.imbue(std::locale::classic());out<<std::setprecision(10);
      out<<"first_tile,second_tile,axis,coordinate_mm,along_min_mm,along_max_mm,first_segments,second_segments,first_coplanar,second_coplanar,samples,distance_disagreements,normal_samples,normal_disagreements,rms_mm,max_mm,max_normal_deg,distance_limit_mm,normal_limit_deg,state\n";
      for(const auto &r:reconstruction.seam_geometry){
        const auto &s=r.seam;
        out<<s.first<<','<<s.second<<','<<s.axis<<','<<s.coordinate_mm<<','<<s.along_min_mm<<','<<s.along_max_mm<<','
           <<r.first_segments<<','<<r.second_segments<<','<<r.first_coplanar<<','<<r.second_coplanar<<','
           <<r.samples<<','<<r.distance_disagreements<<','<<r.normal_samples<<','<<r.normal_disagreements<<',';
        if(r.rms_mm)out<<*r.rms_mm;
        out<<',';if(r.max_mm)out<<*r.max_mm;
        out<<',';if(r.max_normal_deg)out<<*r.max_normal_deg;
        out<<','<<r.distance_limit_mm<<','<<r.normal_limit_deg<<','<<r.state()<<'\n';
      }
      return bool(out);
    });
    for(const auto &seam:reconstruction.seam_geometry)rescan.addSeam(seam);
    rescan.finalize();
    write("rescan_cells.csv",[&](auto &out){return writeRescanCells(out,rescan);});
    write("rescan_regions.csv",[&](auto &out){return writeRescanRegions(out,rescan);});
    write("rescan_map.bmp",[&](auto &out){return writeRescanBmp(out,rescan);});
    if(!open3d::io::WriteTriangleMesh((args[1]/"experimental_mesh.ply").u8string(),*mesh))
      throw std::runtime_error("Cannot write experimental mesh");
#endif
    write("model_state.json",[&](auto &out){
      out.imbue(std::locale::classic());out<<std::setprecision(10);
      out<<"{\n  \"schema\": 2,\n  \"stage\": \"measured_consensus\",\n";
#ifdef CF_OPEN3D_FUSION
      out<<"  \"experimental_mesh\": \"experimental_mesh.ply\",\n"
         <<"  \"mesh_backend\": \"Open3D 0.18.0 CPU UniformTSDFVolume\",\n"
         <<"  \"mesh_units\": \"meters\",\n"
         <<"  \"mesh_frames\": "<<reconstruction.unique_frames<<",\n"
         <<"  \"mesh_candidate_frames\": "<<candidates.size()<<",\n"
         <<"  \"mesh_selection_grid_columns\": "<<footprint_grid.columns<<",\n"
         <<"  \"mesh_selection_grid_rows\": "<<footprint_grid.rows<<",\n"
         <<"  \"mesh_selection_observed_cells\": "<<selection.observed_cells<<",\n"
         <<"  \"mesh_selection_selected_cells\": "<<selection.selected_cells<<",\n"
         <<"  \"mesh_selection_observed_view_cells\": "<<selection.observed_view_cells<<",\n"
         <<"  \"mesh_selection_selected_view_cells\": "<<selection.selected_view_cells<<",\n"
         <<"  \"mesh_selection_budget_limited\": "<<(selection.budget_limited?"true":"false")<<",\n"
         <<"  \"mesh_voxels\": "<<tile_plan.peak_voxels<<",\n"
         <<"  \"mesh_tile_count\": "<<tile_plan.tiles.size()<<",\n"
         <<"  \"mesh_total_tile_voxels\": "<<tile_plan.total_voxels<<",\n"
         <<"  \"mesh_tile_frame_integrations\": "<<reconstruction.total_integrations<<",\n"
         <<"  \"mesh_tile_frame_culled\": "<<tile_plan.tiles.size()*reconstruction.unique_frames-reconstruction.total_integrations<<",\n"
         <<"  \"mesh_potential_voxel_frame_visits\": "<<reconstruction.voxel_frame_visits<<",\n"
         <<"  \"mesh_reconstruction_elapsed_ms\": "<<reconstruction.elapsed_ms<<",\n"
         <<"  \"mesh_seams_csv\": \"mesh_seams.csv\",\n"
         <<"  \"mesh_seam_count\": "<<reconstruction.seams.size()<<",\n"
         <<"  \"mesh_one_sided_seams\": "<<std::count_if(reconstruction.seams.begin(),reconstruction.seams.end(),[](const TileSeam &s){return bool(s.first_faces)!=bool(s.second_faces);})<<",\n"
         <<"  \"mesh_seam_geometry_csv\": \"mesh_seam_geometry.csv\",\n"
         <<"  \"mesh_seam_geometry_disagreement_count\": "<<std::count_if(reconstruction.seam_geometry.begin(),reconstruction.seam_geometry.end(),[](const SeamComparison &s){return std::string(s.state())=="disagreement";})<<",\n"
         <<"  \"mesh_seam_geometry_budget_limited_count\": "<<std::count_if(reconstruction.seam_geometry.begin(),reconstruction.seam_geometry.end(),[](const SeamComparison &s){return s.limited;})<<",\n"
         <<"  \"mesh_tiles_csv\": \"mesh_tiles.csv\",\n"
         <<"  \"mesh_seams_validated\": false,\n"
         <<"  \"mesh_triangles\": "<<mesh->triangles_.size()<<",\n"
         <<"  \"mesh_visibility_csv\": \"mesh_visibility.csv\",\n"
         <<"  \"mesh_visibility_frames_csv\": \"mesh_visibility_frames.csv\",\n"
         <<"  \"mesh_visibility_frames\": "<<visibility.selected_indices.size()<<",\n"
         <<"  \"mesh_visibility_available_frames\": "<<visibility.available_frames<<",\n"
         <<"  \"mesh_visibility_face_frame_tests\": "<<visibility.faces.size()*visibility.selected_indices.size()<<",\n"
         <<"  \"mesh_visibility_budget_limited\": "<<(visibility.budgetLimited()?"true":"false")<<",\n"
         <<"  \"mesh_visibility_depth_tolerance_mm\": "<<visibility.tolerance_mm<<",\n"
         <<"  \"mesh_visibility_front_angle_deg\": 60,\n"
         <<"  \"mesh_visibility_front_faces\": "<<visibility_totals.front_faces<<",\n"
         <<"  \"mesh_visibility_grazing_only_faces\": "<<visibility_totals.grazing_only_faces<<",\n"
         <<"  \"mesh_visibility_backface_only_faces\": "<<visibility_totals.backface_only_faces<<",\n"
         <<"  \"mesh_visibility_unmatched_faces\": "<<visibility_totals.unmatched_faces<<",\n"
         <<"  \"mesh_visibility_conflict_faces\": "<<visibility_totals.conflict_faces<<",\n"
         <<"  \"mesh_visibility_occluded_faces\": "<<visibility_totals.occluded_faces<<",\n"
         <<"  \"mesh_evidence_csv\": \"mesh_evidence.csv\",\n"
         <<"  \"mesh_evidence_preview\": \"mesh_evidence.ply\",\n"
         <<"  \"mesh_evidence_radius_mm\": "<<mesh_evidence.radiusMm()<<",\n"
         <<"  \"mesh_evidence_samples_per_face\": 7,\n"
         <<"  \"mesh_evidence_supported_faces\": "<<evidence_totals.faces[0]<<",\n"
         <<"  \"mesh_evidence_insufficient_faces\": "<<evidence_totals.faces[1]<<",\n"
         <<"  \"mesh_evidence_unknown_faces\": "<<evidence_totals.faces[2]<<",\n"
         <<"  \"mesh_evidence_disagreement_faces\": "<<evidence_totals.faces[3]<<",\n"
         <<"  \"mesh_evidence_supported_area_mm2\": "<<evidence_totals.area_mm2[0]<<",\n"
         <<"  \"mesh_evidence_insufficient_area_mm2\": "<<evidence_totals.area_mm2[1]<<",\n"
         <<"  \"mesh_evidence_unknown_area_mm2\": "<<evidence_totals.area_mm2[2]<<",\n"
         <<"  \"mesh_evidence_disagreement_area_mm2\": "<<evidence_totals.area_mm2[3]<<",\n"
         <<"  \"rescan_cells_csv\": \"rescan_cells.csv\",\n"
         <<"  \"rescan_regions_csv\": \"rescan_regions.csv\",\n"
         <<"  \"rescan_map_bmp\": \"rescan_map.bmp\",\n"
         <<"  \"rescan_region_count\": "<<rescan.regions().size()<<",\n"
         <<"  \"rescan_seam_disagreement_cells\": "<<std::count_if(rescan.cells().begin(),rescan.cells().end(),[](const RescanCell &c){return c.seam_issues[0]||c.seam_issues[1];})<<",\n"
         <<"  \"rescan_seam_unopposed_cells\": "<<std::count_if(rescan.cells().begin(),rescan.cells().end(),[](const RescanCell &c){return c.seam_issues[2]>0;})<<",\n"
         <<"  \"rescan_grid_columns\": "<<rescan.columns()<<",\n"
         <<"  \"rescan_grid_rows\": "<<rescan.rows()<<",\n"
         <<"  \"mesh_is_verified_geometry\": false,\n";
#endif
      out<<"  \"side\": \""<<reader.side()
         <<"\",\n  \"capture_stop_reason\": \""<<reader.reason()
         <<"\",\n  \"processed_frames\": "<<processed<<",\n  \"pose_rejected_frames\": "<<rejected
         <<",\n  \"single_marker_recovered_frames\": "<<recovered_markers
         <<",\n  \"frames_with_roi_samples\": "<<model.acceptedFrames()<<",\n  \"accepted_samples\": "<<model.acceptedSamples()
         <<",\n  \"voxel_mm\": "<<config.voxel_mm<<",\n  \"min_views\": "<<config.min_views
         <<",\n  \"max_centroid_deviation_mm\": "<<config.max_centroid_deviation_mm<<",\n  \"consensus_view_policy\": \"voxel_local_fixed_ray_clusters\",\n  \"consensus_view_separation_deg\": "<<local_view_angle_deg
         <<",\n  \"voxel_view_budget\": "<<config.pair_budget
         <<",\n  \"voxel_view_pairs\": "<<model.pairs()<<",\n  \"observed_voxels\": "<<counts.observed
         <<",\n  \"supported_voxels\": "<<counts.supported<<",\n  \"insufficient_view_voxels\": "<<counts.insufficient_views
         <<",\n  \"disagreement_voxels\": "<<counts.disagreement
         <<",\n  \"geometry_complete\": false,\n  \"ready_for_automatic_identification\": false,\n  \"bom_complete\": false\n}\n";
      return bool(out);
    });
    std::cout<<"Supported "<<counts.supported<<" of "<<counts.observed<<" observed voxels; "
      <<counts.insufficient_views<<" need more views; "<<counts.disagreement<<" disagree. Derived points only.\n";
    return counts.supported?0:1;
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
