#include "component_finder/camera_io.h"
#include "component_finder/marker_observation.h"
#include <iostream>
using namespace component_finder::scan;
static void check(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
int main(){
  try{
    Fixture f{20,20,10,100,100,1,5,100,2,2,.75};
    const AnchorTriplet a{{0,0,1},{.1,0,1},{0,-.1,1}};
    auto pose=estimatePose(f,a);check(bool(pose),"valid anchor pose");
    auto p=pose->toFixtureMm({.005,-.005,.995});
    check(std::abs(p.x-5)<1e-8&&std::abs(p.y-5)<1e-8&&std::abs(p.z-5)<1e-8,"metric coordinate conversion");
    auto bad=a;bad.y_marker={0,.1,1};check(!estimatePose(f,bad),"reversed pose rejected");
    bad=a;bad.x_marker={.2,0,1};check(!estimatePose(f,bad),"bad scale rejected");
    bad=a;bad.y_marker={.05,-.0866,1};check(!estimatePose(f,bad),"nonorthogonal anchors rejected");
    Session s(f);
    const std::vector<Sample> first={{{.005,-.005,.995},{255,0,0}},{{.015,-.005,1},{0,255,0}},
      {{.005,-.015,1},{0,0,255}},{{-.1,-.01,1},{0,0,0}},{{.005,-.005,2},{0,0,0}}};
    check(s.addFrame(first,a,0)==3,"ROI clipping");
    auto c=s.coverage();check(c.cells==4&&c.observed_cells==3&&c.reviewed_cells==0&&!c.target_met,"single view coverage");
    s.addFrame(first,a,0);check(s.coverage().reviewed_cells==0&&s.cloud().size()==3,"duplicate viewpoint cannot promote coverage");
    // Another camera position, same fixture coordinate frame. The pose should
    // align translated observations into the original three voxels.
    const AnchorTriplet moved{{.2,0,1},{.3,0,1},{.2,-.1,1}};
    auto again=first;for(auto &p:again)p.position.x+=.2;
    s.addFrame(again,moved,1);
    c=s.coverage();check(c.reviewed_cells==3&&c.target_met&&s.cloud().size()==3,"registration and multi-view target");
    check(s.cells()[3].samples==0,"missing region remains missing");
    check(s.processedSamples()==15&&s.acceptedSamples()==9,"sample telemetry");
    Session limited(f,1);
    std::vector<Sample> one{first.front()};
    limited.addFrame(one,a,0);limited.addFrame(one,a,0);
    check(limited.cloud().size()==1&&!limited.cloudLimited(),"duplicate voxel at capacity is not truncation");
    limited.addFrame(first,a,1);
    check(limited.cloud().size()==1&&limited.cloudLimited()&&limited.coverage().observed_cells==3&&!limited.coverage().target_met,"budget truncation visible without losing coverage evidence");
    bool rejected=false;try{s.addFrame(first,bad,2);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected&&s.acceptedFrames()==3,"bad pose does not alter session");
    std::ostringstream csv,summary,registered,bmp;
    check(writeCoverageCsv(csv,s)&&csv.str().find("unobserved")!=std::string::npos,"missing coverage output");
    check(writeSummary(summary,s,"top")&&summary.str().find("\"geometry_complete\": false")!=std::string::npos,"no false completion");
    check(writeCoverageBmp(bmp,s)&&bmp.str().substr(0,2)=="BM","coverage image");
    check(writeRegisteredPly(registered,s)&&registered.str().find("element vertex 3")!=std::string::npos,"observed cloud output");
    const std::string plyHeader="ply\nformat binary_little_endian 1.0\ncomment units meters; Kinect depth camera coordinates\n"
      "element vertex 1\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
    std::ostringstream raw;raw<<plyHeader;writeFloat(raw,.005f);writeFloat(raw,-.005f);writeFloat(raw,.995f);
    raw.write("\x01\x02\x03",3);
    std::istringstream input(raw.str());auto loaded=readViewerPly(input);
    check(loaded.size()==1&&loaded[0].rgb[1]==2&&std::abs(loaded[0].position.z-.995)<1e-6,"viewer PLY decoder");
    rejected=false;std::istringstream truncated(raw.str().substr(0,raw.str().size()-1));
    try{readViewerPly(truncated);}catch(const std::runtime_error&){rejected=true;}
    check(rejected,"truncated input rejected");
    std::istringstream manifest("CFSCAN 1\ntop 20 20 10 100 100 1 5 100 2 2 .75\n"
      "\"one file.ply\" 0 0 0 1 .1 0 1 0 -.1 1");
    auto config=readManifest(manifest);check(config.frames.size()==1&&config.frames[0].path.filename()=="one file.ply","manifest and quoted path");
    FixtureProfile profile{"stencil-test",2,f,1.6,{{10,0,0,10},{11,100,0,10},{12,0,100,10}}};
    check(valid(profile),"fixture profile");
    auto adjusted=boardAnchors(profile,a);
    check(adjusted&&std::abs(adjusted->origin.z-.9984)<1e-10,"board plane offset direction");
    auto board_pose=estimatePose(f,*adjusted);
    check(std::abs(board_pose->toFixtureMm({.005,-.005,.9984}).z)<1e-8,"board plane height zero");
    std::ostringstream profile_bytes;check(writeFixtureProfile(profile_bytes,profile),"serialize fixture");
    std::istringstream profile_input(profile_bytes.str());auto parsed=readFixtureProfile(profile_input);
    check(parsed.id==profile.id&&parsed.revision==2&&parsed.board_plane_offset_mm==1.6&&parsed.markers.size()==3,"profile round trip");
    auto malformed=profile;malformed.markers[1].id=10;check(!valid(malformed),"duplicate marker ID");
    malformed=profile;malformed.markers[1].x_mm=90;check(!valid(malformed),"inconsistent baseline");
    malformed=profile;malformed.markers.push_back({13,1,1,10});check(!valid(malformed),"overlapping markers");
    malformed=profile;malformed.revision=0;check(!valid(malformed),"missing revision");
    malformed=profile;malformed.board_plane_offset_mm=101;check(!valid(malformed),"invalid plane offset");
    rejected=false;std::istringstream extra_profile(profile_bytes.str()+"extra");
    try{readFixtureProfile(extra_profile);}catch(const std::runtime_error&){rejected=true;}
    check(rejected,"profile trailing data rejected");
    std::ostringstream metadata;check(writeSummary(metadata,s,"top",&profile)&&
      metadata.str().find("\"fixture_revision\": 2")!=std::string::npos,"fixture provenance");
    profile.markers.push_back({13,100,100,10});
    profile.roi_x_mm=20;profile.roi_y_mm=30;
    const auto make_observations=[&](Vec3 origin,Vec3 x,Vec3 y){
      std::vector<MarkerObservation> observations;
      for(const auto &m:profile.markers)
        observations.push_back({m.id,plus(plus(origin,x*(m.x_mm/1000)),y*(m.y_mm/1000))});
      return observations;
    };
    auto observations=make_observations({0,0,1},{1,0,0},{0,-1,0});
    auto fit=fitMarkerPose(profile,observations);
    check(fit&&fit->rms_mm<1e-8,"multi-marker rigid pose");
    auto roi_pose=estimatePose(f,fit->anchors);
    check(roi_pose&&norm(roi_pose->toFixtureMm({.02,-.03,.9984}))<1e-8,"independent gauge and ROI origin");
    // Missing original origin marker is fine if the visible subset spans a plane.
    auto subset=observations;subset.erase(subset.begin());
    check(bool(fitMarkerPose(profile,subset)),"partial marker visibility");
    auto corrupt=observations;corrupt.back().camera_m.z+=.03;
    check(!fitMarkerPose(profile,corrupt),"inconsistent marker rejected");
    corrupt=observations;corrupt.back().id=10;
    check(!fitMarkerPose(profile,corrupt),"duplicate observation rejected");
    corrupt=observations;corrupt.back().id=999;
    check(!fitMarkerPose(profile,corrupt),"unknown observation rejected");
    corrupt=observations;for(auto &o:corrupt)o.camera_m=o.camera_m*1.2;
    check(!fitMarkerPose(profile,corrupt),"no forced metric scaling");
    auto mirrored=make_observations({0,0,1},{1,0,0},{0,1,0});
    check(!fitMarkerPose(profile,mirrored),"mirrored board rejected");
    const double c45=std::sqrt(.5);
    auto tilted=make_observations({.1,0,1},{c45,0,c45},{0,-1,0});
    auto tilted_fit=fitMarkerPose(profile,tilted);
    check(tilted_fit&&tilted_fit->max_error_mm<1e-8,"oblique pose");
    const auto tilted_pose=estimatePose(f,tilted_fit->anchors);
    check(tilted_pose&&norm(tilted_pose->x_axis-Vec3{c45,0,c45})<1e-8,"oblique axis");
    PoseTracker tracker(profile);
    check(tracker.update({}).state==TrackingState::unavailable,"initial missing markers");
    auto acquired=tracker.update(observations);
    check(acquired.pose&&acquired.state==TrackingState::acquired,"tracking acquisition");
    check(tracker.update(observations).view_id==acquired.view_id,"same view reused");
    check(tracker.update({}).state==TrackingState::lost,"tracking loss");
    auto recovered=tracker.update(tilted);
    check(recovered.pose&&recovered.state==TrackingState::reacquired&&recovered.view_id!=acquired.view_id,"tracking recovery at new angle");
    // Recovery uses only current-frame metric evidence and must identify
    // exactly one excluded observation. Preserve ROI and plane offsets.
    auto redundant=profile;redundant.markers.push_back({14,200,0,10});
    std::vector<MarkerObservation> five;
    for(const auto &m:redundant.markers)
      five.push_back({m.id,plus(plus(Vec3{.1,0,1},Vec3{c45,0,c45}*(m.x_mm/1000)),Vec3{0,-1,0}*(m.y_mm/1000))});
    const auto good=fitMarkerPoseRobust(redundant,five);
    check(good&&good->used_markers==5&&!good->excluded_marker,"clean redundant fit");
    auto outlier=five;outlier[3].camera_m.z+=.03;
    check(!fitMarkerPose(redundant,outlier),"strict fit rejects outlier");
    const auto robust=fitMarkerPoseRobust(redundant,outlier);
    check(robust&&robust->used_markers==4&&robust->excluded_marker==13&&
      robust->excluded_error_mm&&std::abs(*robust->excluded_error_mm-30)<1e-7&&
      norm(robust->anchors.origin-good->anchors.origin)<1e-9,"unique recovery in tilted shifted fixture");
    std::ostringstream pose_audit;writeMarkerPoseAudit(pose_audit,robust);
    check(pose_audit.str().find(",4,13,30")!=std::string::npos,"exclusion audit");
    auto too_few=outlier;too_few.pop_back();
    check(!fitMarkerPoseRobust(redundant,too_few),"no recovery without redundancy");
    auto two_bad=outlier;two_bad[4].camera_m.z-=.04;
    check(!fitMarkerPoseRobust(redundant,two_bad),"multiple bad observations not repaired");
    auto duplicate=outlier;duplicate[3].id=10;
    check(!fitMarkerPoseRobust(redundant,duplicate),"malformed duplicate cannot be excluded");
    duplicate=outlier;duplicate[3].id=999;
    check(!fitMarkerPoseRobust(redundant,duplicate),"unknown ID cannot be excluded");
    duplicate=outlier;duplicate[3].camera_m.z=-1;
    check(!fitMarkerPoseRobust(redundant,duplicate),"invalid coordinate cannot be excluded");
    // Three common collinear markers, two noncollinear markers support
    // competing rigid rotations about the same axis. Both exclusions
    // fit but neither is uniquely justified, so fail closed.
    std::vector<MarkerObservation> ambiguous{{10,{0,0,1}},{11,{.1,0,1}},
      {12,{0,-.1,1}},{13,{.1,-.1*c45,1+.1*c45}},{14,{.2,0,1}}};
    auto exclude12=ambiguous;exclude12.erase(exclude12.begin()+2);
    auto exclude13=ambiguous;exclude13.erase(exclude13.begin()+3);
    check(fitMarkerPose(redundant,exclude12)&&fitMarkerPose(redundant,exclude13)&&
      !fitMarkerPoseRobust(redundant,ambiguous),"competing exclusions rejected");
    PoseTracker robust_tracker(redundant);
    const auto recovered_tracking=robust_tracker.update(outlier);
    check(recovered_tracking.pose&&recovered_tracking.pose->excluded_marker==13,"tracker recovers fresh pose");
    const auto lost_robust=robust_tracker.update(ambiguous);
    check(!lost_robust.pose&&lost_robust.state==TrackingState::lost,"ambiguous frame cannot reuse pose");
    check(robust_tracker.update(five).state==TrackingState::reacquired,"absolute reacquisition");
    ViewDirections directions;
    check(directions.assign({0,0,1})==directions.assign({0,0,2}),"zoom does not add view");
    check(directions.assign({.01,0,1})==0,"jitter does not add view");
    check(directions.assign({1,0,1})!=0,"distinct viewing direction");
    std::ostringstream shifted;check(writeFixtureProfile(shifted,profile),"shifted fixture serialization");
    std::istringstream shifted_in(shifted.str());auto shifted_roundtrip=readFixtureProfile(shifted_in);
    check(shifted_roundtrip.roi_x_mm==20&&shifted_roundtrip.roi_y_mm==30,"ROI offset persisted");
    std::istringstream legacy_profile("CFFIXTURE 1\nold 1 0\n20 20 10 100 100 1 5 100 2 2 .75\n0\n");
    check(readFixtureProfile(legacy_profile).roi_x_mm==0,"legacy profile default ROI");
    CameraProfile camera;camera.sensor_id="serial test";camera.fx=camera.fy=400;
    camera.cx=256;camera.cy=212;camera.distortion={.1,.02,.001,.002,.003};
    check(valid(camera),"camera intrinsics");
    std::ostringstream camera_stream;check(writeCameraProfile(camera_stream,camera),"camera profile write");
    std::istringstream camera_input(camera_stream.str());auto restored=readCameraProfile(camera_input);
    check(restored.sensor_id==camera.sensor_id&&restored.distortion==camera.distortion&&restored.fx==400,"camera profile round trip");
    auto bad_camera=camera;bad_camera.fx=0;check(!valid(bad_camera),"zero focal length");
    bad_camera=camera;bad_camera.source="measured";check(!valid(bad_camera),"measured calibration requires date");
    bad_camera.calibration_date="2025-02-29";check(!valid(bad_camera),"invalid leap date");
    bad_camera.calibration_date="2024-02-29";check(valid(bad_camera),"valid measured calibration date");
    auto xyz=unprojectRectified(camera,255.5,211.5,1000);
    check(xyz&&norm(*xyz-Vec3{0,0,1})<1e-10,"Kinect pixel-center convention");
    check(!unprojectRectified(camera,10,10,0),"invalid depth");
    MarkerPixels pixels{10,{{{245.5,201.5},{265.5,201.5},{265.5,221.5},{245.5,221.5}}}};
    std::vector<float> depth(size_t(camera.width)*camera.height,1000);
    auto observed=observeMarker(camera,depth,pixels);
    check(observed&&norm(observed->camera_m-Vec3{0,0,1})<1e-10,"pixel marker to metric camera center");
    auto skewed=pixels;skewed.corners={{{100,100},{150,100},{140,140},{110,140}}};
    auto center=markerCenter(camera,skewed);
    check(center&&std::abs(center->x-125)<1e-9&&std::abs(center->y-125)<1e-9,"projective center not corner average");
    auto crossed=pixels;std::swap(crossed.corners[1],crossed.corners[2]);
    check(!markerCenter(camera,crossed),"crossed quadrilateral");
    depth[212*512+256]=1100;check(!observeMarker(camera,depth,pixels),"depth discontinuity rejected");
    std::fill(depth.begin(),depth.end(),0);check(!observeMarker(camera,depth,pixels),"missing depth rejected");
    std::ostringstream pfm;pfm<<"Pf\n512 424\n-1.0\n";
    for(unsigned y=424;y>0;--y)for(unsigned x=0;x<512;++x)writeFloat(pfm,float(y-1));
    std::istringstream pfm_in(pfm.str());const auto decoded=readKinectDepthPfm(pfm_in,camera);
    check(decoded[0]==0&&decoded.back()==423,"bottom-up PFM row order");
    rejected=false;std::istringstream pfm_truncated(pfm.str().substr(0,pfm.str().size()-1));
    try{readKinectDepthPfm(pfm_truncated,camera);}catch(const std::runtime_error&){rejected=true;}
    check(rejected,"truncated PFM rejected");
    std::string bitmap(54+512*424*4,'\0');
    auto put32=[&](size_t at,uint32_t v){for(unsigned i=0;i<4;++i)bitmap[at+i]=char(v>>(8*i));};
    bitmap[0]='B';bitmap[1]='M';put32(2,uint32_t(bitmap.size()));put32(10,54);put32(14,40);
    put32(18,512);put32(22,uint32_t(-424));bitmap[26]=1;bitmap[28]=32;put32(34,512*424*4);
    bitmap[56]=char(255);bitmap[bitmap.size()-2]=char(128);
    std::istringstream bmp_in(bitmap);const auto gray=readRegisteredGray(bmp_in,camera);
    check(gray.front()==77&&gray.back()==39,"top-down registered BMP and grayscale");
    rejected=false;bitmap[28]=24;std::istringstream invalid_bmp(bitmap);
    try{readRegisteredGray(invalid_bmp,camera);}catch(const std::runtime_error&){rejected=true;}
    check(rejected,"unsupported BMP rejected");
    Fixture invalid=f;invalid.cell_mm=.01;check(!valid(invalid),"bounded grid");
    std::cout<<"ComponentFinder scan coordinate, coverage and I/O tests passed\n";return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<"\n";return 1;}
}
