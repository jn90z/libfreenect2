#include "component_finder/scan_io.h"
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
    Fixture invalid=f;invalid.cell_mm=.01;check(!valid(invalid),"bounded grid");
    std::cout<<"ComponentFinder scan coordinate, coverage and I/O tests passed\n";return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<"\n";return 1;}
}
