#include "component_finder/consensus_io.h"
#include <iostream>
using namespace component_finder::scan;
static void check(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
static Sample sample(double x,double y,double z,std::array<uint8_t,3> rgb={0,0,0}){
  return {{x/1000,-y/1000,1-z/1000},rgb};
}
static std::vector<Sample> shifted(std::vector<Sample> points){
  for(auto &p:points)p.position.x+=.5;
  return points;
}
int main(){
  try{
    const Fixture f{20,20,5,100,100,1,5,100,5,2,.75};
    const AnchorTriplet a{{0,0,1},{.1,0,1},{0,-.1,1}};
    const AnchorTriplet b{{.5,0,1},{.6,0,1},{.5,-.1,1}};
    const ConsensusConfig c{5,1.1,2,100};
    SurfaceConsensus model(f,c);
    // A hundred repeats of one direction must not bias the consensus toward
    // that direction when another independent view is available.
    for(int i=0;i<100;++i)model.addFrame({sample(1,1,1,{200,0,0})},a,0);
    check(model.counts().supported==0&&model.counts().insufficient_views==1,"repeat is not independent view");
    model.addFrame(shifted({sample(3,1,1,{0,0,200}),sample(11,1,1)}),b,1);
    auto counts=model.counts();check(counts.observed==2&&counts.supported==1&&counts.insufficient_views==1,"support gate");
    model.visit([&](const ConsensusVoxel &v){
      if(v.supported){
        check(v.max_view_separation_deg&&*v.max_view_separation_deg>20,"actual local angle");
        check(v.views==2&&v.samples==101,"view/sample counts");
        check(std::abs(v.mean_mm.x-2)<1e-9&&v.rgb[0]==100&&v.rgb[2]==100,"equal view weighting");
        check(std::abs(v.between_rms_mm-1)<1e-9&&std::abs(v.max_centroid_deviation_mm-1)<1e-9,"between-view spread");
        check(v.within_rms_mm<1e-9,"repeat variance");
      }
    });
    std::ostringstream csv,ply;
    check(writeConsensusCsv(csv,model)&&csv.str().find("insufficient_views")!=std::string::npos&&
      csv.str().find("status,max_local_view_separation_deg\n")!=std::string::npos,"all evidence and appended angle in CSV");
    check(writeConsensusPly(ply,model)&&ply.str().find("element vertex 1\n")!=std::string::npos,"only supported PLY vertices");
    SurfaceConsensus conflict(f,{5,.5,2,100});
    conflict.addFrame({sample(1,1,1)},a,0);
    conflict.addFrame(shifted({sample(3,1,1)}),b,1);
    check(conflict.counts().disagreement==1&&conflict.counts().supported==0,"conflicting views excluded");
    SurfaceConsensus within(f,c);
    within.addFrame({sample(1,1,1),sample(3,1,1)},a,0);within.addFrame(shifted({sample(2,1,1)}),b,1);
    within.visit([&](const ConsensusVoxel &v){check(std::abs(v.within_rms_mm-std::sqrt(.5))<1e-9&&v.between_rms_mm<1e-9,"within-view variation separate");});
    auto bad=a;bad.x_marker={.2,0,1};bool rejected=false;
    try{model.addFrame({sample(3,1,1)},bad,1);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected&&model.acceptedFrames()==101,"invalid pose leaves model unchanged");
    check(model.addFrame({sample(-1,1,1),sample(21,1,1),sample(1,1,101),{{0,0,0},{}}},a,1)==0,"ROI and invalid samples");
    // Distinct global labels from the same physical pose do not create
    // local angular support. A standoff change along nearly the same ray
    // also remains a single direction.
    SurfaceConsensus labels(f,c);
    labels.addFrame({sample(1,1,1)},a,0);
    labels.addFrame({sample(1,1,1)},a,23);
    const AnchorTriplet zoom{{0,0,2},{.1,0,2},{0,-.1,2}};
    auto zoomed=sample(1,1,1);zoomed.position.z+=1;
    labels.addFrame({zoomed},zoom,42);
    check(labels.pairs()==1&&labels.counts().insufficient_views==1,"labels/zoom cannot manufacture local views");
    labels.visit([&](const ConsensusVoxel &v){check(v.views==1&&!v.max_view_separation_deg,"single angle has no span");});
    // 1.2 m board: a 200 mm camera translation at 500 mm standoff
    // changes the near patch's angle >20 degrees, the far patch <20.
    // Both frames deliberately have the same session-wide view label.
    const Fixture long_board{1200,20,5,100,100,1,5,100,5,2,.75};
    const AnchorTriplet near_a{{0,0,.5},{.1,0,.5},{0,-.1,.5}},
      near_b{{-.2,0,.5},{-.1,0,.5},{-.2,-.1,.5}};
    SurfaceConsensus local(long_board,c);
    local.addFrame({{{.101,-.003,.499},{}},{{1.101,-.003,.499},{}}},near_a,0);
    local.addFrame({{{-.099,-.003,.499},{}},{{.901,-.003,.499},{}}},near_b,0);
    check(local.counts().supported==1&&local.counts().insufficient_views==1&&local.pairs()==3,
      "local angular support varies along board");
    local.visit([&](const ConsensusVoxel &v){
      if(v.mean_mm.x<500)check(v.supported&&v.views==2&&v.max_view_separation_deg&&
        *v.max_view_separation_deg>20,"near patch independent views");
      else check(!v.supported&&v.views==1&&!v.max_view_separation_deg,"far patch remains unverified");
    });
    SurfaceConsensus bounded(f,{5,1,2,1});
    bounded.addFrame({sample(1,1,1)},a,0);
    rejected=false;try{bounded.addFrame(shifted({sample(1,1,1)}),b,1);}catch(const std::runtime_error&){rejected=true;}
    check(rejected,"hard voxel/view cap");
    rejected=false;try{bounded.counts();}catch(const std::logic_error&){rejected=true;}
    check(rejected,"failed budget cannot publish partial model");
    std::cout<<"Surface consensus support, weighting, variance, filtering and budget tests passed\n";return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
