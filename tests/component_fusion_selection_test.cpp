#include "component_finder/fusion_keyframes.h"
#include <iostream>
using namespace component_finder::scan;
static void check(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
static FusionCandidate candidate(size_t i,unsigned view,double rms,uint64_t cells,size_t points=10){
  FusionCandidate c;c.ordinal=i;c.frame_index=i;c.view=view;c.rms_mm=rms;c.roi_points=points;c.footprint[0]=cells;return c;
}
int main(){
  try{
    // Long linger over the first cell cannot crowd out distant board areas.
    std::vector<FusionCandidate> frames;
    for(size_t i=1;i<=300;++i)frames.push_back(candidate(i,0,1,1));
    frames.push_back(candidate(301,0,.2,1)); // best quality identical footprint
    frames.push_back(candidate(302,0,.5,2));
    frames.push_back(candidate(303,1,.5,1)); // same patch, another direction
    auto chosen=selectFusionKeyframes(frames);
    check(chosen.indices==std::vector<size_t>{300,301,302},"duplicates omitted; region and view preserved");
    check(chosen.observed_cells==2&&chosen.selected_cells==2&&chosen.observed_view_cells==3&&
          chosen.selected_view_cells==3&&!chosen.budget_limited,"coverage accounting");
    auto capped=selectFusionKeyframes(frames,2);
    check(capped.indices==std::vector<size_t>{300,301}&&capped.budget_limited&&
          capped.selected_cells==2&&capped.selected_view_cells==2,"spatial coverage before repeated angles");
    auto limited=selectFusionKeyframes(frames,1);
    check(limited.selected_cells==1&&limited.budget_limited,"missing area reported");
    auto ties=selectFusionKeyframes({candidate(1,0,.1,3,10),candidate(2,0,.1,3,20),candidate(3,0,.1,3,20)});
    check(ties.indices==std::vector<size_t>{1},"sample count tie, then archive order");
    auto recovered=candidate(1,0,0,1);recovered.recovered_marker_fit=true;
    check(selectFusionKeyframes({recovered,candidate(2,0,1,1)}).indices==std::vector<size_t>{1},
      "full fit preferred for equivalent coverage");
    recovered.footprint[0]=3;
    check(selectFusionKeyframes({recovered,candidate(2,0,1,1)},1).indices==std::vector<size_t>{0},
      "recovered frame can contribute unique coverage");
    check(selectFusionKeyframes({}).indices.empty(),"empty input");
    std::vector<FusionCandidate> diverse;
    for(size_t i=0;i<300;++i){
      auto c=candidate(i+1,0,0,0);c.footprint[i/64]=uint64_t(1)<<(i%64);diverse.push_back(c);
    }
    auto full=selectFusionKeyframes(diverse);
    check(full.indices.size()==max_fusion_frames&&full.selected_cells==max_fusion_frames&&
          full.observed_cells==300&&full.budget_limited,"hard integration cap and omitted cells");

    const Fixture fixture{200,100,10,200,100,5,5,50,5,2,.75};
    const AnchorTriplet anchors{{-.1,.05,1},{.1,.05,1},{-.1,-.05,1}};
    const FusionFootprintGrid grid(fixture);
    // Two separated metric fixture points, one out of ROI, one invalid depth.
    const std::vector<Sample> points{{{-.09,.04,1},{}},{{.085,-.04,1},{}},{{.3,0,1},{}},{{0,0,0},{}}};
    auto footprint=grid.measure(fixture,points,anchors);
    check(grid.columns==8&&grid.rows==4&&footprintCount(footprint)==2,"projected footprint");
    check((footprint[0]&1)&&(footprint[0]&(uint64_t(1)<<31)),"correct metric cell indexing");
    bool rejected=false;try{selectFusionKeyframes({candidate(1,64,0,1)});}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"invalid view rejected");
    rejected=false;try{selectFusionKeyframes(frames,0);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"zero budget rejected");
    std::cout<<"Spatial/view diversity selection, deterministic quality ties, caps and fixture footprint passed\n";
    return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
