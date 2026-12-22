#include "component_finder/fusion_tiles.h"
#include "component_finder/mesh_evidence.h"
#include <iostream>
using namespace component_finder::scan;
static void check(bool ok,const char *msg){if(!ok)throw std::runtime_error(msg);}
int main(){
  try{
    const Fixture small{200,160,10,200,160,5,10,60,5,2,.75};
    const auto one=planFusionTiles(small,5);
    check(one.tiles.size()==1&&one.peak_voxels==planFusionGrid(small,5).voxels,"small path unchanged");
    const Fixture board{1219.2,50,10,200,160,5,5,100,3,2,.75};
    const auto plan=planFusionTiles(board,3);
    check(plan.tiles.size()>1&&plan.total_voxels<max_fusion_voxels&&plan.peak_voxels<plan.total_voxels,"long narrow board bounded");
    plan.validateWork(256);
    for(int x=0;x<1219;++x){
      size_t owners=0;for(const auto &t:plan.tiles)owners+=t.owns({double(x),20,0});
      check(owners==1,"exactly one core owner");
    }
    for(const auto &t:plan.tiles){
      check(t.grid.voxel_m==.003&&t.grid.voxels<=max_fusion_voxels,"no implicit coarsening");
      check(t.grid.origin_m.x*1000<=t.x0_mm-11.999&&
        (t.grid.origin_m.x+t.grid.length_m)*1000>=t.x1_mm+11.999,"halo around both sides");
    }
    bool rejected=false;try{planFusionTiles(board,.5);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"unbounded height rejected");
    rejected=false;try{plan.validateWork(257);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"frame cap");
    FusionTilePlan costly=plan;costly.total_voxels=max_tiled_voxel_integrations;
    rejected=false;try{costly.validateWork(2);}catch(const std::invalid_argument&){rejected=true;}
    check(rejected,"total work cap");
    SurfaceConsensus model(board,{3,1.5,2,100});
    MeshEvidenceIndex evidence(board,model);
    check(!evidence.nearest({1200,10,0}).distance_mm,"rectangular audit accepts long board");
    std::cout<<"Tiled 1219.2 mm board: "<<plan.tiles.size()<<" tiles, peak "<<plan.peak_voxels
      <<" voxels, total "<<plan.total_voxels<<" voxels\n";return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
