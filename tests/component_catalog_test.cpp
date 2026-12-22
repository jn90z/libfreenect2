#include "component_finder/catalog.h"
#include <iostream>
#include <filesystem>
#include <chrono>
using namespace component_finder;
static void check(bool ok,const char *why){if(!ok)throw std::runtime_error(why);}
int main() {
  try {
    Catalog db(":memory:");
    auto led=db.match({3.5,2.8},"LED");
    check(!led.empty()&&led.front().package=="2835","LED package");
    auto chip=db.match({1.6,.8});
    bool r=false,c=false;
    for(const auto &x:chip){r|=x.kind=="Resistor"&&x.package=="0603";c|=x.kind=="Capacitor"&&x.package=="0603";}
    check(r&&c,"ambiguous passive geometry");
    check(db.match({0,0}).empty(),"invalid dimensions");
    std::vector<uint32_t> crop(16,0xff00ff00);
    check(db.learn("Inductor","L-test",{6,4},4,4,crop),"learn");
    check(!db.learn("Inductor","L-test",{6,4},4,4,crop)&&db.sampleCount()==1,"duplicate");
    check(!db.learn("Inductor","bad",{6,4},5,4,crop),"invalid crop");
    auto learned=db.match({6,4},"Inductor");
    check(learned.size()==1&&learned.front().package=="L-test","learned geometry");
    const std::string header="kind\tpackage\tlength_mm\twidth_mm\tsource\n";
    const std::string row="Connector\tTEST\t20\t8\tLocal datasheet\n";
    std::istringstream input(header+row);
    check(db.importTemplates(input)==1,"import");
    std::istringstream duplicate(header+row);
    check(db.importTemplates(duplicate)==0,"duplicate import");
    std::istringstream invalid(header+"Connector\tNEW\t30\t8\tLocal datasheet\nInvalid\n");
    bool rejected=false;
    try{db.importTemplates(invalid);}catch(const std::exception&){rejected=true;}
    check(rejected&&db.match({30,8},"Connector").empty(),"transaction rollback");
    auto found=db.match({20,8},"Connector");
    check(found.size()==1&&found.front().package=="TEST","imported template");
    // Synthetic vendor names and measurements are fixtures, not real catalog specs.
    const std::string mh="label\tkind\tmanufacturer\tmpn\tpath\tsource\tpackage\tlength_mm\twidth_mm\theight_mm\tpitch_mm\tpins\n";
    const std::string models=
      "A\tConnector\tVendor A\tA1\tA.step\tFixture\t2-pin\t20\t8\t10\t5\t2\n"
      "B\tConnector\tVendor B\tB1\tB.step\tFixture\t3-pin\t20\t8\t15\t3\t3\n"
      "C\t\t\t\tC.dxf\tFixture\t\t\t\t\t\t\n";
    std::istringstream modelInput(mh+models);
    check(db.importModels(modelInput)==3&&db.modelCount()==3,"model inventory");
    ModelEvidence evidence{{{20,8}},0,0,0};
    auto candidates=db.matchModels(evidence,"Connector");
    check(candidates.size()==2,"ambiguous connector geometry; exclude unmeasured");
    evidence.height=10;evidence.pins=2;
    candidates=db.matchModels(evidence,"Connector");
    check(candidates.size()==1&&candidates.front().model.mpn=="A1","height and pin evidence narrow candidates");
    evidence.views.push_back({40,20});
    check(db.matchModels(evidence).empty(),"inconsistent view does not hide conflict");
    std::istringstream reindex(mh+"A\t\t\t\tA.step\tFixture\t\t\t\t\t\t\n");
    check(db.importModels(reindex)==1&&db.modelCount()==3,"reindex");
    evidence.views.pop_back();
    check(db.matchModels(evidence).size()==1&&db.matchModels(evidence).front().model.mpn=="A1","reindex preserves enriched metadata");
    std::istringstream malformed(mh+"D\tConnector\t\t\tD.step\tFixture\t\t20\t8\t\t\t\ninvalid\n");
    rejected=false;try{db.importModels(malformed);}catch(const std::exception&){rejected=true;}
    check(rejected&&db.modelCount()==3,"invalid CAD import rolls back");
    // Exercise reopening the persisted library, not just in-memory SQL.
    const auto path=std::filesystem::temp_directory_path()/("cf-test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())+".sqlite3");
    struct Cleanup { std::filesystem::path path; ~Cleanup(){std::error_code ec; std::filesystem::remove(path,ec);} } cleanup{path};
    {
      Catalog disk(path.u8string());
      std::istringstream inventory(mh+models);check(disk.importModels(inventory)==3,"persist model inventory");
      check(disk.learn("Inductor","L-test",{6,4},4,4,crop),"persistent learn");
    }
    {
      Catalog disk(path.u8string());
      check(disk.sampleCount()==1&&disk.match({6,4},"Inductor").size()==1&&disk.modelCount()==3,"reopen persistent catalog");
    }
    std::cout<<"Local catalog tests passed\n";
    return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<"\n";return 1;}
}
