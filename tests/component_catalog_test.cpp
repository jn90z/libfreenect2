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
    // Exercise reopening the persisted library, not just in-memory SQL.
    const auto path=std::filesystem::temp_directory_path()/("cf-test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())+".sqlite3");
    struct Cleanup { std::filesystem::path path; ~Cleanup(){std::error_code ec; std::filesystem::remove(path,ec);} } cleanup{path};
    {
      Catalog disk(path.u8string());
      check(disk.learn("Inductor","L-test",{6,4},4,4,crop),"persistent learn");
    }
    {
      Catalog disk(path.u8string());
      check(disk.sampleCount()==1&&disk.match({6,4},"Inductor").size()==1,"reopen persistent catalog");
    }
    std::cout<<"Local catalog tests passed\n";
    return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<"\n";return 1;}
}
