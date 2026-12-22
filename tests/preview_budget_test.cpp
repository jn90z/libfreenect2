#include "preview_budget.h"
#include <iostream>
#include <limits>
#include <stdexcept>
using kinect_viewer::PreviewBudget;
static void check(bool ok,const char *what){if(!ok)throw std::runtime_error(what);}
int main(){
  try{
    PreviewBudget b;check(b.stride()==2,"default display resolution");
    for(unsigned i=0;i<PreviewBudget::slow_frames-1;++i)b.observe(40);
    check(b.stride()==2,"transient overload tolerated");
    b.observe(40);check(b.stride()==3,"sustained overload reduces drawing density");
    for(unsigned i=0;i<PreviewBudget::fast_frames-1;++i)b.observe(10);
    check(b.stride()==3,"hysteresis prevents oscillation");
    b.observe(10);check(b.stride()==2,"stable recovery");
    for(int i=0;i<200;++i)b.observe(100);
    check(b.stride()==8,"bounded minimum preview quality");
    for(int i=0;i<200;++i)b.observe(5);
    check(b.stride()==2,"bounded maximum preview quality");
    for(unsigned i=0;i<PreviewBudget::slow_frames-1;++i)b.observe(40);
    b.observe(std::numeric_limits<double>::quiet_NaN());b.observe(40);
    check(b.stride()==2,"invalid timing resets streak");
    std::cout<<"Preview budget hysteresis and bounds passed\n";return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<"\n";return 1;}
}
