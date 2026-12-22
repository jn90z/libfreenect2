// Native Windows PCB inspection workspace. Image import uses inbox WIC;
// the inspection model is independent of the camera and Win32.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <windowsx.h>
#include <commdlg.h>
#include <wincodec.h>
#include <wrl/client.h>
#include "project.h"
#include "catalog.h"
#include <memory>
#include <filesystem>
#include <fstream>
#include <limits>
#include <iterator>
#include <utility>

namespace {
using namespace component_finder;
using Microsoft::WRL::ComPtr;
enum Id { import_id=100, prev_id,next_id,cal_id,new_id,evidence_id,save_id,load_id,export_id,
  side_id,scale_id,list_id,ref_id,kind_id,mark_id,mfr_id,mpn_id,notes_id,verified_id,apply_id,fit_id,learn_id,package_id,import_catalog_id,import_models_id,model_choice_id,choose_model_id };
enum class Mode { add,evidence,calibrate };
constexpr size_t none=static_cast<size_t>(-1);
struct State {
  std::unique_ptr<Catalog> catalog;
  std::vector<ModelCandidate> model_candidates;
  Project project; size_t image=none, selected=none; std::vector<uint32_t> pixels;
  HWND window{},list{},ref{},kind{},mark{},mfr{},mpn{},notes{},verified{},scale{},side{},status{},hint{},package{},model_choice{};
  RECT canvas{}; double zoom=1,offset_x=0,offset_y=0;
  bool dragging=false,panning=false,dirty=false; POINT start{},last{};
  Mode mode=Mode::add;
};
std::wstring wide(const std::string &s) {
  if(s.empty()) return {};
  int n=MultiByteToWideChar(CP_UTF8,MB_ERR_INVALID_CHARS,s.data(),int(s.size()),nullptr,0);
  if(!n) return {};
  std::wstring w(n,L'\0'); MultiByteToWideChar(CP_UTF8,MB_ERR_INVALID_CHARS,s.data(),int(s.size()),w.data(),n); return w;
}
std::string utf8(const std::wstring &w) {
  if(w.empty()) return {};
  int n=WideCharToMultiByte(CP_UTF8,WC_ERR_INVALID_CHARS,w.data(),int(w.size()),nullptr,0,nullptr,nullptr);
  if(!n) return {};
  std::string s(n,'\0'); WideCharToMultiByte(CP_UTF8,WC_ERR_INVALID_CHARS,w.data(),int(w.size()),s.data(),n,nullptr,nullptr); return s;
}
std::wstring readText(HWND h) {
  int n=GetWindowTextLengthW(h); std::wstring w(n+1,L'\0');
  w.resize(GetWindowTextW(h,w.data(),n+1)); return w;
}
void set(HWND h,const std::string &s) { SetWindowTextW(h,wide(s).c_str()); }
void status(State &s,const std::string &msg) { set(s.status,msg); }
void redraw(State &s) { InvalidateRect(s.window,&s.canvas,FALSE); }
bool decode(const std::filesystem::path &path,Image &image,std::vector<uint32_t>&pixels) {
  ComPtr<IWICImagingFactory> factory; ComPtr<IWICBitmapDecoder> decoder;
  ComPtr<IWICBitmapFrameDecode> frame; ComPtr<IWICFormatConverter> converter;
  if(FAILED(CoCreateInstance(CLSID_WICImagingFactory,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(&factory)))||
     FAILED(factory->CreateDecoderFromFilename(path.c_str(),nullptr,GENERIC_READ,WICDecodeMetadataCacheOnDemand,&decoder))||
     FAILED(decoder->GetFrame(0,&frame))) return false;
  UINT w=0,h=0;
  if(FAILED(frame->GetSize(&w,&h))||w>max_dimension||h>max_dimension) return false;
  Image next{utf8(path.wstring()),int(w),int(h),image.side,image.mm_per_pixel};
  if(!validImage(next)||FAILED(factory->CreateFormatConverter(&converter))||
     FAILED(converter->Initialize(frame.Get(),GUID_WICPixelFormat32bppBGRA,WICBitmapDitherTypeNone,nullptr,0,WICBitmapPaletteTypeCustom))) return false;
  std::vector<uint32_t> data(size_t(w)*h);
  if(FAILED(converter->CopyPixels(nullptr,w*4,UINT(data.size()*4),reinterpret_cast<BYTE*>(data.data())))) return false;
  image=std::move(next); pixels=std::move(data); return true;
}
std::filesystem::path choose(HWND owner,bool save,const wchar_t *filter,const wchar_t *extension=nullptr) {
  wchar_t path[32768]{};
  OPENFILENAMEW ofn{}; ofn.lStructSize=sizeof(ofn); ofn.hwndOwner=owner; ofn.lpstrFilter=filter;
  ofn.lpstrFile=path; ofn.nMaxFile=DWORD(std::size(path)); ofn.lpstrDefExt=extension;
  ofn.Flags=OFN_EXPLORER|OFN_NOCHANGEDIR|OFN_PATHMUSTEXIST|(save?OFN_OVERWRITEPROMPT:OFN_FILEMUSTEXIST);
  return (save?GetSaveFileNameW(&ofn):GetOpenFileNameW(&ofn))?std::filesystem::path(path):std::filesystem::path{};
}
void fit(State &s) {
  if(s.image==none||s.pixels.empty()) return;
  const auto &i=s.project.images[s.image];
  s.zoom=std::min(double(s.canvas.right-s.canvas.left)/i.width,double(s.canvas.bottom-s.canvas.top)/i.height);
  s.zoom=std::max(.001,s.zoom); s.offset_x=(s.canvas.right-s.canvas.left-i.width*s.zoom)/2;
  s.offset_y=(s.canvas.bottom-s.canvas.top-i.height*s.zoom)/2; redraw(s);
}
void showImage(State &s,size_t n) {
  if(n>=s.project.images.size()) return;
  s.image=n; s.pixels.clear(); Image loaded=s.project.images[n];
  const auto &saved=s.project.images[n];
  if(!decode(std::filesystem::path(wide(saved.path)),loaded,s.pixels)||loaded.width!=saved.width||loaded.height!=saved.height) {
    s.pixels.clear(); status(s,"Image missing, unreadable or changed dimensions. Restore original photo: "+saved.path);
  } else { fit(s); status(s,"Image "+std::to_string(n+1)+"/"+std::to_string(s.project.images.size())+" | "+(saved.side==Side::top?"Top":"Bottom")+" | "+saved.path); }
  redraw(s);
}
std::string summary(const State &s,const Component &c) {
  const Observation *best=nullptr;
  for(const auto &o:c.observations) if(dimensions(s.project,o)&&(!best||uint64_t(o.box.w)*o.box.h>uint64_t(best->box.w)*best->box.h)) best=&o;
  std::string msg=std::to_string(c.observations.size())+" observation(s)";
  if(best) { auto d=*dimensions(s.project,*best); msg+=" | "+number(d.length)+" x "+number(d.width)+" mm";
    if(s.catalog) {
      try {
        auto candidates=s.catalog->match(d,c.kind=="Unknown"?"":c.kind);
        if(!candidates.empty()) {
          msg+="\r\nSize candidates:";
          for(const auto &candidate:candidates) msg+=" "+candidate.kind+" "+candidate.package+";";
        }
        msg+="\r\nLocal references: "+std::to_string(s.catalog->sampleCount())+" | CAD records: "+std::to_string(s.catalog->modelCount());
      } catch(...) { msg+=" | Catalog unavailable"; }
    } else if(c.kind=="Resistor"||c.kind=="Capacitor") { auto p=packageHint(d); if(!p.empty()) msg+=" | Package hint: "+p; }
  } else msg+=" | Calibrate photo for dimensions";
  if(c.kind=="Resistor") if(auto v=resistorOhms(c.marking)) msg+=" | "+number(*v)+" ohms (marking hint)";
  return msg;
}
void refreshModels(State &s,const Component *c) {
  s.model_candidates.clear();
  SendMessageW(s.model_choice,CB_RESETCONTENT,0,0);
  if(!c||!s.catalog)return;
  try {
    s.model_candidates=s.catalog->matchModels(componentEvidence(s.project,*c),c->kind=="Unknown"?"":c->kind);
    for(const auto &candidate:s.model_candidates) {
      const auto &m=candidate.model;
      auto label=wide((m.manufacturer.empty()?"":m.manufacturer+" ")+(m.mpn.empty()?m.label:m.mpn)+" | "+number(candidate.error*100)+"% geometry error");
      SendMessageW(s.model_choice,CB_ADDSTRING,0,reinterpret_cast<LPARAM>(label.c_str()));
    }
  }catch(...) {s.model_candidates.clear();SendMessageW(s.model_choice,CB_RESETCONTENT,0,0);}
}
void select(State &s,size_t n) {
  const auto previous=s.selected;
  s.selected=n<s.project.components.size()?n:none;
  if(previous!=s.selected)set(s.package,"");
  Component empty; const auto &c=s.selected==none?empty:s.project.components[n];
  set(s.ref,c.refdes);set(s.kind,c.kind);set(s.mark,c.marking);set(s.mfr,c.manufacturer);set(s.mpn,c.mpn);set(s.notes,c.notes);
  SendMessageW(s.verified,BM_SETCHECK,c.verified?BST_CHECKED:BST_UNCHECKED,0);
  set(s.hint,s.selected==none?"Select or add a component.":summary(s,c)); refreshModels(s,s.selected==none?nullptr:&c);redraw(s);
}
void list(State &s) {
  SendMessageW(s.list,LB_RESETCONTENT,0,0);
  for(size_t i=0;i<s.project.components.size();++i) {
    const auto &c=s.project.components[i]; std::string label="#"+std::to_string(i+1)+" "+c.refdes+" "+c.kind+" "+c.marking;
    if(c.verified) label+=" [verified]";
    else if(!c.mpn.empty()) label+=" [candidate]";
    auto w=wide(label); SendMessageW(s.list,LB_ADDSTRING,0,reinterpret_cast<LPARAM>(w.c_str()));
  }
  if(s.selected!=none) SendMessageW(s.list,LB_SETCURSEL,s.selected,0);
}
bool apply(State &s) {
  if(s.selected==none) return true;
  auto c=s.project.components[s.selected];
  c.refdes=utf8(readText(s.ref)); c.kind=utf8(readText(s.kind)); c.marking=utf8(readText(s.mark));
  c.manufacturer=utf8(readText(s.mfr)); c.mpn=utf8(readText(s.mpn)); c.notes=utf8(readText(s.notes));
  c.verified=SendMessageW(s.verified,BM_GETCHECK,0,0)==BST_CHECKED;
  if(!textOk(c.refdes)||!textOk(c.kind)||!textOk(c.marking)||!textOk(c.manufacturer)||!textOk(c.mpn)||!textOk(c.notes)||
     (c.verified&&(c.mpn.empty()||c.manufacturer.empty()))) {
    status(s,"Invalid fields. Verification requires manufacturer and MPN."); return false;
  }
  const auto &old=s.project.components[s.selected];
  // Changing identity evidence invalidates a previous approval. The engineer
  // must explicitly verify the new candidate after applying the change.
  if(old.verified && (c.mpn!=old.mpn||c.manufacturer!=old.manufacturer||c.marking!=old.marking||c.kind!=old.kind)) c.verified=false;
  if(c.refdes!=old.refdes||c.kind!=old.kind||c.marking!=old.marking||c.manufacturer!=old.manufacturer||
     c.mpn!=old.mpn||c.notes!=old.notes||c.verified!=old.verified) s.dirty=true;
  s.project.components[s.selected]=std::move(c); list(s); select(s,s.selected); return true;
}
bool confirmDiscard(State &s) {
  if(!apply(s)) return false;
  return !s.dirty||MessageBoxW(s.window,L"Discard unsaved project changes?",L"ComponentFinder",MB_YESNO|MB_ICONQUESTION)==IDYES;
}
POINT point(const State &s,POINT p) {
  const auto &i=s.project.images[s.image];
  return {LONG(std::clamp((p.x-s.canvas.left-s.offset_x)/s.zoom,0.0,double(i.width))),
          LONG(std::clamp((p.y-s.canvas.top-s.offset_y)/s.zoom,0.0,double(i.height)))};
}
void finishSelection(State &s,POINT end) {
  auto a=point(s,s.start),b=point(s,end);
  if(s.mode==Mode::calibrate) {
    try {
      size_t used=0; auto text=readText(s.scale); double mm=std::stod(text,&used);
      if(used!=text.size()||!calibrate(s.project.images[s.image],std::hypot(double(a.x-b.x),double(a.y-b.y)),mm)) throw 1;
      s.dirty=true; status(s,"Scale saved for this image. Draw axis-aligned component body boxes."); select(s,s.selected);
    } catch(...) { status(s,"Enter a positive reference length in mm, then drag along the reference."); }
  } else {
    Observation o{s.image,{int(std::min(a.x,b.x)),int(std::min(a.y,b.y)),int(std::abs(a.x-b.x)),int(std::abs(a.y-b.y))}};
    if(!validObservation(s.project,o)||o.box.w<2||o.box.h<2) return;
    if(s.mode==Mode::evidence) {
      if(s.selected==none||!addObservation(s.project,s.selected,o)) { status(s,"Select a component on the same board side; duplicate or invalid evidence rejected."); return; }
    } else {
      if(s.project.components.size()>=max_components) { status(s,"Component limit reached."); return; }
      Component c; c.observations.push_back(o); s.project.components.push_back(std::move(c)); s.selected=s.project.components.size()-1;
    }
    s.dirty=true; list(s); select(s,s.selected); status(s,"Observation recorded. Enter component details; use Attach evidence for another photo.");
  }
  redraw(s);
}
bool writeFile(const std::filesystem::path &path,const std::string &data) {
  auto tmp=path; tmp+=L"."+std::to_wstring(GetCurrentProcessId())+L".tmp";
  try {
    std::ofstream out(tmp,std::ios::binary|std::ios::trunc); out.write(data.data(),std::streamsize(data.size())); out.close();
    if(out&&MoveFileExW(tmp.c_str(),path.c_str(),MOVEFILE_REPLACE_EXISTING|MOVEFILE_WRITE_THROUGH)) return true;
  } catch(...) {}
  DeleteFileW(tmp.c_str()); return false;
}
void command(State &s,int id,int notification) {
  if(id==list_id&&notification==LBN_SELCHANGE) {
    auto n=SendMessageW(s.list,LB_GETCURSEL,0,0); if(apply(s)&&n!=LB_ERR) { select(s,size_t(n)); list(s); } return;
  }
  if(notification!=BN_CLICKED) return;
  std::optional<ModelReference> chosen;
  if(id==choose_model_id) {
    const auto i=SendMessageW(s.model_choice,CB_GETCURSEL,0,0);
    if(i==CB_ERR||size_t(i)>=s.model_candidates.size()){status(s,"Choose a geometry candidate first.");return;}
    chosen=s.model_candidates[size_t(i)].model;
  }
  if(!apply(s)) return;
  switch(id) {
    case import_id: {
      auto path=choose(s.window,false,L"Images (*.png;*.jpg;*.jpeg;*.bmp;*.tif)\0*.png;*.jpg;*.jpeg;*.bmp;*.tif;*.tiff\0All files\0*.*\0");
      if(path.empty()) break;
      if(s.project.images.size()>=max_images) {status(s,"Image limit reached.");break;}
      Image i; i.side=SendMessageW(s.side,BM_GETCHECK,0,0)==BST_CHECKED?Side::bottom:Side::top;
      std::vector<uint32_t> data;
      if(!decode(path,i,data)) {status(s,"Image could not be decoded or exceeds limits.");break;}
      s.project.images.push_back(std::move(i));s.image=s.project.images.size()-1;s.pixels=std::move(data);s.dirty=true;fit(s);
      status(s,"Photo imported. Use Calibrate then draw component boxes; scroll to zoom, right-drag to pan.");break;
    }
    case prev_id: if(s.image!=none&&s.image>0) showImage(s,s.image-1);break;
    case next_id: if(s.image!=none&&s.image+1<s.project.images.size()) showImage(s,s.image+1);break;
    case fit_id:fit(s);break;
    case cal_id:s.mode=Mode::calibrate;status(s,"Enter reference length (mm), then drag along known distance.");break;
    case new_id:s.mode=Mode::add;status(s,"Draw a rectangle around an individual component body.");break;
    case evidence_id:s.mode=Mode::evidence;status(s,"Select an existing component, then draw its body in another photo.");break;
    case apply_id:status(s,"Component details saved in project. Save project to persist.");break;
    case import_catalog_id: {
      if(!s.catalog){status(s,"Local catalog unavailable.");break;}
      auto path=choose(s.window,false,L"Package catalog TSV\0*.tsv\0");
      if(path.empty())break;
      try {
        std::ifstream input(path,std::ios::binary);
        if(!input)throw std::runtime_error("Cannot open catalog file");
        auto count=s.catalog->importTemplates(input);select(s,s.selected);
        status(s,"Imported "+std::to_string(count)+" new public package templates. No data sent.");
      }catch(const std::exception &e){status(s,std::string("Catalog import rejected: ")+e.what());}
      break;
    }
    case import_models_id: {
      if(!s.catalog){status(s,"Local catalog unavailable.");break;}
      auto path=choose(s.window,false,L"Model inventory TSV\0*.tsv\0");
      if(path.empty())break;
      try {
        std::ifstream input(path,std::ios::binary);
        if(!input)throw std::runtime_error("Cannot open model inventory");
        auto count=s.catalog->importModels(input);select(s,s.selected);
        status(s,"Imported "+std::to_string(count)+" inventory rows. "+std::to_string(s.catalog->modelCount())+" local models indexed; measured models can match.");
      }catch(const std::exception &e){status(s,std::string("Model import rejected: ")+e.what());}
      break;
    }
    case choose_model_id: {
      if(!chosen||s.selected==none)break;
      const auto &m=*chosen;
      if(std::none_of(s.model_candidates.begin(),s.model_candidates.end(),[&](const ModelCandidate &v){return v.model.path==m.path&&v.model.source==m.source;})){
        status(s,"Evidence changed; review refreshed candidates.");break;
      }
      auto prompt=wide("Use this unverified model candidate?\r\n"+m.label+"\r\n"+m.manufacturer+" "+m.mpn+"\r\nSource: "+m.source+"\r\n"+m.path);
      if(MessageBoxW(s.window,prompt.c_str(),L"Review model candidate",MB_YESNO|MB_ICONQUESTION)!=IDYES)break;
      auto &c=s.project.components[s.selected];
      const auto note=std::string("CAD candidate: ")+m.label+" | "+m.source+" | "+m.path;
      // Keep the source association in the project/BOM without changing the project format.
      const auto notes=c.notes.empty()?note:c.notes+"; "+note;
      if(notes.size()>1024||m.kind.size()>1024||m.manufacturer.size()>1024||m.mpn.size()>1024){
        status(s,"Candidate metadata exceeds current project field limits; enter details manually.");break;
      }
      c.notes=notes;
      if(!m.kind.empty())c.kind=m.kind;
      // Replace identity fields together: never retain a previous MPN with a new vendor.
      c.manufacturer=m.manufacturer;c.mpn=m.mpn;c.verified=false;
      s.dirty=true;list(s);select(s,s.selected);set(s.package,m.package);
      status(s,"Candidate selected, not verified. Confirm against actual part evidence.");
      break;
    }
    case learn_id: {
      if(!s.catalog||s.selected==none||s.image==none||s.pixels.empty()) {status(s,"Select a component in a loaded image first.");break;}
      const auto &c=s.project.components[s.selected];
      const auto package=utf8(readText(s.package));
      if(c.kind.empty()||c.kind=="Unknown"||package.empty()){status(s,"Enter a known type and verified package label before saving reference.");break;}
      const auto observation=std::find_if(c.observations.rbegin(),c.observations.rend(),[&](const Observation&o){return o.image==s.image;});
      if(observation==c.observations.rend()||!dimensions(s.project,*observation)){status(s,"A calibrated observation in the current image is required.");break;}
      const auto prompt=wide("Save an engineer-approved local reference for "+c.kind+" "+package+"? This does not verify a manufacturer part number.");
      if(MessageBoxW(s.window,prompt.c_str(),L"Save local reference",MB_YESNO|MB_ICONQUESTION)!=IDYES)break;
      const auto &b=observation->box;const auto &im=s.project.images[s.image];
      const double factor=std::min(1.0,128.0/std::max(b.w,b.h));
      const int cw=std::max(1,int(b.w*factor)),ch=std::max(1,int(b.h*factor));
      std::vector<uint32_t> crop(size_t(cw)*ch);
      for(int y=0;y<ch;++y)for(int x=0;x<cw;++x)crop[size_t(y)*cw+x]=s.pixels[size_t(b.y+y*b.h/ch)*im.width+b.x+x*b.w/cw];
      if(s.catalog->learn(c.kind,package,*dimensions(s.project,*observation),cw,ch,crop))status(s,"Reference crop and calibrated geometry saved locally.");
      else status(s,"Duplicate or invalid reference; nothing added.");
      select(s,s.selected);break;
    }
    case save_id:case export_id: {
      bool save=id==save_id;
      auto path=choose(s.window,true,save?L"ComponentFinder project\0*.cfproj\0":L"CSV BOM\0*.csv\0",save?L"cfproj":L"csv");
      if(path.empty()) break;
      std::ostringstream out;
      if(!save) out<<"\xef\xbb\xbf"; // UTF-8 BOM for desktop spreadsheets.
      const auto hint=[&](Dimensions d,const std::string &kind) {
        if(!s.catalog)return (kind=="Resistor"||kind=="Capacitor")?packageHint(d):std::string{};
        std::string result;
        for(const auto &candidate:s.catalog->match(d,kind=="Unknown"?"":kind)) {
          if(!result.empty())result+="; ";
          result+=candidate.kind+" "+candidate.package;
        }
        return result;
      };
      if(!(save?saveProject(out,s.project):exportBom(out,s.project,hint))||(save&&out.str().size()>max_project_bytes)||!writeFile(path,out.str())) {
        status(s,"Could not write file.");break;
      }
      if(save) s.dirty=false;
      status(s,save?"Project saved (photo paths referenced, not copied).":"Preliminary BOM exported; unverified parts remain candidates.");break;
    }
    case load_id: {
      if(!confirmDiscard(s)) break;
      auto path=choose(s.window,false,L"ComponentFinder project\0*.cfproj\0");
      if(path.empty()) break;
      std::ifstream input(path,std::ios::binary);Project p;
      if(!input||!loadProject(input,p)) {status(s,"Invalid or unsupported project; current project preserved.");break;}
      s.project=std::move(p);s.dirty=false;s.image=none;s.pixels.clear();s.selected=none;list(s);select(s,none);
      if(!s.project.images.empty()) showImage(s,0);else redraw(s);break;
    }
  }
}
HWND control(State &s,const wchar_t *cls,const wchar_t *label,int id,int x,int y,int w,int h,DWORD flags=0) {
  auto hnd=CreateWindowExW(0,cls,label,WS_CHILD|WS_VISIBLE|flags,x,y,w,h,s.window,reinterpret_cast<HMENU>(INT_PTR(id)),GetModuleHandleW(nullptr),nullptr);
  if(hnd) SendMessageW(hnd,WM_SETFONT,reinterpret_cast<WPARAM>(GetStockObject(DEFAULT_GUI_FONT)),TRUE);
  return hnd;
}
void layout(State &s) {
  RECT r{};GetClientRect(s.window,&r);const int right=std::max(550,int(r.right)-365);
  s.canvas={10,80,right-10,std::max(100L,r.bottom-34)};
  MoveWindow(s.list,right,80,350,170,TRUE);
  for(const auto &entry:std::array<std::pair<int,HWND>,6>{{{ref_id,s.ref},{kind_id,s.kind},{mark_id,s.mark},{mfr_id,s.mfr},{mpn_id,s.mpn},{notes_id,s.notes}}}) {
    int row=entry.first-ref_id; MoveWindow(entry.second,right+110,260+row*31,240,25,TRUE);
    MoveWindow(GetDlgItem(s.window,entry.first+1000),right,263+row*31,105,24,TRUE);
  }
  MoveWindow(s.verified,right,450,350,25,TRUE);MoveWindow(GetDlgItem(s.window,apply_id),right,480,350,28,TRUE);
  MoveWindow(GetDlgItem(s.window,package_id+1000),right,515,105,24,TRUE);MoveWindow(s.package,right+110,512,120,25,TRUE);
  MoveWindow(GetDlgItem(s.window,learn_id),right+235,512,115,25,TRUE);
  MoveWindow(s.model_choice,right,545,235,180,TRUE);
  MoveWindow(GetDlgItem(s.window,choose_model_id),right+240,545,110,25,TRUE);
  MoveWindow(s.hint,right,578,350,90,TRUE);MoveWindow(s.status,10,std::max(0L,r.bottom-29),std::max(0L,r.right-20),25,TRUE);
  fit(s);InvalidateRect(s.window,nullptr,TRUE);
}
void paint(State &s) {
  PAINTSTRUCT ps{};HDC dc=BeginPaint(s.window,&ps);
  FillRect(dc,&s.canvas,reinterpret_cast<HBRUSH>(COLOR_WINDOW+1));
  if(s.image!=none&&!s.pixels.empty()) {
    const auto &im=s.project.images[s.image];int saved=SaveDC(dc);IntersectClipRect(dc,s.canvas.left,s.canvas.top,s.canvas.right,s.canvas.bottom);
    BITMAPINFO info{};info.bmiHeader.biSize=sizeof(BITMAPINFOHEADER);info.bmiHeader.biWidth=im.width;info.bmiHeader.biHeight=-im.height;
    info.bmiHeader.biPlanes=1;info.bmiHeader.biBitCount=32;info.bmiHeader.biCompression=BI_RGB;
    SetStretchBltMode(dc,COLORONCOLOR);
    StretchDIBits(dc,int(s.canvas.left+s.offset_x),int(s.canvas.top+s.offset_y),int(im.width*s.zoom),int(im.height*s.zoom),
      0,0,im.width,im.height,s.pixels.data(),&info,DIB_RGB_COLORS,SRCCOPY);
    SelectObject(dc,GetStockObject(NULL_BRUSH));SetBkMode(dc,TRANSPARENT);
    for(size_t k=0;k<s.project.components.size();++k) for(const auto &o:s.project.components[k].observations) if(o.image==s.image) {
      COLORREF color=k==s.selected?RGB(255,215,0):s.project.components[k].verified?RGB(0,210,100):RGB(0,190,255);
      HPEN pen=CreatePen(PS_SOLID,2,color); if(!pen) continue;
      HGDIOBJ previous=SelectObject(dc,pen);
      int x=int(s.canvas.left+s.offset_x+o.box.x*s.zoom),y=int(s.canvas.top+s.offset_y+o.box.y*s.zoom);
      Rectangle(dc,x,y,x+int(o.box.w*s.zoom),y+int(o.box.h*s.zoom));
      auto label=wide("#"+std::to_string(k+1));SetTextColor(dc,color);TextOutW(dc,x,y,label.c_str(),int(label.size()));
      SelectObject(dc,previous);DeleteObject(pen);
    }
    if(s.dragging) {
      HPEN pen=CreatePen(PS_DOT,1,RGB(255,255,255));if(pen) {auto old=SelectObject(dc,pen);
        if(s.mode==Mode::calibrate) {MoveToEx(dc,s.start.x,s.start.y,nullptr);LineTo(dc,s.last.x,s.last.y);}
        else Rectangle(dc,std::min(s.start.x,s.last.x),std::min(s.start.y,s.last.y),std::max(s.start.x,s.last.x),std::max(s.start.y,s.last.y));
        SelectObject(dc,old);DeleteObject(pen);}
    }
    RestoreDC(dc,saved);
  } else {
    const wchar_t *msg=L"Import a top or bottom PCB photograph to begin.";
    RECT r=s.canvas;DrawTextW(dc,msg,-1,&r,DT_CENTER|DT_VCENTER|DT_SINGLELINE);
  }
  EndPaint(s.window,&ps);
}
LRESULT CALLBACK wnd(HWND hwnd,UINT msg,WPARAM w,LPARAM l) {
  auto *s=reinterpret_cast<State*>(GetWindowLongPtrW(hwnd,GWLP_USERDATA));
  if(msg==WM_NCCREATE) {s=static_cast<State*>(reinterpret_cast<CREATESTRUCTW*>(l)->lpCreateParams);s->window=hwnd;SetWindowLongPtrW(hwnd,GWLP_USERDATA,reinterpret_cast<LONG_PTR>(s));}
  if(!s) return DefWindowProcW(hwnd,msg,w,l);
  try {
    switch(msg) {
      case WM_CREATE: {
        int x=10;
        for(const auto &b:std::array<std::pair<int,const wchar_t*>,8>{{{import_id,L"Import photo"},{prev_id,L"Previous"},{next_id,L"Next"},{fit_id,L"Fit"},{save_id,L"Save project"},{load_id,L"Load project"},{export_id,L"Export BOM"},{new_id,L"Add part"}}}) {
          if(!control(*s,L"BUTTON",b.second,b.first,x,8,110,28)) return -1;x+=114;
        }
        s->side=control(*s,L"BUTTON",L"Bottom photo",side_id,10,43,120,25,BS_AUTOCHECKBOX);
        control(*s,L"BUTTON",L"Attach evidence",evidence_id,140,43,125,25);
        control(*s,L"STATIC",L"Known mm:",0,275,47,80,20);s->scale=control(*s,L"EDIT",L"10",scale_id,360,43,80,25,WS_BORDER|ES_AUTOHSCROLL);
        control(*s,L"BUTTON",L"Calibrate",cal_id,450,43,105,25);
        control(*s,L"BUTTON",L"Import catalog",import_catalog_id,565,43,125,25);
        control(*s,L"BUTTON",L"Import models",import_models_id,700,43,125,25);
        control(*s,L"STATIC",L"Wheel: zoom | Right-drag: pan",0,700,47,250,22);
        s->list=control(*s,L"LISTBOX",L"",list_id,0,0,1,1,WS_BORDER|WS_VSCROLL|LBS_NOTIFY);
        const wchar_t *labels[]={L"Ref. designator",L"Type",L"Marking",L"Manufacturer",L"MPN",L"Notes"};
        HWND *fields[]={&s->ref,&s->kind,&s->mark,&s->mfr,&s->mpn,&s->notes};
        for(int i=0;i<6;++i) {control(*s,L"STATIC",labels[i],ref_id+i+1000,0,0,1,1);
          *fields[i]=control(*s,L"EDIT",L"",ref_id+i,0,0,1,1,WS_BORDER|ES_AUTOHSCROLL);
          if(!*fields[i]) return -1;SendMessageW(*fields[i],EM_SETLIMITTEXT,1024,0);}
        s->verified=control(*s,L"BUTTON",L"Manufacturer and MPN verified by engineer",verified_id,0,0,1,1,BS_AUTOCHECKBOX);
        control(*s,L"BUTTON",L"Apply details",apply_id,0,0,1,1);
        control(*s,L"STATIC",L"Known package",package_id+1000,0,0,1,1);
        s->package=control(*s,L"EDIT",L"",package_id,0,0,1,1,WS_BORDER|ES_AUTOHSCROLL);
        if(s->package)SendMessageW(s->package,EM_SETLIMITTEXT,128,0);
        control(*s,L"BUTTON",L"Learn reference",learn_id,0,0,1,1);
        s->model_choice=control(*s,L"COMBOBOX",L"",model_choice_id,0,0,1,1,CBS_DROPDOWNLIST|WS_VSCROLL);
        control(*s,L"BUTTON",L"Use candidate",choose_model_id,0,0,1,1);
        s->hint=control(*s,L"STATIC",L"",0,0,0,1,1);s->status=control(*s,L"STATIC",L"",0,0,0,1,1);
        if(!s->list||!s->scale||!s->side||!s->hint||!s->status||!s->verified||!s->package||!s->model_choice)return -1;
        layout(*s);select(*s,none);status(*s,"ComponentFinder preview | Import a calibrated photo; calibrate for local package candidates.");return 0;
      }
      case WM_SIZE:layout(*s);return 0;
      case WM_GETMINMAXINFO:reinterpret_cast<MINMAXINFO*>(l)->ptMinTrackSize={980,760};return 0;
      case WM_COMMAND:command(*s,LOWORD(w),HIWORD(w));return 0;
      case WM_LBUTTONDOWN:case WM_RBUTTONDOWN: {
        POINT p{GET_X_LPARAM(l),GET_Y_LPARAM(l)};
        if(!s->pixels.empty()&&PtInRect(&s->canvas,p)&&apply(*s)) {s->dragging=msg==WM_LBUTTONDOWN;s->panning=!s->dragging;s->start=s->last=p;SetCapture(hwnd);}
        return 0;
      }
      case WM_MOUSEMOVE:if(s->dragging||s->panning) {
        POINT p{GET_X_LPARAM(l),GET_Y_LPARAM(l)};if(s->panning){s->offset_x+=p.x-s->last.x;s->offset_y+=p.y-s->last.y;}
        s->last=p;redraw(*s);
      }return 0;
      case WM_LBUTTONUP:if(s->dragging){s->dragging=false;ReleaseCapture();finishSelection(*s,{GET_X_LPARAM(l),GET_Y_LPARAM(l)});redraw(*s);}return 0;
      case WM_RBUTTONUP:if(s->panning){s->panning=false;ReleaseCapture();}return 0;
      case WM_CAPTURECHANGED:s->dragging=s->panning=false;redraw(*s);return 0;
      case WM_MOUSEWHEEL:if(!s->pixels.empty()) {
        POINT p{GET_X_LPARAM(l),GET_Y_LPARAM(l)};ScreenToClient(hwnd,&p);if(!PtInRect(&s->canvas,p))return 0;
        double old=s->zoom;s->zoom=std::clamp(old*std::pow(1.25,double(GET_WHEEL_DELTA_WPARAM(w))/WHEEL_DELTA),.001,20.0);
        s->offset_x=p.x-s->canvas.left-(p.x-s->canvas.left-s->offset_x)*s->zoom/old;
        s->offset_y=p.y-s->canvas.top-(p.y-s->canvas.top-s->offset_y)*s->zoom/old;redraw(*s);
      }return 0;
      case WM_PAINT:paint(*s);return 0;
      case WM_CLOSE:if(confirmDiscard(*s))DestroyWindow(hwnd);return 0;
      case WM_DESTROY:PostQuitMessage(0);return 0;
    }
  } catch(...) {if(s->status)status(*s,"Operation failed; check image size, storage or available memory.");if(msg==WM_CREATE)return -1;}
  return DefWindowProcW(hwnd,msg,w,l);
}
} // namespace
int WINAPI WinMain(HINSTANCE instance,HINSTANCE,LPSTR command,int show) {
  const HRESULT com=CoInitializeEx(nullptr,COINIT_APARTMENTTHREADED);if(FAILED(com))return 1;
  WNDCLASSW wc{};wc.hInstance=instance;wc.lpfnWndProc=wnd;wc.lpszClassName=L"ComponentFinderWindow";
  wc.hCursor=LoadCursor(nullptr,IDC_ARROW);wc.hbrBackground=reinterpret_cast<HBRUSH>(COLOR_WINDOW+1);
  if(!RegisterClassW(&wc)){CoUninitialize();return 2;}
  State state;
  const bool self_test=command&&std::string(command)=="--self-test";
  try {
    if(self_test)state.catalog=std::make_unique<Catalog>(":memory:");
    else {
      wchar_t module[32768]{};
      DWORD n=GetModuleFileNameW(nullptr,module,DWORD(std::size(module)));
      if(!n||n>=std::size(module))throw std::runtime_error("Cannot locate executable directory");
      auto path=std::filesystem::path(module).parent_path()/L"ComponentFinder.catalog.sqlite3";
      state.catalog=std::make_unique<Catalog>(utf8(path.wstring()));
    }
  }catch(...){if(self_test){CoUninitialize();return 5;}}
  HWND window=CreateWindowW(wc.lpszClassName,L"ComponentFinder - PCB inspection",WS_OVERLAPPEDWINDOW|WS_CLIPCHILDREN,
      CW_USEDEFAULT,CW_USEDEFAULT,1280,800,nullptr,nullptr,instance,&state);
  if(!window){CoUninitialize();return 3;}
  if(self_test){DestroyWindow(window);CoUninitialize();return 0;}
  if(!state.catalog)status(state,"Local catalog unavailable; use a writable portable folder. Inspection still works.");
  ShowWindow(window,show);UpdateWindow(window);MSG msg{};BOOL ret;
  while((ret=GetMessageW(&msg,nullptr,0,0))>0){TranslateMessage(&msg);DispatchMessageW(&msg);}
  CoUninitialize();return ret==-1?4:int(msg.wParam);
}
