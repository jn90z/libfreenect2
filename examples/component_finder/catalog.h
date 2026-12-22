#pragma once
// Offline catalog: no HTTP, telemetry, project upload or automatic lookup.
// Public templates and engineer-approved observations are distinct records.
#include "project.h"
#include "model_library.h"
#include <sqlite3.h>
#include <map>
#include <stdexcept>
#include <tuple>

namespace component_finder {
struct PackageCandidate { std::string kind, package, source; double error; };
class Catalog {
  sqlite3 *db_=nullptr;
  class Statement {
    sqlite3_stmt *stmt_=nullptr;
  public:
    Statement(sqlite3 *db,const char *sql) {
      if(sqlite3_prepare_v2(db,sql,-1,&stmt_,nullptr)!=SQLITE_OK) throw std::runtime_error(sqlite3_errmsg(db));
    }
    ~Statement(){sqlite3_finalize(stmt_);}
    Statement(const Statement &)=delete; Statement &operator=(const Statement &)=delete;
    sqlite3_stmt *get() const {return stmt_;}
    void text(int column,const std::string &s) {
      if(sqlite3_bind_text(stmt_,column,s.data(),int(s.size()),SQLITE_TRANSIENT)!=SQLITE_OK) throw std::runtime_error("Catalog bind failure");
    }
    void real(int column,double v){if(sqlite3_bind_double(stmt_,column,v)!=SQLITE_OK)throw std::runtime_error("Catalog bind failure");}
    void integer(int column,int v){if(sqlite3_bind_int(stmt_,column,v)!=SQLITE_OK)throw std::runtime_error("Catalog bind failure");}
    void blob(int column,const std::vector<uint32_t> &v){
      if(sqlite3_bind_blob(stmt_,column,v.data(),int(v.size()*4),SQLITE_TRANSIENT)!=SQLITE_OK)throw std::runtime_error("Catalog bind failure");
    }
    void done(){if(sqlite3_step(stmt_)!=SQLITE_DONE)throw std::runtime_error("Catalog write failure");}
  };
  void exec(const char *sql) {
    if(sqlite3_exec(db_,sql,nullptr,nullptr,nullptr)!=SQLITE_OK)throw std::runtime_error(sqlite3_errmsg(db_));
  }
  static bool validLabel(const std::string &s) {return !s.empty()&&textOk(s)&&s.size()<=256;}
  static bool validSize(Dimensions d) {return std::isfinite(d.length)&&std::isfinite(d.width)&&d.width>0&&d.length>=d.width&&d.length<=1000;}
  static std::string col(sqlite3_stmt *s,int i) {
    const auto *p=sqlite3_column_text(s,i);return p?std::string(reinterpret_cast<const char*>(p),sqlite3_column_bytes(s,i)):"";
  }
  void addTemplate(const std::string &kind,const std::string &package,Dimensions d,const std::string &source) {
    if(!validLabel(kind)||!validLabel(package)||!validLabel(source)||!validSize(d))throw std::invalid_argument("Invalid package template");
    Statement s(db_,"INSERT OR IGNORE INTO packages(kind,package,length,width,source) VALUES(?,?,?,?,?)");
    s.text(1,kind);s.text(2,package);s.real(3,d.length);s.real(4,d.width);s.text(5,source);s.done();
  }
  void initialize() {
    sqlite3_busy_timeout(db_,3000);
    int version=0;
    {Statement s(db_,"PRAGMA user_version");if(sqlite3_step(s.get())!=SQLITE_ROW)throw std::runtime_error("Catalog version unavailable");version=sqlite3_column_int(s.get(),0);}
    if(version!=0&&version!=1&&version!=2)throw std::runtime_error("Unsupported catalog version");
    exec("BEGIN IMMEDIATE");
    try {
      exec("CREATE TABLE IF NOT EXISTS packages(kind TEXT NOT NULL,package TEXT NOT NULL,length REAL NOT NULL,width REAL NOT NULL,source TEXT NOT NULL,PRIMARY KEY(kind,package,source));"
           "CREATE TABLE IF NOT EXISTS samples(id INTEGER PRIMARY KEY,kind TEXT NOT NULL,package TEXT NOT NULL,length REAL NOT NULL,width REAL NOT NULL,pixel_width INTEGER NOT NULL,pixel_height INTEGER NOT NULL,bgra BLOB NOT NULL,created TEXT NOT NULL DEFAULT CURRENT_TIMESTAMP,UNIQUE(kind,package,length,width,pixel_width,pixel_height,bgra));"
           "CREATE INDEX IF NOT EXISTS sample_kind ON samples(kind,package);");
      if(version==0) {
        struct Nominal {const char *name;double l,w;};
        constexpr Nominal sizes[]={{"01005",.4,.2},{"0201",.6,.3},{"0402",1,.5},{"0603",1.6,.8},{"0805",2,1.25},
          {"1206",3.2,1.6},{"1210",3.2,2.5},{"2010",5,2.5},{"2512",6.3,3.2}};
        for(const auto &p:sizes) {
          addTemplate("Resistor",p.name,{p.l,p.w},"Generic nominal chip dimensions; verify datasheet");
          const double width=std::string(p.name)=="0805"?1.2:p.w;
          addTemplate("Capacitor",p.name,{p.l,width},"Generic nominal chip dimensions; verify datasheet");
        }
        addTemplate("LED","2835",{3.5,2.8},"Cree LED J Series 2835 datasheet; generic size only");
        exec("PRAGMA user_version=1");
      }
      exec("CREATE TABLE IF NOT EXISTS models(label TEXT NOT NULL,kind TEXT NOT NULL,manufacturer TEXT NOT NULL,mpn TEXT NOT NULL,path TEXT NOT NULL,source TEXT NOT NULL,package TEXT NOT NULL,length REAL NOT NULL,width REAL NOT NULL,height REAL NOT NULL,pitch REAL NOT NULL,pins INTEGER NOT NULL,PRIMARY KEY(path,source));"
           "CREATE INDEX IF NOT EXISTS model_dimensions ON models(length,width);"
           "PRAGMA user_version=2");
      exec("COMMIT");
    }catch(...){sqlite3_exec(db_,"ROLLBACK",nullptr,nullptr,nullptr);throw;}
  }
public:
  explicit Catalog(const std::string &path) {
    if(sqlite3_open_v2(path.c_str(),&db_,SQLITE_OPEN_READWRITE|SQLITE_OPEN_CREATE|SQLITE_OPEN_FULLMUTEX,nullptr)!=SQLITE_OK) {
      if(db_)sqlite3_close(db_);
      db_=nullptr;throw std::runtime_error("Cannot open local catalog");
    }
    try{initialize();}catch(...){sqlite3_close(db_);db_=nullptr;throw;}
  }
  ~Catalog(){if(db_)sqlite3_close(db_);}
  Catalog(const Catalog &)=delete;Catalog &operator=(const Catalog &)=delete;
  // Import a strict local TSV: kind, package, length mm, width mm, provenance.
  // No project data leaves the process; existing provenance records are retained.
  size_t importTemplates(std::istream &source) {
    std::string data;char c;
    while(source.get(c)){if(data.size()>=max_project_bytes)throw std::runtime_error("Catalog import too large");data+=c;}
    if(!source.eof()||source.bad())throw std::runtime_error("Catalog import read failure");
    std::istringstream in(data);std::string line;
    if(!std::getline(in,line))throw std::runtime_error("Empty catalog");
    if(!line.empty()&&line.back()=='\r')line.pop_back();
    if(line!="kind\tpackage\tlength_mm\twidth_mm\tsource")throw std::runtime_error("Invalid catalog header");
    size_t inserted=0,rows=0;
    exec("BEGIN IMMEDIATE");
    try {
      while(std::getline(in,line)) {
        if(!line.empty()&&line.back()=='\r')line.pop_back();
        if(line.empty())continue;
        if(++rows>100000)throw std::runtime_error("Catalog row limit");
        std::array<std::string,5> fields;size_t start=0;
        for(size_t i=0;i<4;++i){auto end=line.find('\t',start);if(end==std::string::npos)throw std::runtime_error("Missing catalog column");fields[i]=line.substr(start,end-start);start=end+1;}
        fields[4]=line.substr(start);if(fields[4].find('\t')!=std::string::npos)throw std::runtime_error("Extra catalog column");
        const auto number=[](const std::string &s){std::istringstream input(s);input.imbue(std::locale::classic());double d;char tail;
          if(!(input>>d)||(input>>tail)||!std::isfinite(d))throw std::runtime_error("Invalid catalog dimension");
          return d;};
        double l=number(fields[2]),w=number(fields[3]);
        addTemplate(fields[0],fields[1],{std::max(l,w),std::min(l,w)},fields[4]);inserted+=size_t(sqlite3_changes(db_));
      }
      exec("COMMIT");return inserted;
    }catch(...){sqlite3_exec(db_,"ROLLBACK",nullptr,nullptr,nullptr);throw;}
  }
  bool learn(const std::string &kind,const std::string &package,Dimensions d,int width,int height,const std::vector<uint32_t> &crop) {
    if(!validLabel(kind)||!validLabel(package)||!validSize(d)||width<1||height<1||width>128||height>128||
       crop.size()!=size_t(width)*height)return false;
    Statement s(db_,"INSERT OR IGNORE INTO samples(kind,package,length,width,pixel_width,pixel_height,bgra) VALUES(?,?,?,?,?,?,?)");
    s.text(1,kind);s.text(2,package);s.real(3,d.length);s.real(4,d.width);s.integer(5,width);s.integer(6,height);s.blob(7,crop);s.done();
    return sqlite3_changes(db_)!=0;
  }
  // An imported CAD inventory can include unmeasured models. Those are indexed
  // but never proposed by the geometry matcher until dimensions are supplied.
  size_t importModels(std::istream &source) {
    std::string data;char ch;
    while(source.get(ch)){if(data.size()>=max_project_bytes)throw std::runtime_error("Model import too large");data+=ch;}
    if(!source.eof()||source.bad())throw std::runtime_error("Model import read failure");
    std::istringstream in(data);std::string line;
    if(!std::getline(in,line))throw std::runtime_error("Empty model inventory");
    if(!line.empty()&&line.back()=='\r')line.pop_back();
    if(line.compare(0,3,"\xef\xbb\xbf")==0)line.erase(0,3);
    if(line!="label\tkind\tmanufacturer\tmpn\tpath\tsource\tpackage\tlength_mm\twidth_mm\theight_mm\tpitch_mm\tpins")
      throw std::runtime_error("Invalid model inventory header");
    const auto number=[](const std::string &v){
      if(v.empty())return 0.0;
      std::istringstream read(v);read.imbue(std::locale::classic());double x;char tail;
      if(!(read>>x)||(read>>tail)||!std::isfinite(x)||x<0||x>10000)throw std::runtime_error("Invalid model measurement");
      return x;};
    size_t rows=0;
    exec("BEGIN IMMEDIATE");
    try {
      while(std::getline(in,line)){
        if(!line.empty()&&line.back()=='\r')line.pop_back();
        if(line.empty())continue;
        if(++rows>100000)throw std::runtime_error("Model row limit");
        std::array<std::string,12> v;size_t pos=0;
        for(size_t i=0;i+1<v.size();++i){auto end=line.find('\t',pos);if(end==std::string::npos)throw std::runtime_error("Missing inventory column");v[i]=line.substr(pos,end-pos);pos=end+1;}
        v.back()=line.substr(pos);if(v.back().find('\t')!=std::string::npos)throw std::runtime_error("Extra inventory column");
        double l=number(v[7]),w=number(v[8]),pins=number(v[11]);
        if(std::floor(pins)!=pins)throw std::runtime_error("Invalid pin count");
        ModelReference m{v[0],v[1],v[2],v[3],v[4],v[5],v[6],std::max(l,w),std::min(l,w),number(v[9]),number(v[10]),int(pins)};
        if(!validModel(m))throw std::runtime_error("Invalid model reference");
        Statement stmt(db_,"INSERT INTO models VALUES(?,?,?,?,?,?,?,?,?,?,?,?) ON CONFLICT(path,source) DO UPDATE SET "
          "label=excluded.label,kind=CASE WHEN excluded.kind='' THEN kind ELSE excluded.kind END,"
          "manufacturer=CASE WHEN excluded.manufacturer='' THEN manufacturer ELSE excluded.manufacturer END,"
          "mpn=CASE WHEN excluded.mpn='' THEN mpn ELSE excluded.mpn END,package=CASE WHEN excluded.package='' THEN package ELSE excluded.package END,"
          "length=CASE WHEN excluded.length=0 THEN length ELSE excluded.length END,width=CASE WHEN excluded.width=0 THEN width ELSE excluded.width END,"
          "height=CASE WHEN excluded.height=0 THEN height ELSE excluded.height END,pitch=CASE WHEN excluded.pitch=0 THEN pitch ELSE excluded.pitch END,"
          "pins=CASE WHEN excluded.pins=0 THEN pins ELSE excluded.pins END");
        for(int i=0;i<7;++i)stmt.text(i+1,v[size_t(i)]);
        stmt.real(8,m.length);stmt.real(9,m.width);stmt.real(10,m.height);stmt.real(11,m.pitch);stmt.integer(12,m.pins);stmt.done();
      }
      exec("COMMIT");return rows;
    }catch(...){sqlite3_exec(db_,"ROLLBACK",nullptr,nullptr,nullptr);throw;}
  }
  size_t modelCount() {
    Statement s(db_,"SELECT COUNT(*) FROM models");
    if(sqlite3_step(s.get())!=SQLITE_ROW)throw std::runtime_error("Model count failed");
    return size_t(sqlite3_column_int64(s.get(),0));
  }
  std::vector<ModelCandidate> matchModels(const ModelEvidence &e,const std::string &kind="") {
    if(e.views.empty()||!validSize(e.views.front()))return {};
    // Index prefilter on the first observation; the core scorer checks all views.
    Statement s(db_,"SELECT label,kind,manufacturer,mpn,path,source,package,length,width,height,pitch,pins FROM models "
         "WHERE length BETWEEN ?1 AND ?2 AND width BETWEEN ?3 AND ?4 AND (?5='' OR kind='' OR kind=?5 COLLATE NOCASE)");
    auto d=e.views.front();s.real(1,d.length/1.25);s.real(2,d.length/.75);s.real(3,d.width/1.25);s.real(4,d.width/.75);s.text(5,kind);
    std::vector<ModelCandidate> result;
    int rc;
    while((rc=sqlite3_step(s.get()))==SQLITE_ROW){
      ModelReference m{col(s.get(),0),col(s.get(),1),col(s.get(),2),col(s.get(),3),col(s.get(),4),col(s.get(),5),col(s.get(),6),
        sqlite3_column_double(s.get(),7),sqlite3_column_double(s.get(),8),sqlite3_column_double(s.get(),9),sqlite3_column_double(s.get(),10),sqlite3_column_int(s.get(),11)};
      if(auto error=modelError(m,e))result.push_back({std::move(m),*error});
    }
    if(rc!=SQLITE_DONE)throw std::runtime_error("Model lookup failed");
    std::sort(result.begin(),result.end(),[](const auto&a,const auto&b){return std::tie(a.error,a.model.path,a.model.source)<std::tie(b.error,b.model.path,b.model.source);});
    if(result.size()>20)result.resize(20);
    return result;
  }
  size_t sampleCount() {
    Statement s(db_,"SELECT COUNT(*) FROM samples");
    if(sqlite3_step(s.get())!=SQLITE_ROW)throw std::runtime_error("Catalog count failed");
    return size_t(sqlite3_column_int64(s.get(),0));
  }
  std::vector<PackageCandidate> match(Dimensions d,const std::string &kind="") {
    if(!validSize(d))return {};
    // Geometry is a candidate generator, not a class/MPN determination.
    Statement s(db_,"SELECT kind,package,length,width,source FROM packages WHERE (?1='' OR kind=?1 COLLATE NOCASE) "
      "UNION ALL SELECT kind,package,length,width,'Engineer-approved reference' FROM samples WHERE (?1='' OR kind=?1 COLLATE NOCASE)");
    s.text(1,kind);
    std::map<std::pair<std::string,std::string>,PackageCandidate> best;
    int rc;
    while((rc=sqlite3_step(s.get()))==SQLITE_ROW) {
      Dimensions nominal{sqlite3_column_double(s.get(),2),sqlite3_column_double(s.get(),3)};
      if(!validSize(nominal))continue;
      double a=std::abs(d.length-nominal.length)/nominal.length,b=std::abs(d.width-nominal.width)/nominal.width;
      if(a>.25||b>.25)continue;
      PackageCandidate c{col(s.get(),0),col(s.get(),1),col(s.get(),4),a+b};
      const auto key=std::make_pair(c.kind,c.package);auto prev=best.find(key);
      if(prev==best.end()||c.error<prev->second.error)best.insert_or_assign(key,std::move(c));
    }
    if(rc!=SQLITE_DONE)throw std::runtime_error("Catalog search failed");
    std::vector<PackageCandidate> out;for(auto &entry:best)out.push_back(std::move(entry.second));
    std::sort(out.begin(),out.end(),[](const auto&a,const auto&b){return a.error<b.error||(a.error==b.error&&std::tie(a.kind,a.package)<std::tie(b.kind,b.package));});
    if(out.size()>5)out.resize(5);
    return out;
  }
};
} // namespace component_finder
