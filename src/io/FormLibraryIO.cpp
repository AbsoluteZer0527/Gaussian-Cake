#include "FormLibraryIO.h"
#include "AtomicFile.h"
#include "SplatBake.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <numeric>
#include <stdexcept>

using Json=nlohmann::json;
namespace fs=std::filesystem;
namespace {
using Bytes=std::vector<unsigned char>;
constexpr uint64_t kMaxBytes=512ull*1024*1024;
void Require(bool yes,const char* why) { if(!yes) throw std::runtime_error(why); }
Json StateMachineJson(const FormStateMachine& graph) {
    Json result={{"version",1},{"initial",graph.initial},{"allow_any",graph.allowAny},
                 {"positions",Json::array()},{"transitions",Json::array()}};
    for(auto p:graph.positions) result["positions"].push_back({p.x,p.y});
    for(const auto& edge:graph.transitions)
        result["transitions"].push_back({{"from",edge.from},{"to",edge.to},{"duration",edge.duration}});
    return result;
}
FormStateMachine ReadStateMachine(const Json& j) {
    Require(j.is_object() && j.at("version")==1,"Unsupported form state machine");
    FormStateMachine graph;graph.enabled=true;
    graph.initial=j.at("initial").get<std::string>();
    graph.allowAny=j.value("allow_any",false);
    const auto& positions=j.at("positions");const auto& edges=j.at("transitions");
    Require(positions.is_array() && positions.size()<=128 && edges.is_array() && edges.size()<=128*127,
            "Invalid state machine layout or transitions");
    for(const auto& p:positions) {
        Require(p.is_array() && p.size()==2,"Invalid state position");
        graph.positions.emplace_back(p[0].get<float>(),p[1].get<float>());
    }
    for(const auto& edge:edges)
        graph.transitions.push_back({edge.at("from").get<std::string>(),edge.at("to").get<std::string>(),edge.at("duration").get<float>()});
    return graph;
}
void U32(std::ostream& o,uint32_t n) { char b[4];for(int i=0;i<4;++i)b[i]=char(n>>(8*i));o.write(b,4); }
void F32(std::ostream& o,float f) { Require(std::isfinite(f),"Non-finite form attribute");uint32_t b;std::memcpy(&b,&f,4);U32(o,b); }
void V3(std::ostream& o,glm::vec3 v) { F32(o,v.x);F32(o,v.y);F32(o,v.z); }
uint32_t U32(const Bytes& b,size_t at) {
    Require(at<=b.size() && b.size()-at>=4,"Truncated binary form file");
    return uint32_t(b[at])|(uint32_t(b[at+1])<<8)|(uint32_t(b[at+2])<<16)|(uint32_t(b[at+3])<<24);
}
float F32(const Bytes& b,size_t at) { auto v=U32(b,at);float f;std::memcpy(&f,&v,4);Require(std::isfinite(f),"Non-finite binary form attribute");return f; }
glm::vec3 V3(const Bytes& b,size_t at) {return {F32(b,at),F32(b,at+4),F32(b,at+8)};}
glm::vec3 V3(const Json& j) {Require(j.is_array()&&j.size()==3,"Expected a three-component vector");return {j[0].get<float>(),j[1].get<float>(),j[2].get<float>()};}
std::vector<glm::vec3> Vectors(const Json& j) {Require(j.is_array()&&j.size()<=1000000,"Invalid vector array size");std::vector<glm::vec3> v;v.reserve(j.size());for(const auto& a:j)v.push_back(V3(a));return v;}
Bytes Read(const fs::path& p) {
    auto size=fs::file_size(p);Require(size<=kMaxBytes,"Form input exceeds 512 MiB");
    std::ifstream in(p,std::ios::binary);Require(bool(in),"Cannot open form input");
    Bytes b(static_cast<size_t>(size));in.read(reinterpret_cast<char*>(b.data()),std::streamsize(b.size()));Require(bool(in),"Cannot read complete form input");return b;
}
Json ReadJson(const fs::path& p) {auto b=Read(p);return Json::parse(b.begin(),b.end());}
void CheckDuration(float duration) { Require(std::isfinite(duration)&&duration>=.01f&&duration<=3600,"Invalid morph duration"); }
Splat Record(const Bytes& b,size_t at) {
    Splat s;s.mean=V3(b,at);s.rot={F32(b,at+24),F32(b,at+12),F32(b,at+16),F32(b,at+20)};
    auto log=V3(b,at+28);Require(glm::all(glm::greaterThanEqual(log,glm::vec3(-80)))&&glm::all(glm::lessThanEqual(log,glm::vec3(80))),"Log scale out of range");
    s.scale=glm::exp(log);s.color=V3(b,at+40);s.opacity=F32(b,at+52);return s;
}
void Record(std::ostream& o,const Splat& s) {
    V3(o,s.mean);F32(o,s.rot.x);F32(o,s.rot.y);F32(o,s.rot.z);F32(o,s.rot.w);
    V3(o,glm::log(s.scale));V3(o,s.color);F32(o,s.opacity);
}
std::pair<glm::vec3,glm::vec3> Bounds(const SplatFormLibrary& l) {
    glm::vec3 lo(std::numeric_limits<float>::max()),hi(-std::numeric_limits<float>::max());
    for(const auto& f:l.forms)for(const auto& s:f) {
        auto radius=glm::vec3(3*std::max({s.scale.x,s.scale.y,s.scale.z}));
        lo=glm::min(lo,s.mean-radius);hi=glm::max(hi,s.mean+radius);
    }
    return {lo,hi};
}
void CompareSource(const std::vector<Splat>& a,const std::vector<Splat>& b) {
    Require(a.size()==b.size(),"Form sources do not share the same splat count");
    for(size_t i=0;i<a.size();++i) {
        Require(glm::length(a[i].mean-b[i].mean)<1e-6f && glm::length(a[i].scale-b[i].scale)<1e-6f &&
                glm::length(a[i].color-b[i].color)<1e-6f && std::abs(a[i].opacity-b[i].opacity)<1e-6f &&
                std::min(glm::length(a[i].rot-b[i].rot),glm::length(a[i].rot+b[i].rot))<1e-6f,
                "Clips do not share the same source splat identities; prepare them against one reference");
    }
}
struct ClipEndpoint {std::vector<Splat> first,endpoint;};
ClipEndpoint ReadEndpoint(const fs::path& path,int frame) {
    auto b=Read(path);
    Require(b.size()>=64 && std::memcmp(b.data(),"GCSPLAT\0",8)==0,"Expected a GCSPLAT clip");
    auto count=U32(b,16),frames=U32(b,20),fps=U32(b,24);
    Require(U32(b,8)==1&&U32(b,12)==64&&U32(b,28)==1&&U32(b,36)==56,"Unsupported GCSPLAT contract");
    Require(count>0&&count<=500000&&frames>=2&&fps>=1&&fps<=120,"Invalid GCSPLAT dimensions");
    Require(frame>=0&&uint32_t(frame)<frames,"Clip frame is out of range");
    Require(b.size()==64ull+4ull*frames+56ull*count*frames,"Truncated or trailing GCSPLAT data");
    float duration=F32(b,32);CheckDuration(duration);
    float previous=-1;
    for(uint32_t f=0;f<frames;++f) {
        float t=F32(b,64+4ull*f);Require(t>previous&&t<=duration,"Invalid GCSPLAT timestamps");previous=t;
        if(f==0)Require(t==0,"GCSPLAT must start at zero");
    }
    Require(previous==duration,"GCSPLAT must end at its duration");
    ClipEndpoint result;result.first.reserve(count);result.endpoint.reserve(count);
    for(uint32_t i=0;i<count;++i) {
        result.first.push_back(Record(b,64ull+4ull*frames+56ull*i));
        result.endpoint.push_back(Record(b,64ull+4ull*frames+56ull*(uint64_t(frame)*count+i)));
    }
    // Validate endpoint attributes through the same contract as real libraries.
    SplatFormLibrary check{{"first","endpoint"},{result.first,result.endpoint},duration};ValidateFormLibrary(check);
    return result;
}
float Linear(float x) {x=std::clamp(x,0.f,1.f);return x<=.04045f?x/12.92f:std::pow((x+.055f)/1.055f,2.4f);}
void SourceColor(std::vector<Splat>& form,bool dcOnly) {
    for(auto& s:form) {
        Require(dcOnly||SH::IsZero(s.sh),"Source contains view-dependent SH; set dc_only:true to explicitly discard it");
        s.sh=SH::Zero();s.color={Linear(s.color.r),Linear(s.color.g),Linear(s.color.b)};
    }
}
void Transform(std::vector<Splat>& form,const Json& entry) {
    float scale=entry.value("scale",1.f);auto center=entry.contains("center")?V3(entry["center"]):glm::vec3(0);
    Require(std::isfinite(scale)&&scale>=.0001f&&scale<=10000,"Invalid form scale");
    for(auto& s:form) {s.mean=s.mean*scale+center;s.scale*=scale;}
}
void AppendU32(Bytes& b,uint32_t v) {for(int i=0;i<4;++i)b.push_back(static_cast<unsigned char>(v>>(8*i)));}
void AppendFloat(Bytes& b,float f) {Require(std::isfinite(f),"Non-finite GLB attribute");uint32_t n;std::memcpy(&n,&f,4);AppendU32(b,n);}
void BE32(Bytes& b,uint32_t v) {for(int i=3;i>=0;--i)b.push_back(static_cast<unsigned char>(v>>(8*i)));}
uint32_t CRC(const unsigned char* p,size_t n) {uint32_t c=~0u;for(size_t i=0;i<n;++i){c^=p[i];for(int k=0;k<8;++k)c=(c>>1)^(0xedb88320u&uint32_t(-int(c&1)));}return ~c;}
void Chunk(Bytes& b,const char* kind,const Bytes& data) {BE32(b,uint32_t(data.size()));size_t p=b.size();b.insert(b.end(),kind,kind+4);b.insert(b.end(),data.begin(),data.end());BE32(b,CRC(b.data()+p,b.size()-p));}
void WriteBytes(const fs::path& p,const Bytes& b) {WriteFileAtomic(p,[&](std::ostream& o){o.write(reinterpret_cast<const char*>(b.data()),std::streamsize(b.size()));});}
void ColorAtlas(const fs::path& path,const TopologyFormLibrary& l) {
    constexpr size_t width=1024;size_t count=l.forms[0].positions.size(),rows=(count+width-1)/width,height=rows*l.forms.size();
    Bytes raw;raw.reserve((1+width*3)*height);
    for(size_t y=0;y<height;++y) {
        raw.push_back(0);size_t f=y/rows,row=y%rows;
        for(size_t x=0;x<width;++x) {size_t i=row*width+x;auto color=i<count?l.forms[f].colors[i]:glm::vec3(0);for(int c=0;c<3;++c)raw.push_back(static_cast<unsigned char>(std::lround(color[c]*255)));}
    }
    Bytes z{0x78,0x01};
    for(size_t offset=0;offset<raw.size();) {size_t n=std::min<size_t>(65535,raw.size()-offset);z.push_back(offset+n==raw.size()?1:0);z.push_back(n&255);z.push_back((n>>8)&255);z.push_back((~n)&255);z.push_back(((~n)>>8)&255);z.insert(z.end(),raw.begin()+offset,raw.begin()+offset+n);offset+=n;}
    uint32_t a=1,b=0;for(auto v:raw){a=(a+v)%65521;b=(b+a)%65521;}BE32(z,(b<<16)|a);
    Bytes png{137,80,78,71,13,10,26,10},header;BE32(header,uint32_t(width));BE32(header,uint32_t(height));header.insert(header.end(),{8,2,0,0,0});
    Chunk(png,"IHDR",header);Chunk(png,"IDAT",z);Chunk(png,"IEND",{});WriteBytes(path,png);
}
void TopologyGLB(const fs::path& path,const TopologyFormLibrary& l) {
    Bytes bin;
    Json j={{"asset",{{"version","2.0"},{"generator","Gaussian Cake form library"}}},{"bufferViews",Json::array()},{"accessors",Json::array()}};
    auto view=[&](const Bytes& data,int target) {size_t at=bin.size();bin.insert(bin.end(),data.begin(),data.end());int id=int(j["bufferViews"].size());j["bufferViews"].push_back({{"buffer",0},{"byteOffset",at},{"byteLength",data.size()},{"target",target}});return id;};
    auto attribute=[&](const std::vector<float>& values,int dimensions,const char* kind,bool bounds) {
        Bytes bytes;bytes.reserve(values.size()*4);for(auto f:values)AppendFloat(bytes,f);
        Json a={{"bufferView",view(bytes,34962)},{"componentType",5126},{"count",values.size()/dimensions},{"type",kind}};
        if(bounds) {std::vector<float> lo(dimensions,std::numeric_limits<float>::max()),hi(dimensions,-std::numeric_limits<float>::max());for(size_t i=0;i<values.size();++i){lo[i%dimensions]=std::min(lo[i%dimensions],values[i]);hi[i%dimensions]=std::max(hi[i%dimensions],values[i]);}a["min"]=lo;a["max"]=hi;}
        int id=int(j["accessors"].size());j["accessors"].push_back(a);return id;
    };
    auto vectors=[&](const std::vector<glm::vec3>& values,const std::vector<glm::vec3>* base,bool bounds) {std::vector<float> flat;flat.reserve(values.size()*3);for(size_t i=0;i<values.size();++i){auto v=values[i]-(base?(*base)[i]:glm::vec3(0));flat.insert(flat.end(),{v.x,v.y,v.z});}return attribute(flat,3,"VEC3",bounds);};
    Bytes indices;for(unsigned i:l.indices)AppendU32(indices,i);
    int indexAccessor=int(j["accessors"].size());j["accessors"].push_back({{"bufferView",view(indices,34963)},{"componentType",5125},{"count",l.indices.size()},{"type","SCALAR"}});
    size_t n=l.forms[0].positions.size(),rows=(n+1023)/1024;
    std::vector<float> uv;uv.reserve(n*2);for(size_t i=0;i<n;++i){uv.push_back((float(i%1024)+.5f)/1024);uv.push_back((float(i/1024)+.5f)/float(rows));}
    auto& base=l.forms[0];Json attrs={{"POSITION",vectors(base.positions,nullptr,true)},{"NORMAL",vectors(base.normals,nullptr,false)},{"COLOR_0",vectors(base.colors,nullptr,false)},{"TEXCOORD_0",attribute(uv,2,"VEC2",false)}};
    Json targets=Json::array();for(size_t f=1;f<l.forms.size();++f)targets.push_back({{"POSITION",vectors(l.forms[f].positions,&base.positions,true)},{"NORMAL",vectors(l.forms[f].normals,&base.normals,false)}});
    std::vector<std::string> names(l.names.begin()+1,l.names.end());
    Json primitive={{"attributes",attrs},{"indices",indexAccessor},{"targets",targets},{"material",0}};
    Json mesh={{"name","GaussianCakeForms"},{"weights",std::vector<float>(names.size(),0)},
               {"extras",{{"targetNames",names}}},{"primitives",Json::array({primitive})}};
    j["meshes"]=Json::array({mesh});
    j["materials"]=Json::array({{{"name","Form appearance"},{"doubleSided",true},{"extensions",{{"KHR_materials_unlit",Json::object()}}},{"pbrMetallicRoughness",{{"metallicFactor",0},{"roughnessFactor",1}}}}});
    j["extensionsUsed"]={"KHR_materials_unlit"};j["nodes"]=Json::array({{{"name","GaussianCakeForms"},{"mesh",0}}});j["scenes"]=Json::array({{{"nodes",{0}}}});j["scene"]=0;
    j["buffers"]=Json::array({{{"byteLength",bin.size()}}});j["extras"]={{"format","GaussianCakeFormLibrary"},{"version",1},{"names",l.names},{"duration",l.duration},{"color_texture","form_colors.png"},{"color_space","linear"},{"rows_per_form",rows}};
    auto json=j.dump();while(json.size()%4)json.push_back(' ');
    WriteFileAtomic(path,[&](std::ostream& out){U32(out,0x46546c67);U32(out,2);U32(out,uint32_t(28+json.size()+bin.size()));U32(out,uint32_t(json.size()));U32(out,0x4e4f534a);out.write(json.data(),std::streamsize(json.size()));U32(out,uint32_t(bin.size()));U32(out,0x004e4942);out.write(reinterpret_cast<const char*>(bin.data()),std::streamsize(bin.size()));});
}
}

void SaveSplatFormLibrary(const std::string& path,const SplatFormLibrary& l) {
    ValidateFormLibrary(l);auto bounds=Bounds(l);
    std::string metadata=Json{{"names",l.names},{"reference",0},{"profile","endpoint-v1"}}.dump();while(metadata.size()%4)metadata.push_back(' ');
    Require(64ull+metadata.size()+56ull*l.forms.size()*l.forms[0].size()<=kMaxBytes,"Form library exceeds 512 MiB");
    WriteFileAtomic(fs::u8path(path),[&](std::ostream& out){out.write("GCFORMS\0",8);U32(out,1);U32(out,64);U32(out,uint32_t(l.forms[0].size()));U32(out,uint32_t(l.forms.size()));U32(out,uint32_t(metadata.size()));U32(out,1);U32(out,56);F32(out,l.duration);V3(out,bounds.first);V3(out,bounds.second);out.write(metadata.data(),std::streamsize(metadata.size()));for(const auto& f:l.forms)for(const auto& s:f)Record(out,s);});
}
SplatFormLibrary LoadSplatFormLibrary(const std::string& path) {
    auto b=Read(fs::u8path(path));Require(b.size()>=64&&std::memcmp(b.data(),"GCFORMS\0",8)==0,"Expected a GCFORMS library");
    Require(U32(b,8)==1&&U32(b,12)==64&&U32(b,28)==1&&U32(b,32)==56,"Unsupported GCFORMS contract");
    auto count=U32(b,16),forms=U32(b,20),meta=U32(b,24);
    Require(count>0&&count<=500000&&forms>=2&&forms<=128&&meta>0&&meta%4==0&&meta<=65536,"Invalid GCFORMS dimensions");
    Require(b.size()==64ull+meta+56ull*count*forms,"Truncated or trailing GCFORMS data");
    auto j=Json::parse(b.begin()+64,b.begin()+64+meta);Require(j.at("reference")==0&&j.at("profile")=="endpoint-v1","Unsupported form library profile");
    SplatFormLibrary l;l.names=j.at("names").get<std::vector<std::string>>();l.duration=F32(b,36);
    for(uint32_t f=0;f<forms;++f){std::vector<Splat> form;form.reserve(count);for(uint32_t i=0;i<count;++i)form.push_back(Record(b,64ull+meta+56ull*(uint64_t(f)*count+i)));l.forms.push_back(std::move(form));}
    ValidateFormLibrary(l);auto bounds=Bounds(l);auto lo=V3(b,40),hi=V3(b,52);
    Require(glm::all(glm::lessThanEqual(lo,hi))&&glm::all(glm::lessThanEqual(lo,bounds.first+glm::vec3(.0001f)))&&glm::all(glm::greaterThanEqual(hi,bounds.second-glm::vec3(.0001f))),"Form library bounds do not enclose its geometry");
    return l;
}
FormLibraryBundle LoadFormProject(const std::string& path) {
    auto project=fs::absolute(fs::u8path(path));auto dir=project.parent_path();auto j=ReadJson(project);
    Require(j.at("format")=="GaussianCakeFormProject"&&j.at("version")==1,"Unsupported form project format");
    float duration=j.value("default_duration",1.5f);CheckDuration(duration);
    FormLibraryBundle result;result.splats.duration=result.topology.duration=duration;
    if(j.contains("topology")) {
        auto t=ReadJson(dir/fs::u8path(j["topology"].at("path").get<std::string>()));
        Require(t.at("format")=="GaussianCakeSharedTopology"&&t.at("version")==1,"Unsupported prepared topology format");
        auto& l=result.topology;l.names=t.at("names").get<std::vector<std::string>>();l.indices=t.at("indices").get<std::vector<unsigned>>();
        Require(t.at("forms").size()==l.names.size(),"Topology names and forms differ");
        for(size_t f=0;f<l.names.size();++f){const auto& form=t["forms"][f];Require(form.at("name")==l.names[f],"Topology form order differs from names");l.forms.push_back({Vectors(form.at("positions")),Vectors(form.at("normals")),Vectors(form.at("colors"))});}
    }
    if(j.contains("splats")) {
        const auto& settings=j["splats"];const auto& forms=settings.at("forms");auto& l=result.splats;
        Require(forms.is_array()&&forms.size()>=2&&forms.size()<=128,"Invalid splat form list");
        Require(settings.at("reference")==forms[0].at("name"),"First form must be the reference");
        bool sourceMode=forms[0].contains("source");std::vector<Splat> reference;
        for(size_t f=0;f<forms.size();++f) {
            const auto& entry=forms[f];l.names.push_back(entry.at("name").get<std::string>());
            Require(entry.contains("source")==sourceMode && entry.contains("clip")!=sourceMode,"Do not mix source and clip preparation");
            std::vector<Splat> first,endpoint;
            if(sourceMode) {
                SplatBakeSettings s;s.pathA=(dir/fs::u8path(forms[0].at("source").get<std::string>())).u8string();s.pathB=(dir/fs::u8path(entry.at("source").get<std::string>())).u8string();
                s.splatCount=settings.value("count",48000);s.sampleCount=settings.value("samples",1200);s.mixtureK=settings.value("mixtures",8);s.colorMatch=settings.value("color_match",.35f);s.sizeMul=settings.value("size",1.f);
                s.curvatureSampling=settings.value("curvature_sampling",0.f);
                s.ply.up=PlyLoadOptions::Up(settings.value("up",0));s.ply.cropRadius=settings.value("crop",100.f);
                auto bake=RunSplatBake(s);if(!bake.ok)throw std::runtime_error(bake.status);
                first=std::move(bake.start);endpoint=f==0?first:std::move(bake.end);
                bool dc=settings.value("dc_only",false);SourceColor(first,dc);SourceColor(endpoint,dc);
            } else {
                auto clip=ReadEndpoint(dir/fs::u8path(entry.at("clip").get<std::string>()),entry.at("frame").get<int>());
                first=std::move(clip.first);endpoint=std::move(clip.endpoint);
                if(f==0)Require(entry.at("frame")==0,"Reference form must use frame zero");
            }
            if(f==0)reference=first;else CompareSource(reference,first);
            Transform(endpoint,entry);l.forms.push_back(std::move(endpoint));
        }
    }
    if(j.contains("state_machine")) result.stateMachine=ReadStateMachine(j.at("state_machine"));
    ValidateFormLibrary(result);return result;
}
void SaveFormProjectSettings(const std::string& path,const FormLibraryBundle& library) {
    ValidateFormLibrary(library);
    auto destination=fs::u8path(path);auto j=ReadJson(destination);
    Require(j.at("format")=="GaussianCakeFormProject" && j.at("version")==1,"Unsupported form project format");
    j["default_duration"]=library.splats.forms.empty()?library.topology.duration:library.splats.duration;
    if(library.stateMachine.enabled) j["state_machine"]=StateMachineJson(library.stateMachine);
    else j.erase("state_machine");
    WriteFileAtomic(destination,[&](std::ostream& out){out<<j.dump(2)<<'\n';});
}
FormLibraryExportReport ExportFormLibrary(const FormLibraryBundle& l,const std::string& directory) {
    ValidateFormLibrary(l);auto dir=fs::absolute(fs::u8path(directory));fs::create_directories(dir);
    // Construct the complete bundle before touching existing exports. Only the
    // four owned filenames are replaced; unrelated project files are untouched.
    static std::atomic<unsigned> serial{0};
    auto stage=dir/(".gcforms-stage-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())+"-"+std::to_string(serial++));
    Require(fs::create_directory(stage),"Cannot create form export staging directory");
    std::vector<std::string> files,backups,published;
    bool splats=!l.splats.forms.empty(),topology=!l.topology.forms.empty();
    auto names=splats?l.splats.names:l.topology.names;float duration=splats?l.splats.duration:l.topology.duration;
    Json manifest={{"format","GaussianCakeFormLibrary"},{"version",1},{"names",names},{"duration",duration},{"color_space","linear"}};
    if(l.stateMachine.enabled) manifest["state_machine"]=StateMachineJson(l.stateMachine);
    FormLibraryExportReport report;report.forms=names.size();
    auto cleanStage=[&](){std::error_code ignored;for(const auto* name:{"forms.gcforms","forms.glb","form_colors.png","library.json"})fs::remove(stage/name,ignored);fs::remove(stage,ignored);};
    try {
        if(splats){SaveSplatFormLibrary((stage/"forms.gcforms").u8string(),l.splats);manifest["splats"]="forms.gcforms";report.splats=l.splats.forms[0].size();files.push_back("forms.gcforms");}
        if(topology){TopologyGLB(stage/"forms.glb",l.topology);ColorAtlas(stage/"form_colors.png",l.topology);manifest["topology"]="forms.glb";manifest["colors"]="form_colors.png";report.vertices=l.topology.forms[0].positions.size();manifest["vertices"]=report.vertices;manifest["rows_per_form"]=(report.vertices+1023)/1024;files.push_back("forms.glb");files.push_back("form_colors.png");}
        WriteFileAtomic(stage/"library.json",[&](std::ostream& out){out<<manifest.dump(2)<<'\n';});files.push_back("library.json");
        for(const auto& name:files){auto p=dir/name;Require(!fs::is_symlink(p)&&(!fs::exists(p)||fs::is_regular_file(p)),"An export destination is not a regular file");report.bytes+=fs::file_size(stage/name);}
        // Keep originals in the private staging directory until all replacements
        // have succeeded. The manifest publishes last. Recover on ordinary I/O
        // failure; leave backups available if recovery itself encounters an error.
        for(const auto& name:files) if(fs::exists(dir/name)){fs::rename(dir/name,stage/(name+".backup"));backups.push_back(name);}
        for(const auto& name:files){fs::rename(stage/name,dir/name);published.push_back(name);}
    } catch(...) {
        auto original=std::current_exception();bool recovered=true;
        for(auto i=published.rbegin();i!=published.rend();++i){std::error_code ec;fs::remove(dir/ *i,ec);if(ec)recovered=false;}
        for(auto i=backups.rbegin();i!=backups.rend();++i){std::error_code ec;fs::rename(stage/(*i+".backup"),dir/ *i,ec);if(ec)recovered=false;}
        if(!recovered)throw std::runtime_error("Export failed and could not fully restore originals; recovery files remain in "+stage.u8string());
        cleanStage();std::rethrow_exception(original);
    }
    for(const auto& name:backups){std::error_code ignored;fs::remove(stage/(name+".backup"),ignored);}
    cleanStage();
    return report;
}
static void ValidateFormExportDestination(const std::string& path,const std::string& directory) {
    // A misselected destination must not overwrite a project or one of its inputs.
    auto project=fs::absolute(fs::u8path(path));auto spec=ReadJson(project);
    std::vector<fs::path> inputs{project};
    if(spec.contains("topology"))inputs.push_back(project.parent_path()/fs::u8path(spec["topology"].at("path").get<std::string>()));
    if(spec.contains("splats"))for(const auto& form:spec["splats"].at("forms"))for(const auto* key:{"clip","source"})if(form.contains(key))inputs.push_back(project.parent_path()/fs::u8path(form[key].get<std::string>()));
    for(const auto& input:inputs)for(const auto* name:{"forms.gcforms","forms.glb","form_colors.png","library.json"}){
        auto output=fs::weakly_canonical(fs::u8path(directory)/name);std::error_code ec;
        Require(output!=fs::weakly_canonical(input)&&!(fs::exists(output)&&fs::equivalent(output,input,ec)),"Export destination is a project input");
    }
}
FormLibraryExportReport ExportFormProject(const std::string& path,const std::string& directory) {
    ValidateFormExportDestination(path,directory);
    auto library=LoadFormProject(path);return ExportFormLibrary(library,directory);
}
FormLibraryExportReport ExportFormProject(const std::string& path,const std::string& directory,
                                         const FormLibraryBundle& library) {
    ValidateFormExportDestination(path,directory);
    return ExportFormLibrary(library,directory);
}
