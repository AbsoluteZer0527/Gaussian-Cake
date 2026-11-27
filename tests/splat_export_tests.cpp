#include "SplatExporter.h"
#include "SplatPlayback.h"
#include <nlohmann/json.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <cstring>
#include <cmath>

namespace fs=std::filesystem;
static int failures=0;
#define CHECK(c) do { if(!(c)){std::cerr<<"FAIL "<<__LINE__<<": "<<#c<<'\n';++failures;} }while(0)
template<class F> bool Throws(F f) { try {f();return false;} catch(const std::exception&) {return true;} }
static std::vector<unsigned char> Read(const fs::path& p) {
    std::ifstream f(p,std::ios::binary);return {std::istreambuf_iterator<char>(f),{}};
}
static uint32_t U32(const std::vector<unsigned char>& b,size_t i) {
    return uint32_t(b.at(i))|(uint32_t(b.at(i+1))<<8)|(uint32_t(b.at(i+2))<<16)|(uint32_t(b.at(i+3))<<24);
}
static float F32(const std::vector<unsigned char>& b,size_t i) { auto v=U32(b,i);float f;std::memcpy(&f,&v,4);return f; }
int main() {
    try {
        auto dir=fs::absolute("splat_test_data");fs::create_directories(dir);
        for(int k=0;k<2;++k) {
            std::ofstream f(dir/(k?"b.obj":"a.obj"));float h=k?0.5f:1.0f;
            f<<"v 1 1 "<<h<<"\nv -1 -1 "<<h<<"\nv -1 1 "<<-h<<"\nv 1 -1 "<<-h
             <<"\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n";
        }
        MorphProject p;p.mode=MorphProject::Mode::Splats;
        p.assets={{"a",(dir/"a.obj").u8string()},{"b",(dir/"b.obj").u8string()}};
        p.keys={"a","b"};p.segments.resize(1);p.segments[0].spec.duration=0.23f;
        p.segments[0].spec.style=BuiltinStyles()[FindStyle("ripple")];
        p.segments[0].paint={{{1,1,1}},{0.5f}};p.hasOrigin=true;p.origin={0.1f,0.2f,0.3f};
        p.splats.splatCount=48;p.splats.sampleCount=128;p.splats.mixtureK=2;
        p.splats.ply.up=PlyLoadOptions::Up::AsIs;p.splats.colorMatch=0.7f;p.splatAreaPreserve=false;p.splatShDegree=1;
        std::string error;CHECK(SaveProject((dir/"scene.gcproject").u8string(),p,error));
        MorphProject loaded;CHECK(LoadProject((dir/"scene.gcproject").u8string(),loaded,error));
        CHECK(loaded.mode==p.mode&&loaded.splats.splatCount==48&&loaded.splats.mixtureK==2);
        CHECK(loaded.splats.colorMatch==0.7f&&!loaded.splatAreaPreserve&&loaded.hasOrigin);
        CHECK(loaded.splatShDegree==1);
        CHECK(loaded.segments[0].paint.values==p.segments[0].paint.values);
        // Legacy files still load as topology, without a new splats object.
        nlohmann::json j;{std::ifstream f(dir/"scene.gcproject");f>>j;}
        j["version"]=1;j.erase("splats");j.erase("mode");
        {std::ofstream f(dir/"legacy.gcproject");f<<j;}
        CHECK(LoadProject((dir/"legacy.gcproject").u8string(),loaded,error)&&loaded.mode==MorphProject::Mode::Topology);
        auto invalid=p;invalid.splats.splatCount=0;CHECK(!ValidateProject(invalid,error));
        auto settings=ProjectSplatSettings(p,0);int calls=0;
        auto baked=RunSplatBake(settings,[&](int,int,int){++calls;});
        CHECK(baked.ok&&baked.start.size()==48&&baked.end.size()==48&&calls>0);
        if(!baked.ok)throw std::runtime_error(baked.status);
        auto repeat=RunSplatBake(settings);
        for(size_t i=0;i<baked.start.size();++i) CHECK(repeat.start[i].mean==baked.start[i].mean&&repeat.end[i].mean==baked.end[i].mean);
        settings.splatCount=0;CHECK(!RunSplatBake(settings).ok);

        auto path=(dir/"clip.gcsplat").u8string();
        auto report=ExportProjectSplats(p,0,path);
        auto bytes=Read(path);
        CHECK(bytes.size()==report.bytes&&std::memcmp(bytes.data(),"GCSPLAT\0",8)==0);
        CHECK(U32(bytes,8)==1&&U32(bytes,12)==64&&U32(bytes,16)==48&&U32(bytes,20)==8&&U32(bytes,28)==1);
        CHECK(F32(bytes,64)==0&&F32(bytes,64+4*(report.frames-1))==p.segments[0].spec.duration);
        auto director=ProjectDirector(p,0);std::vector<glm::vec3> points;
        for(const auto& s:baked.start)points.push_back(s.mean);
        director.Bind(points,baked.waveCell,0);director.UpdateDelay(p.segments[0].spec.style.origin);
        std::vector<Splat> expected;
        for(uint32_t f=0;f<report.frames;++f) {
            float t=F32(bytes,64+4*f)/p.segments[0].spec.duration;
            EvaluateSplatMorph(baked,p.segments[0].spec.style,director.Delay(),false,t,expected);
            for(size_t i=0;i<expected.size();++i) {
                size_t o=64+4*report.frames+(f*report.splats+i)*56;
                glm::vec3 position(F32(bytes,o),F32(bytes,o+4),F32(bytes,o+8));
                CHECK(glm::length(position-expected[i].mean)<2e-6f);
                for(int axis=0;axis<3;++axis) {
                    CHECK(std::abs(std::exp(F32(bytes,o+28+4*axis))-expected[i].scale[axis])<2e-6f);
                    CHECK(position[axis]>=F32(bytes,40+4*axis)&&position[axis]<=F32(bytes,52+4*axis));
                }
                glm::quat q(F32(bytes,o+24),F32(bytes,o+12),F32(bytes,o+16),F32(bytes,o+20));
                CHECK(std::abs(glm::dot(q,expected[i].rot))>0.99999f);
            }
        }
        // Exported animation matches endpoints; no full-resolution rest-set switch.
        EvaluateSplatMorph(baked,p.segments[0].spec.style,director.Delay(),true,1,expected);
        for(size_t i=0;i<expected.size();++i)CHECK(glm::length(expected[i].mean-baked.end[i].mean)<1e-6f);
        CHECK(Throws([&]{ExportSplatAnimation(path,baked,p.segments[0].spec,{},30,1,true,false,1);}));
        CHECK(Read(path)==bytes); // failed export preserves existing file
        auto nan=baked;nan.start[0].mean.x=std::numeric_limits<float>::quiet_NaN();
        CHECK(Throws([&]{ExportSplatAnimation(path,nan,p.segments[0].spec,{},30,1);}));
        CHECK(Read(path)==bytes);
        auto sh=baked;sh.start[0].sh[0]=glm::vec3(0.1f);
        CHECK(Throws([&]{ExportSplatAnimation(path,sh,p.segments[0].spec,{},30,1);}));
        auto dc=ExportSplatAnimation(path,sh,p.segments[0].spec,{},30,1,true,true);
        CHECK(!dc.warnings.empty());
        CHECK(Throws([&]{ExportProjectSplats(p,5,path);}));
        // Float32 frame boundaries must not duplicate the exact final sample.
        // Adjacent representable durations still keep a genuinely short interval.
        auto decimalSegment=p.segments[0].spec;
        auto decimalPath=(dir/"decimal.gcsplat").u8string();
        for(int fps:{30,60,120}) for(float duration:{.01f,.1f,.2f,.3f,.23f,1.f,
                std::nextafter(.1f,0.f),std::nextafter(.1f,1.f)}) {
            decimalSegment.duration=duration;
            auto sampled=ExportSplatAnimation(decimalPath,baked,decimalSegment,{},fps,1,false);
            auto data=Read(decimalPath);
            CHECK(data.size()==sampled.bytes&&U32(data,20)==sampled.frames);
            CHECK(F32(data,64)==0&&F32(data,64+4*(sampled.frames-1))==duration);
            for(uint32_t f=1;f<sampled.frames;++f)
                CHECK(F32(data,64+4*f)>F32(data,64+4*(f-1)));
            if(duration==.1f) CHECK(sampled.frames==uint32_t(fps/10+1));
            if(duration==std::nextafter(.1f,1.f)) CHECK(sampled.frames==uint32_t(fps/10+2));
            size_t last=64+4*sampled.frames+56ull*sampled.splats*(sampled.frames-1);
            for(size_t i=0;i<baked.end.size();++i) {
                size_t at=last+56*i;
                CHECK(glm::length(glm::vec3(F32(data,at),F32(data,at+4),F32(data,at+8))-baked.end[i].mean)<1e-6f);
            }
        }
        std::cout<<"Splat export checks: "<<failures<<" failures\n";
    } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';++failures;}
    return failures?1:0;
}
