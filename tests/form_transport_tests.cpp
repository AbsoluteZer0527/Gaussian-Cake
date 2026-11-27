#include "FormTransportIO.h"
#include "FormLibraryIO.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>

namespace fs=std::filesystem;
using Json=nlohmann::json;
int failures=0,checks=0;
#define CHECK(c) do{++checks;if(!(c)){++failures;std::cerr<<"FAIL "<<__LINE__<<": "<<#c<<'\n';}}while(0)
template<class F>bool Throws(F f){try{f();return false;}catch(const std::exception&){return true;}}
std::vector<unsigned char> Read(const fs::path& p){std::ifstream in(p,std::ios::binary);return {std::istreambuf_iterator<char>(in),{}};}
void Write(const fs::path& p,const std::vector<unsigned char>& bytes){std::ofstream out(p,std::ios::binary);out.write(reinterpret_cast<const char*>(bytes.data()),std::streamsize(bytes.size()));}
uint32_t U32(const std::vector<unsigned char>& b,size_t at){return uint32_t(b.at(at))|(uint32_t(b.at(at+1))<<8)|(uint32_t(b.at(at+2))<<16)|(uint32_t(b.at(at+3))<<24);}
void Put(std::vector<unsigned char>& b,size_t at,uint32_t v){for(int i=0;i<4;++i)b.at(at+i)=static_cast<unsigned char>(v>>(8*i));}
bool Same(const Splat& a,const Splat& b){
    if(a.mean!=b.mean||a.scale!=b.scale||a.rot!=b.rot||a.color!=b.color||a.opacity!=b.opacity)return false;
    for(size_t i=0;i<a.sh.size();++i)if(a.sh[i]!=b.sh[i])return false;return true;
}
SplatFormLibrary Fixture(size_t n){
    SplatFormLibrary l;l.names={"cactus","island","reef"};
    std::mt19937 rng(917);std::uniform_real_distribution<float> p(-1,1),color(0,1);
    for(int f=0;f<3;++f){std::vector<Splat> values;for(size_t i=0;i<n;++i){Splat s;s.mean={p(rng),p(rng),p(rng)};s.color={color(rng),color(rng),color(rng)};
        s.scale={.01f+.001f*float(i%3),.02f,.03f};s.rot=glm::angleAxis(.03f*float(i),glm::vec3(0,1,0));s.opacity=.5f+.4f*color(rng);
        values.push_back(s);}l.forms.push_back(values);}return l;
}
int main(){try{
#ifdef GC_FORM_TRANSPORT_TEST_DIR
    const fs::path dir = GC_FORM_TRANSPORT_TEST_DIR;
#else
    const fs::path dir = fs::temp_directory_path() / "gaussian-cake-form-transport-tests";
#endif
    fs::create_directories(dir);
    // Bounded leaves solve this small full assignment exactly. Compare against
    // every permutation, rather than assuming that a visually close pair is best.
    auto small=Fixture(7);FormTransportSettings settings;settings.colorWeight=.7f;
    auto map=PrepareFormTransport(small,0,1,settings);
    std::vector<uint32_t> ids(7);std::iota(ids.begin(),ids.end(),0u);double optimum=std::numeric_limits<double>::infinity();
    do{optimum=std::min(optimum,MeasureFormTransport(small.forms[0],small.forms[1],ids,settings.colorWeight).objective);}while(std::next_permutation(ids.begin(),ids.end()));
    CHECK(std::abs(map.after.objective-optimum)<1e-12);CHECK(map.after.objective<=map.before.objective);
    CHECK(map.permutation==PrepareFormTransport(small,0,1,settings).permutation);
    auto endpoint=ApplyFormTransport(small.forms[1],map);for(size_t i=0;i<endpoint.size();++i)CHECK(Same(endpoint[i],small.forms[1][map.permutation[i]]));
    auto fullRecords=small.forms[1];for(size_t i=0;i<fullRecords.size();++i)fullRecords[i].sh[4]=glm::vec3(float(i)*.001f);
    endpoint=ApplyFormTransport(fullRecords,map);for(size_t i=0;i<endpoint.size();++i)CHECK(Same(endpoint[i],fullRecords[map.permutation[i]]));
    auto inverse=InvertFormTransport(map);for(size_t i=0;i<map.permutation.size();++i)CHECK(inverse.permutation[map.permutation[i]]==i);
    auto reverseMetrics=MeasureFormTransport(small.forms[1],small.forms[0],inverse.permutation,settings.colorWeight);
    CHECK(std::abs(reverseMetrics.objective-map.after.objective)<1e-12);
    // Identity is optimal and retained, including a perfectly coincident scene.
    auto identical=small;identical.forms[1]=identical.forms[0];auto identity=PrepareFormTransport(identical,0,1);
    CHECK(identity.before.objective==0&&identity.after.objective==0&&identity.swaps==0);
    for(size_t i=0;i<identity.permutation.size();++i)CHECK(identity.permutation[i]==i);
    auto larger=Fixture(2048);auto original=larger.forms;auto largeMap=PrepareFormTransport(larger,0,1);
    ValidateFormTransportMap(largeMap,2048,3);CHECK(largeMap.after.objective<=largeMap.before.objective);CHECK(largeMap.after.objective<largeMap.before.objective*.5);
    CHECK(largeMap.permutation==PrepareFormTransport(larger,0,1).permutation);
    for(size_t f=0;f<original.size();++f)for(size_t i=0;i<original[f].size();++i)CHECK(Same(original[f][i],larger.forms[f][i]));
    // Degenerate KD data must terminate with valid candidates and retain ties.
    auto flat=Fixture(1024);for(auto& s:flat.forms[0]){s.mean=glm::vec3(0);s.color=glm::vec3(.1f);}for(auto& s:flat.forms[1]){s.mean=glm::vec3(1);s.color=glm::vec3(.9f);}
    auto flatMap=PrepareFormTransport(flat,0,1);ValidateFormTransportMap(flatMap,1024,3);CHECK(flatMap.after.objective==flatMap.before.objective);
    // Color is linear RGB in the endpoint library; its squared weight affects
    // the actual objective and can select a different permutation.
    auto colored=Fixture(2);colored.forms[0][0].mean=colored.forms[1][0].mean={0,0,0};colored.forms[0][1].mean=colored.forms[1][1].mean={.1f,0,0};
    colored.forms[0][0].color=colored.forms[1][1].color={1,0,0};colored.forms[0][1].color=colored.forms[1][0].color={0,1,0};
    settings.colorWeight=0;CHECK(PrepareFormTransport(colored,0,1,settings).permutation==std::vector<uint32_t>({0,1}));
    settings.colorWeight=1;CHECK(PrepareFormTransport(colored,0,1,settings).permutation==std::vector<uint32_t>({1,0}));
    CHECK(Throws([&]{PrepareFormTransport(small,0,0);}));CHECK(Throws([&]{PrepareFormTransport(small,0,9);}));
    for(int kind=0;kind<5;++kind){auto invalid=FormTransportSettings{};if(kind==0)invalid.colorWeight=-1;if(kind==1)invalid.colorWeight=std::numeric_limits<float>::quiet_NaN();if(kind==2)invalid.passes=33;if(kind==3)invalid.neighbors=0;if(kind==4)invalid.neighbors=129;CHECK(Throws([&]{PrepareFormTransport(small,0,1,invalid);}));}
    auto invalid=map;invalid.permutation[0]=invalid.permutation[1];CHECK(Throws([&]{ValidateFormTransportMap(invalid);}));
    invalid=map;invalid.permutation[0]=7;CHECK(Throws([&]{ValidateFormTransportMap(invalid);}));
    CHECK(Throws([&]{ValidateFormTransportMap(map,8,3);}));CHECK(Throws([&]{ApplyFormTransport(std::vector<Splat>(6),map);}));
    auto invalidLibrary=small;invalidLibrary.forms[0][0].mean.x=std::numeric_limits<float>::quiet_NaN();
    CHECK(Throws([&]{PrepareFormTransport(invalidLibrary,0,1);}));CHECK(Throws([&]{MeasureFormTransport(invalidLibrary.forms[0],small.forms[1],map.permutation,.35f);}));
    auto file=dir/"map.gcmap";SaveFormTransportMap(file.u8string(),map);auto bytes=Read(file);auto loaded=LoadFormTransportMap(file.u8string(),7,3);
    CHECK(loaded.from==0&&loaded.to==1&&loaded.permutation==map.permutation);CHECK(bytes.size()==32+7*4);
    CHECK(U32(bytes,8)==1&&U32(bytes,12)==32&&U32(bytes,16)==7&&U32(bytes,20)==0&&U32(bytes,24)==1&&U32(bytes,28)==1);
    for(int kind=0;kind<11;++kind){auto corrupt=bytes;if(kind==0)corrupt[0]='X';if(kind==1)Put(corrupt,8,2);if(kind==2)Put(corrupt,12,64);if(kind==3)Put(corrupt,16,8);if(kind==4)Put(corrupt,20,99);if(kind==5)Put(corrupt,24,0);if(kind==6)Put(corrupt,28,0);if(kind==7)Put(corrupt,32,7);if(kind==8)Put(corrupt,32,U32(corrupt,36));if(kind==9)corrupt.pop_back();if(kind==10)corrupt.push_back(0);Write(dir/"bad.gcmap",corrupt);CHECK(Throws([&]{LoadFormTransportMap((dir/"bad.gcmap").u8string(),7,3);}));}
    invalid=map;invalid.permutation[0]=invalid.permutation[1];CHECK(Throws([&]{SaveFormTransportMap(file.u8string(),invalid);}));CHECK(Read(file)==bytes);
    FormLibraryBundle bundle;bundle.splats=small;ExportFormLibrary(bundle,(dir/"export").u8string());auto manifest=dir/"export/library.json";
    auto unchanged=Read(dir/"export/forms.gcforms");auto maps=RefineExportedForms(manifest.u8string(),{{"cactus","island"},{"island","reef"}});
    CHECK(maps.size()==4);CHECK(Read(dir/"export/forms.gcforms")==unchanged);
    auto readManifest=[&](){std::ifstream input(manifest);return Json::parse(input);};auto json=readManifest();CHECK(json["transport_maps"].size()==4);CHECK(json["transport_profile"]["mass"]=="equal per splat");
    for(const auto& entry:json["transport_maps"]){auto saved=LoadFormTransportMap((manifest.parent_path()/entry["path"].get<std::string>()).u8string(),7,3);CHECK(small.names[saved.from]==entry["from"]&&small.names[saved.to]==entry["to"]);}
    RefineExportedForms(manifest.u8string(),{{"cactus","island"}});CHECK(readManifest()["transport_maps"].size()==4);
    auto before=Read(manifest);CHECK(Throws([&]{RefineExportedForms(manifest.u8string(),{{"cactus","missing"}});}));CHECK(Read(manifest)==before);
    std::cout<<"Form transport: "<<checks<<" checks, "<<failures<<" failures; 2048 splats "<<largeMap.milliseconds<<" ms, objective "<<largeMap.before.objective<<" -> "<<largeMap.after.objective<<'\n';
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';++failures;}return failures?1:0;}
