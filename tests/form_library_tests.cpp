#include "FormLibraryIO.h"
#include "SplatExporter.h"
#include "GltfLoader.h"
#include "ModelFile.h"
#include "PlyMeshLoader.h"
#include "PlyLoader.h"
#include <nlohmann/json.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <cstring>

namespace fs=std::filesystem;
using Json=nlohmann::json;
int failures=0,checks=0;
#define CHECK(c) do{++checks;if(!(c)){++failures;std::cerr<<"FAIL "<<__LINE__<<": "<<#c<<'\n';}}while(0)
template<class F>bool Throws(F f){try{f();return false;}catch(const std::exception&){return true;}}
std::vector<unsigned char> Read(const fs::path& p){std::ifstream in(p,std::ios::binary);return {std::istreambuf_iterator<char>(in),{}};}
void Write(const fs::path& p,const std::vector<unsigned char>& bytes){std::ofstream out(p,std::ios::binary);out.write(reinterpret_cast<const char*>(bytes.data()),bytes.size());}
void WriteJson(const fs::path& p,const Json& j){std::ofstream out(p);out<<j.dump();}
uint32_t U32(const std::vector<unsigned char>& b,size_t at){return uint32_t(b.at(at))|(uint32_t(b.at(at+1))<<8)|(uint32_t(b.at(at+2))<<16)|(uint32_t(b.at(at+3))<<24);}
void Put(std::vector<unsigned char>& b,size_t at,uint32_t v){for(int i=0;i<4;++i)b.at(at+i)=static_cast<unsigned char>(v>>(8*i));}
bool Near(glm::vec3 a,glm::vec3 b,float epsilon=1e-5f){return glm::length(a-b)<epsilon;}
bool Same(const Splat& a,const Splat& b){return Near(a.mean,b.mean)&&Near(a.scale,b.scale)&&Near(a.color,b.color)&&std::abs(a.opacity-b.opacity)<1e-6f&&std::abs(glm::dot(a.rot,b.rot))>.99999f;}
Json Records(const std::vector<Splat>& splats){
    Json rows=Json::array();for(const auto& s:splats){auto log=glm::log(s.scale);rows.push_back({s.mean.x,s.mean.y,s.mean.z,s.rot.x,s.rot.y,s.rot.z,s.rot.w,log.x,log.y,log.z,s.color.r,s.color.g,s.color.b,s.opacity});}return rows;
}
FormLibraryBundle Fixture(){
    FormLibraryBundle l;l.splats.names=l.topology.names={"slime","apple","mushroom","stone","crate"};l.topology.indices={0,1,2};
    for(int f=0;f<5;++f){
        std::vector<Splat> splats;TopologyForm t;
        for(int i=0;i<3;++i){Splat s;s.mean={float(i),float(f),float(i*f)*.1f};s.scale=glm::vec3(.01f*(f+1));s.color={.1f*float(f),.2f,.4f};s.rot=glm::angleAxis(.25f*f,glm::vec3(0,1,0));s.opacity=1-.1f*f;splats.push_back(s);t.positions.push_back(s.mean);t.normals.push_back({0,1,0});t.colors.push_back(s.color);}
        l.splats.forms.push_back(splats);l.topology.forms.push_back(t);
    }return l;
}
int main(){try{
    auto dir=fs::absolute("form_library_test_data");fs::create_directories(dir);
    auto l=Fixture();ValidateFormLibrary(l);
    // Every directed pair reaches its own endpoint; no hidden route through slime.
    for(size_t a=0;a<5;++a)for(size_t b=0;b<5;++b)if(a!=b){
        SplatFormPlayer s;s.Bind(l.splats,a);s.MorphTo(b);s.Update(.75f);CHECK(s.Active()&&std::abs(s.Progress()-.5f)<1e-6f);
        for(size_t i=0;i<3;++i)CHECK(Near(s.Current()[i].mean,glm::mix(l.splats.forms[a][i].mean,l.splats.forms[b][i].mean,.5f)));
        s.Update(.75f);CHECK(!s.Active());for(size_t i=0;i<3;++i)CHECK(Same(s.Current()[i],l.splats.forms[b][i]));
        TopologyFormPlayer t;t.Bind(l.topology,a);t.MorphTo(b);t.Update(.75f);auto halfway=t.Current();CHECK(Near(halfway.positions[1],glm::mix(l.topology.forms[a].positions[1],l.topology.forms[b].positions[1],.5f)));
        t.Update(.75f);CHECK(Near(t.Current().positions[1],l.topology.forms[b].positions[1]));
    }
    SplatFormPlayer s;s.Bind(l.splats);s.MorphTo(1);s.Update(.37f);auto interrupted=s.Current();s.MorphTo(2,2);for(size_t i=0;i<3;++i)CHECK(Same(s.Current()[i],interrupted[i]));s.Seek(0);for(size_t i=0;i<3;++i)CHECK(Same(s.Current()[i],interrupted[i]));s.Update(2);CHECK(Same(s.Current()[0],l.splats.forms[2][0]));
    TopologyFormPlayer t;t.Bind(l.topology);t.MorphTo(1);t.Update(.37f);auto before=t.Current();t.MorphTo(2);t.Seek(0);CHECK(Near(t.Current().positions[1],before.positions[1]));CHECK(Near(t.Current().colors[1],before.colors[1]));
    auto qa=l.splats.forms[0][0],qb=qa;qb.rot=-qa.rot;CHECK(std::abs(glm::dot(InterpolateFormSplat(qa,qb,.5f).rot,qa.rot))>.99999f);
    CHECK(Throws([&]{s.MorphTo(9);}));CHECK(Throws([&]{s.MorphTo(1,0);}));CHECK(Throws([&]{s.Update(-1);}));CHECK(Throws([&]{t.Seek(std::numeric_limits<float>::quiet_NaN());}));
    auto bad=l;bad.splats.names[1]=bad.splats.names[0];CHECK(Throws([&]{ValidateFormLibrary(bad);}));bad=l;bad.splats.forms[1].pop_back();CHECK(Throws([&]{ValidateFormLibrary(bad);}));bad=l;bad.topology.indices[0]=99;CHECK(Throws([&]{ValidateFormLibrary(bad);}));bad=l;bad.splats.forms[0][0].scale.x=0;CHECK(Throws([&]{ValidateFormLibrary(bad);}));
    bad=l;bad.topology.forms[0].normals[0]=glm::vec3(0,2,0);CHECK(Throws([&]{ValidateFormLibrary(bad);}));
    auto report=ExportFormLibrary(l,(dir/"export").u8string());CHECK(report.forms==5&&report.splats==3&&report.vertices==3);
    auto file=dir/"export/forms.gcforms";auto bytes=Read(file);CHECK(U32(bytes,8)==1&&U32(bytes,16)==3&&U32(bytes,20)==5&&U32(bytes,32)==56);CHECK(bytes.size()==64+U32(bytes,24)+5*3*56);
    // A later destination failure cannot replace an earlier existing bundle file.
    auto blocked=dir/"blocked";fs::create_directories(blocked/"form_colors.png");
    Write(blocked/"forms.gcforms",bytes);Write(blocked/"notes.txt",{1,2,3});
    CHECK(Throws([&]{ExportFormLibrary(l,blocked.u8string());}));CHECK(Read(blocked/"forms.gcforms")==bytes);CHECK(Read(blocked/"notes.txt")==std::vector<unsigned char>({1,2,3}));
    for(const auto& entry:fs::directory_iterator(blocked))CHECK(entry.path().filename().u8string().find(".gcforms-stage-")!=0);
    auto loaded=LoadSplatFormLibrary(file.u8string());CHECK(loaded.names==l.splats.names);for(size_t f=0;f<5;++f)for(size_t i=0;i<3;++i)CHECK(Same(loaded.forms[f][i],l.splats.forms[f][i]));
    // Shared golden output exercises engine decoder interpolation against C++.
    Json golden={{"format","GaussianCakeFormGolden"},{"version",1},{"cases",Json::array()}};
    for(size_t a=0;a<5;++a)for(size_t b=0;b<5;++b)if(a!=b){
        SplatFormPlayer p;p.Bind(loaded,a);p.MorphTo(b);p.Seek(.37f);
        golden["cases"].push_back({{"initial",a},{"steps",Json::array({{{"target",b},{"progress",.37}}})},{"records",Records(p.Current())}});
    }
    SplatFormPlayer interruptedPlayer;interruptedPlayer.Bind(loaded);interruptedPlayer.MorphTo(1);interruptedPlayer.Seek(.37f);interruptedPlayer.MorphTo(2);interruptedPlayer.Seek(.61f);
    golden["cases"].push_back({{"initial",0},{"steps",Json::array({{{"target",1},{"progress",.37}},{{"target",2},{"progress",.61}}})},{"records",Records(interruptedPlayer.Current())}});
    WriteJson(dir/"export/golden.json",golden);
    for(int kind=0;kind<7;++kind){auto corrupt=bytes;if(kind==0)Put(corrupt,8,2);if(kind==1)corrupt.pop_back();if(kind==2)corrupt.push_back(0);if(kind==3)Put(corrupt,16,0xffffffff);if(kind==4)Put(corrupt,24,0xfffffffc);if(kind==5)Put(corrupt,64+U32(corrupt,24),0x7fc00000);if(kind==6)Put(corrupt,52,0);Write(dir/"bad.gcforms",corrupt);CHECK(Throws([&]{LoadSplatFormLibrary((dir/"bad.gcforms").u8string());}));}
    bad=l;bad.splats.forms[0][0].opacity=2;CHECK(Throws([&]{SaveSplatFormLibrary(file.u8string(),bad.splats);}));CHECK(Read(file)==bytes);
    auto glb=Read(dir/"export/forms.glb");auto json=Json::parse(glb.begin()+20,glb.begin()+20+U32(glb,12));CHECK(json["meshes"][0]["primitives"][0]["targets"].size()==4);CHECK(json["meshes"][0]["extras"]["targetNames"][0]=="apple");CHECK(!json.contains("animations"));
    // Native loaders receive UTF-8 from editor file pickers, including Windows
    // paths and glTF external buffer/texture names outside the active code page.
    auto unicode=dir/fs::u8path(u8"models_模型 ü ; $ &");fs::create_directories(unicode);
    auto unicodeGlb=unicode/fs::u8path(u8"形态.glb");Write(unicodeGlb,glb);
    MeshData mesh;CHECK(GltfLoader::Load(unicodeGlb.u8string(),mesh));CHECK(mesh.tris.size()==1);
    auto bufferName=fs::u8path(u8"几何.bin");auto imageName=fs::u8path(u8"颜色.png");
    const auto binaryStart=20+U32(glb,12)+8;
    Write(unicode/bufferName,{glb.begin()+binaryStart,glb.end()});
    Write(unicode/imageName,Read(dir/"export/form_colors.png"));
    // Files picked outside meshes/ can have mixed-case suffixes and relative materials.
    const auto obj = unicode/fs::u8path(u8"test 模型.OBJ");
    {std::ofstream out(obj);out<<u8"mtllib 材质.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl color\nf 1 2 3\n";}
    {std::ofstream out(unicode/fs::u8path(u8"材质.mtl"));out<<u8"newmtl color\nmap_Kd 颜色.png\n";}
    CHECK(ModelFile::IsSupported(obj.u8string()));
    CHECK(!ModelFile::IsSupported(obj.u8string()+".txt"));
    CHECK(ModelFile::LoadNormalized(obj.u8string(),mesh));
    CHECK(mesh.tris.size()==1&&mesh.materials.size()==1&&mesh.materials[0].texture);
    const auto mixedGlb=unicode/"model.GlB";
    Write(mixedGlb,glb);
    CHECK(ModelFile::LoadNormalized(mixedGlb.u8string(),mesh));
    CHECK(mesh.tris.size()==1);
    auto external=json;external["buffers"][0]["uri"]=bufferName.u8string();
    external["images"]=Json::array({{{"uri",imageName.u8string()}}});
    external["textures"]=Json::array({{{"source",0}}});
    external["materials"]=Json::array({{{"pbrMetallicRoughness",{{"baseColorTexture",{{"index",0}}}}}}});
    external["meshes"][0]["primitives"][0]["material"]=0;
    auto unicodeGltf=unicode/fs::u8path(u8"附加.gltf");WriteJson(unicodeGltf,external);
    CHECK(GltfLoader::Load(unicodeGltf.u8string(),mesh));CHECK(!mesh.materials.empty()&&mesh.materials[0].texture!=nullptr);
    auto unicodeMesh=unicode/fs::u8path(u8"网格.ply");
    {std::ofstream out(unicodeMesh);out<<"ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n";}
    CHECK(PlyMeshLoader::IsMesh(unicodeMesh.u8string()));CHECK(PlyMeshLoader::Load(unicodeMesh.u8string(),mesh));CHECK(mesh.tris.size()==1);
    auto unicodeCapture=unicode/fs::u8path(u8"点云.ply");
    {std::ofstream out(unicodeCapture,std::ios::binary);out<<"ply\nformat binary_little_endian 1.0\nelement vertex 3\n";
     for(auto name:{"x","y","z","f_dc_0","f_dc_1","f_dc_2","opacity","scale_0","scale_1","scale_2","rot_0","rot_1","rot_2","rot_3"})out<<"property float "<<name<<'\n';
     out<<"end_header\n";for(int i=0;i<3;++i){float row[]={float(i),0,0,0,0,0,2,-4,-4,-4,1,0,0,0};out.write(reinterpret_cast<const char*>(row),sizeof(row));}}
    std::vector<Splat> unicodeSplats;CHECK(PlyLoader::CountSplats(unicodeCapture.u8string())==3);CHECK(PlyLoader::Load(unicodeCapture.u8string(),unicodeSplats));CHECK(unicodeSplats.size()==3);
    // Actual migration from sampled clips: verify shared IDs and restore coordinates.
    SplatBakeResult bake;bake.ok=true;bake.start=l.splats.forms[0];bake.end=l.splats.forms[1];MorphSegmentSpec segment;segment.duration=.75f;segment.style.wave=segment.style.cohesion=segment.style.midGrow=0;
    ExportSplatAnimation((dir/"a.gcsplat").u8string(),bake,segment,{},4,1,false,true);
    Json project={{"format","GaussianCakeFormProject"},{"version",1},{"default_duration",1.5},{"splats",{{"reference","slime"},{"forms",Json::array({{{"name","slime"},{"clip","a.gcsplat"},{"frame",0},{"scale",2},{"center",{1,2,3}}},{{"name","apple"},{"clip","a.gcsplat"},{"frame",3},{"scale",3},{"center",{4,5,6}}}})}}}};
    WriteJson(dir/"migration.gcformproject",project);auto migrated=LoadFormProject((dir/"migration.gcformproject").u8string());CHECK(Near(migrated.splats.forms[0][0].mean,bake.start[0].mean*2.f+glm::vec3(1,2,3)));CHECK(Near(migrated.splats.forms[1][1].mean,bake.end[1].mean*3.f+glm::vec3(4,5,6)));CHECK(Near(migrated.splats.forms[1][1].scale,bake.end[1].scale*3.f));
    std::swap(bake.start[0],bake.start[1]);ExportSplatAnimation((dir/"b.gcsplat").u8string(),bake,segment,{},4,1,false,true);project["splats"]["forms"][1]["clip"]="b.gcsplat";WriteJson(dir/"migration.gcformproject",project);CHECK(Throws([&]{LoadFormProject((dir/"migration.gcformproject").u8string());}));
    // New sources can be prepared once each against the same reference.
    for(int f=0;f<2;++f){std::ofstream o(dir/(f?"b.obj":"a.obj"));float h=f?.5f:1.f;o<<"v 1 1 "<<h<<"\nv -1 -1 "<<h<<"\nv -1 1 "<<-h<<"\nv 1 -1 "<<-h<<"\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n";}
    project["splats"]={{"reference","slime"},{"count",32},{"samples",64},{"mixtures",2},{"forms",Json::array({{{"name","slime"},{"source","a.obj"}},{{"name","apple"},{"source","b.obj"}}})}};
    WriteJson(dir/"sources.gcformproject",project);auto prepared=LoadFormProject((dir/"sources.gcformproject").u8string());CHECK(prepared.splats.forms.size()==2&&prepared.splats.forms[0].size()==32);ValidateFormLibrary(prepared);
    // A graph changes routing and timing without introducing pair geometry.
    auto graphLibrary=l;
    auto& graph=graphLibrary.stateMachine;graph.enabled=true;graph.allowAny=false;graph.initial="apple";
    graph.transitions={{"apple","mushroom",.8f},{"mushroom","slime",1.2f}};
    ValidateFormLibrary(graphLibrary);
    CHECK(FormTransitionDuration(graph,"apple","mushroom",3)==.8f);
    CHECK(FormTransitionDuration(graph,"mushroom","apple",3)<0);
    CHECK(FormTransitionDuration(graph,"apple","apple",3)==3);
    auto invalidGraph=graph;invalidGraph.transitions.push_back(graph.transitions[0]);
    CHECK(Throws([&]{ValidateFormStateMachine(invalidGraph,l.splats.names);}));
    invalidGraph=graph;invalidGraph.initial="missing";
    CHECK(Throws([&]{ValidateFormStateMachine(invalidGraph,l.splats.names);}));
    invalidGraph=graph;invalidGraph.transitions[0].duration=std::numeric_limits<float>::quiet_NaN();
    CHECK(Throws([&]{ValidateFormStateMachine(invalidGraph,l.splats.names);}));
    ExportFormLibrary(graphLibrary,(dir/"graph-export").u8string());
    CHECK(Read(dir/"graph-export/forms.glb")==Read(dir/"export/forms.glb"));
    CHECK(Read(dir/"graph-export/forms.gcforms")==Read(dir/"export/forms.gcforms"));
    auto manifest=Json::parse(Read(dir/"graph-export/library.json"));
    CHECK(manifest["state_machine"]["initial"]=="apple");
    CHECK(manifest["state_machine"]["transitions"].size()==2);
    prepared.stateMachine.enabled=true;prepared.stateMachine.allowAny=false;prepared.stateMachine.initial="apple";
    prepared.stateMachine.transitions={{"apple","slime",.4f}};
    prepared.stateMachine.positions={{10,20},{220,30}};
    auto originalProject=Json::parse(Read(dir/"sources.gcformproject"));
    SaveFormProjectSettings((dir/"sources.gcformproject").u8string(),prepared);
    auto savedProject=Json::parse(Read(dir/"sources.gcformproject"));
    CHECK(savedProject["splats"]==originalProject["splats"]);
    auto restored=LoadFormProject((dir/"sources.gcformproject").u8string());
    CHECK(restored.stateMachine.initial=="apple" && !restored.stateMachine.allowAny);
    CHECK(restored.stateMachine.positions[1]==glm::vec2(220,30));
    CHECK(FormTransitionDuration(restored.stateMachine,"apple","slime",2)==.4f);
    auto savedBytes=Read(dir/"sources.gcformproject");prepared.stateMachine.initial="missing";
    CHECK(Throws([&]{SaveFormProjectSettings((dir/"sources.gcformproject").u8string(),prepared);}));
    CHECK(Read(dir/"sources.gcformproject")==savedBytes);
    // The editor exports an edited snapshot, but must protect the same inputs
    // as the CLI. A topology source may itself be named library.json.
    auto protectedDir=dir/"protected-source";fs::create_directories(protectedDir);
    Json topology={{"format","GaussianCakeSharedTopology"},{"version",1},
        {"names",{"a","b"}},{"indices",{0,1,2}},{"forms",Json::array()}};
    for(const auto* name:{"a","b"}) topology["forms"].push_back({{"name",name},
        {"positions",{{0,0,0},{1,0,0},{0,1,0}}},
        {"normals",{{0,0,1},{0,0,1},{0,0,1}}},
        {"colors",{{1,0,0},{1,0,0},{1,0,0}}}});
    WriteJson(protectedDir/"library.json",topology);
    auto protectedProject=(protectedDir/"test.gcformproject").u8string();
    WriteJson(fs::u8path(protectedProject),{{"format","GaussianCakeFormProject"},{"version",1},
        {"topology",{{"path","library.json"}}}});
    auto snapshot=LoadFormProject(protectedProject);
    const auto sourceBytes=Read(protectedDir/"library.json");
    const auto projectBytes=Read(fs::u8path(protectedProject));
    CHECK(Throws([&]{ExportFormProject(protectedProject,protectedDir.u8string());}));
    CHECK(Throws([&]{ExportFormProject(protectedProject,protectedDir.u8string(),snapshot);}));
    CHECK(Read(protectedDir/"library.json")==sourceBytes);
    CHECK(Read(fs::u8path(protectedProject))==projectBytes);
    CHECK(LoadFormProject(protectedProject).topology.names==snapshot.topology.names);
    CHECK(!fs::exists(protectedDir/"forms.glb"));
    // The protected export must use unsaved UI edits, not reload the old settings.
    snapshot.topology.duration=2.5f;
    snapshot.stateMachine.enabled=true;snapshot.stateMachine.allowAny=false;
    snapshot.stateMachine.initial="b";snapshot.stateMachine.transitions={{"b","a",.8f}};
    auto snapshotDir=protectedDir/"export";
    ExportFormProject(protectedProject,snapshotDir.u8string(),snapshot);
    auto snapshotManifest=Json::parse(Read(snapshotDir/"library.json"));
    CHECK(snapshotManifest["duration"]==2.5f);
    CHECK(snapshotManifest["state_machine"]["initial"]=="b");
    CHECK(snapshotManifest["state_machine"]["transitions"].size()==1);
    CHECK(Read(protectedDir/"library.json")==sourceBytes);
    CHECK(Read(fs::u8path(protectedProject))==projectBytes);
    std::cout<<"Form library: "<<checks<<" checks, "<<failures<<" failures\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';++failures;}return failures?1:0;}
