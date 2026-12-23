#include "GeometryTools.h"
#include "MorphDirector.h"
#include "MorphPlayback.h"
#include "FormLibrary.h"
#include "SplatGenerator.h"
#include "Project.h"
#include <iostream>
#include <cmath>
#include <filesystem>
#include <fstream>
int checks=0,failed=0;
#define CHECK(x) do {++checks;if(!(x)){++failed;std::cerr<<"FAIL line "<<__LINE__<<": "<<#x<<'\n';}}while(0)
int main(){try{
    IndexedMesh tetra{{{0,0,0},{1,0,0},{0,1,0},{0,0,1}}, {0,2,1,0,1,3,0,3,2,1,2,3}};
    auto d=GeometryTools::Distances(tetra,{0});CHECK(d[0]==0);CHECK(std::abs(d[1]-1)<1e-6);
    auto separate=tetra;for(auto p:tetra.verts)separate.verts.push_back(p+glm::vec3(.001f));for(auto i:tetra.indices)separate.indices.push_back(i+4);
    d=GeometryTools::Distances(separate,{0});CHECK(!std::isfinite(d[4]));
    MorphDirector brush;brush.Bind(separate.verts);brush.SetSurface(separate.indices);brush.surfaceAware=true;brush.Paint({0,0,0},1);
    CHECK(brush.Delay()[0]>0);CHECK(brush.Delay()[4]==0);
    auto a=tetra.verts,b=a,p=a;for(auto& v:b)v*=2;for(auto& v:p)v*=1.2f;
    CHECK(GeometryTools::MatchVolume(p,a,b,tetra.indices,.5f,1));
    CHECK(std::abs(GeometryTools::Volume(p,tetra.indices)-.75)<1e-5);
    auto saved=p;CHECK(!GeometryTools::MatchVolume(p,a,b,{0,1,2},.5f,1));CHECK(p==saved);
    auto start=a;CHECK(GeometryTools::MatchVolume(start,a,b,tetra.indices,0,1));CHECK(start==a);
    auto sig=GeometryTools::HeatSignature(tetra);auto rotated=tetra;
    for(auto& v:rotated.verts)v=glm::vec3(-v.y,v.x,v.z)*3.f+glm::vec3(2);
    auto sig2=GeometryTools::HeatSignature(rotated);for(size_t i=0;i<sig.size();++i)for(int k=0;k<8;++k)CHECK(std::abs(sig[i][k]-sig2[i][k])<1e-5);
    IndexedMesh plane{{{0,0,0},{1,0,0},{0,1,0},{1,1,0}},{0,1,2,1,3,2}};
    std::vector<glm::vec3> pins(4,glm::vec3(0));pins[0]={1,0,0};auto field=GeometryTools::TangentField(plane,pins,200);
    for(auto v:field){CHECK(std::abs(v.z)<1e-6);CHECK(std::abs(v.x-1)<1e-4);}
    MorphStyle style;style.flow=1;style.flowDirection={1,0,0};style.flowPins={{{0,0,0},{1,0,0}}};
    p=plane.verts;ApplyGeometryStyle(p,p,plane.indices,.5f,style,p);CHECK(p[3].x>1.5f);
    SplatFormLibrary l;l.names={"a","b","c"};Splat s;s.mean={0,0,0};l.forms={{s}};s.mean={3,1,0};l.forms.push_back({s});s.mean={-1,2,0};l.forms.push_back({s});
    SplatFormPlayer player;player.preserveMomentum=true;player.Bind(l);player.MorphTo(1,2);player.Seek(.37f);auto pos=player.Current()[0].mean,velocity=player.Velocity()[0];
    player.MorphTo(2,1.3f);player.Seek(0);CHECK(glm::length(player.Current()[0].mean-pos)<1e-6);CHECK(glm::length(player.Velocity()[0]-velocity)<1e-6);
    player.Update(.0001f);CHECK(glm::length((player.Current()[0].mean-pos)/.0001f-velocity)<.01f);
    player.Seek(.2f);velocity=player.Velocity()[0];player.MorphTo(1,.4f);player.Seek(0);CHECK(glm::length(player.Velocity()[0]-velocity)<1e-5);player.Seek(1);CHECK(player.Current()[0].mean==l.forms[1][0].mean);CHECK(glm::length(player.Velocity()[0])<1e-6);
    MeshData mesh;mesh.tris=MeshTopology::ToTriangles(tetra);auto splats=SplatGenerator::FromMesh(mesh,1000,1,42,2);auto again=SplatGenerator::FromMesh(mesh,1000,1,42,2);
    CHECK(splats.size()==1000);for(size_t i=0;i<splats.size();++i){CHECK(splats[i].mean==again[i].mean);CHECK(splats[i].scale.x>0&&std::isfinite(splats[i].scale.x));}
    std::ofstream("geometry_a.obj")<<"v 0 0 0\n";std::ofstream("geometry_b.obj")<<"v 1 0 0\n";
    MorphProject project;project.assets={{"a",std::filesystem::absolute("geometry_a.obj").string()},{"b",std::filesystem::absolute("geometry_b.obj").string()}};project.keys={"a","b"};project.segments.resize(1);project.segments[0].spec.style=style;project.segments[0].spec.style.surfaceAware=true;project.splats.curvatureSampling=2;project.bake.spectralWeight=.5;
    std::string error;CHECK(SaveProject("geometry_test.gcproject",project,error));MorphProject restored;CHECK(LoadProject("geometry_test.gcproject",restored,error));if(restored.segments.empty())throw std::runtime_error(error);CHECK(restored.segments[0].spec.style.flowPins==style.flowPins);CHECK(restored.segments[0].spec.style.surfaceAware);CHECK(restored.splats.curvatureSampling==2);CHECK(restored.bake.spectralWeight==.5);
    std::filesystem::remove("geometry_test.gcproject");std::filesystem::remove("geometry_a.obj");std::filesystem::remove("geometry_b.obj");
}catch(const std::exception& e){++failed;std::cerr<<e.what()<<'\n';}
std::cout<<"Geometry: "<<checks<<" checks, "<<failed<<" failures\n";return failed?1:0;}
