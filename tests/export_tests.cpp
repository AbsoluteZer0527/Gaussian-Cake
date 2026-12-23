#include "Project.h"
#include "GlbExporter.h"
#include "cgltf.h"
#include <nlohmann/json.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <cmath>
#include <cstring>

namespace fs=std::filesystem;
static int failures=0;
#define CHECK(c) do { if(!(c)){std::cerr<<"FAIL line "<<__LINE__<<": "<<#c<<'\n';++failures;} }while(0)
template<class F> static bool Throws(F f){try{f();return false;}catch(const std::exception&){return true;}}
static void Tetra(const fs::path& path,float stretch=1,float height=1) {
    std::ofstream f(path);
    f<<"v 1 "<<height<<" "<<stretch<<"\nv -1 "<<-height<<" "<<stretch
     <<"\nv -1 "<<height<<" "<<-stretch<<"\nv 1 "<<-height<<" "<<-stretch
     <<"\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n";
}

static void TestPlantedBase(const fs::path& dir) {
    Tetra(dir/"tall.obj",1,0.9f);
    Tetra(dir/"short.obj",1,0.3f);
    Tetra(dir/"medium.obj",1,0.6f);
    MorphProject p;
    p.assets={{"a",(dir/"tall.obj").u8string()},{"b",(dir/"short.obj").u8string()},
              {"c",(dir/"medium.obj").u8string()}};
    p.keys={"a","b","c"}; p.segments.resize(2);
    CHECK(p.bake.matchOrder);
    p.bake.groundBase=true; p.bake.sampleCount=128;
    auto path=dir/"press.gcproject";
    std::string error;
    CHECK(SaveProject(path.u8string(),p,error));
    MorphProject loaded;
    CHECK(LoadProject(path.u8string(),loaded,error));
    CHECK(loaded.bake.matchOrder && loaded.bake.groundBase);
    auto settings=ProjectBakeSettings(loaded,0);
    bool aligned=false;
    auto recordAlignment=[&](int stage,int,int){if (stage==1) aligned=true;};
    auto first=RunTrueMorphBake(settings,recordAlignment);
    auto next=RunTrueMorphBake(ProjectBakeSettings(loaded,1));
    CHECK(first.ok && first.matchedByOrder && first.floorY && !aligned);
    CHECK(first.map.A.isIdentity() && first.map.muA.isZero() && first.map.muB.isZero());
    CHECK(next.ok && next.matchedByOrder && next.floorY==first.floorY);
    CHECK(first.sharedStart==first.a.verts && first.sharedEnd==first.b.verts);
    CHECK(first.sharedEnd==next.sharedStart);
    CHECK(std::abs(first.groundShift.y+0.6f)<1e-6f && next.groundShift.x==first.groundShift.y);
    CHECK(std::abs(first.sharedEnd.at(0).y+0.3f)<1e-6f);
    for (bool rigid : {false,true}) {
        MorphSampleOptions o; o.rigid=rigid; o.positionTolerance=0; o.fps=20;
        MorphSegmentSpec s; s.duration=0.5f; s.style.sag=0.15f;
        s.style.origin=OriginMode::Top; s.style.wave=0.2f;
        auto motion=SampleSharedMorph(first,s,{},o);
        for (const auto& frame:motion.frames) {
            float base=1;
            for (auto v:frame.positions) base=std::min(base,v.y);
            CHECK(std::abs(base+0.9f)<1e-6f);
        }
    }
    // Missing settings inherit automatic matching. An explicit opt-out survives reload.
    nlohmann::json legacy;
    {std::ifstream f(path); f>>legacy;}
    legacy["bake"].erase("ground_base"); legacy["bake"].erase("match_order");
    {std::ofstream f(path); f<<legacy;}
    CHECK(LoadProject(path.u8string(),loaded,error));
    CHECK(!loaded.bake.groundBase && loaded.bake.matchOrder);
    settings=ProjectBakeSettings(loaded,0);
    auto centered=RunTrueMorphBake(settings);
    CHECK(centered.matchedByOrder && !centered.floorY && std::abs(centered.sharedEnd.at(0).y-0.3f)<1e-6f);
    loaded.bake.matchOrder=false;
    CHECK(SaveProject(path.u8string(),loaded,error));
    CHECK(LoadProject(path.u8string(),loaded,error) && !loaded.bake.matchOrder);
    auto forced=RunTrueMorphBake(ProjectBakeSettings(loaded,0),recordAlignment);
    CHECK(forced.ok && forced.shared && !forced.matchedByOrder && aligned);
    auto spectral=settings;
    spectral.spectralWeight=0.25f;
    auto guided=RunTrueMorphBake(spectral);
    CHECK(guided.ok && guided.shared && !guided.matchedByOrder);
    settings.pins.push_back({{1,.9f,1},{1,.3f,1}});
    auto pinned=RunTrueMorphBake(settings);
    CHECK(pinned.ok && !pinned.matchedByOrder);
    // The same vertex and face counts alone do not establish correspondence.
    {std::ofstream f(dir/"reordered.obj");
     f<<"v 1 1 1\nv -1 -1 1\nv -1 1 -1\nv 1 -1 -1\n"
      <<"f 1 3 2\nf 1 4 3\nf 1 2 4\nf 2 3 4\n";}
    settings.pins.clear();
    settings.pathB=(dir/"reordered.obj").u8string();
    aligned=false;
    auto reordered=RunTrueMorphBake(settings,recordAlignment);
    CHECK(reordered.ok && reordered.shared && !reordered.matchedByOrder && aligned);
}

int main() {
    try {
        auto dir=fs::absolute("export_test_data");fs::create_directories(dir);
        TestPlantedBase(dir);
        Tetra(dir/"a.obj");Tetra(dir/"b.obj",0.6f);
        MorphProject p;p.assets={{"first",(dir/"a.obj").u8string()},{"second",(dir/"b.obj").u8string()}};
        p.keys={"first","second","first"};p.segments.resize(2);p.selected=1;
        p.segments[0].spec.style=BuiltinStyles()[FindStyle("ripple")];
        p.segments[0].spec.pins.push_back({{1,1,1},{1,1,0.6f}});
        p.segments[0].paint={{{1,1,1},{-1,-1,1}},{-0.2f,0.3f}};
        p.bake.seed=123;p.hasOrigin=true;p.origin={0.1f,0.2f,0.3f};p.loop=true;p.exportScale=2;
        std::string error;CHECK(SaveProject((dir/"scene.gcproject").u8string(),p,error));
        MorphProject loaded;CHECK(LoadProject((dir/"scene.gcproject").u8string(),loaded,error));
        CHECK(loaded.keys==p.keys&&loaded.selected==1&&loaded.loop&&loaded.bake.seed==123);
        CHECK(loaded.segments[0].spec.pins.size()==1&&loaded.segments[0].paint.values==p.segments[0].paint.values);
        CHECK(loaded.segments[0].spec.style.early==p.segments[0].spec.style.early&&loaded.exportScale==2);
        auto settings=ProjectBakeSettings(loaded,0);CHECK(fs::equivalent(settings.pathA,dir/"a.obj"));
        nlohmann::json json;{std::ifstream in(dir/"scene.gcproject");in>>json;}
        CHECK(json["assets"][0]["path"]=="a.obj");
        json["version"]=999;{std::ofstream f(dir/"bad.gcproject");f<<json;}
        auto before=loaded.keys;CHECK(!LoadProject((dir/"bad.gcproject").u8string(),loaded,error)&&loaded.keys==before);
        json["version"]=1;json["keys"][0]="missing-id";{std::ofstream f(dir/"bad.gcproject");f<<json;}
        CHECK(!LoadProject((dir/"bad.gcproject").u8string(),loaded,error));
        auto invalid=p;invalid.segments[0].spec.duration=-1;CHECK(!SaveProject((dir/"scene.gcproject").u8string(),invalid,error));
        CHECK(LoadProject((dir/"scene.gcproject").u8string(),loaded,error));

        // The actual extracted baker runs headlessly, with a local progress callback.
        settings.method=MorphMethod::SharedTopology;settings.sphereMatch=false;settings.sampleCount=128;settings.sharedOnly=true;
        int progress=0;auto baked=RunTrueMorphBake(settings,[&](int,int,int){++progress;});
        CHECK(baked.ok&&baked.shared&&progress>0);
        if(!baked.ok)throw std::runtime_error(baked.status);
        // A disconnected pair is rejected before attempting any SDF fallback.
        Tetra(dir/"parts.obj");
        {std::ofstream f(dir/"parts.obj",std::ios::app);f<<"v 11 1 1\nv 9 -1 1\nv 9 1 -1\nv 11 -1 -1\nf 5 7 6\nf 5 6 8\nf 5 8 7\nf 6 7 8\n";}
        auto incompatible=settings;incompatible.pathB=(dir/"parts.obj").u8string();
        auto rejected=RunTrueMorphBake(incompatible);CHECK(!rejected.ok&&rejected.status.find("parts")!=std::string::npos);
        MorphSegmentSpec seg;seg.duration=0.5f;seg.style.jiggle=0.5f;seg.style.sag=0.2f;
        MorphSampleOptions options;options.rigid=false;options.positionTolerance=0;options.fps=30;
        auto sampled=SampleSharedMorph(baked,seg,{},options);
        auto repeated=SampleSharedMorph(baked,seg,{},options);
        CHECK(sampled.frames.size()==repeated.frames.size()&&sampled.frames.back().time>seg.duration);
        for(size_t k=0;k<sampled.frames.size();++k) CHECK(sampled.frames[k].positions==repeated.frames[k].positions);
        CHECK(sampled.frames.front().positions==baked.sharedStart&&sampled.frames.back().positions==baked.sharedEnd);
        auto low=options;low.maxBytes=1;CHECK(Throws([&]{SampleSharedMorph(baked,seg,{},low);}));
        auto reducedOptions=options;reducedOptions.positionTolerance=0.001f;
        auto reduced=SampleSharedMorph(baked,seg,{},reducedOptions);CHECK(reduced.frames.size()<=sampled.frames.size());
        glm::vec3 lo=baked.sharedStart[0],hi=lo;
        for(auto v:baked.sharedStart){lo=glm::min(lo,v);hi=glm::max(hi,v);}
        float tolerance=reducedOptions.positionTolerance*glm::length(hi-lo);
        size_t interval=0;
        for(const auto& frame:sampled.frames) {
            while(interval+2<reduced.frames.size()&&reduced.frames[interval+1].time<frame.time)++interval;
            const auto& a=reduced.frames[interval];const auto& b=reduced.frames[interval+1];
            float t=(frame.time-a.time)/(b.time-a.time);
            for(size_t v=0;v<frame.positions.size();++v)
                CHECK(glm::length(frame.positions[v]-glm::mix(a.positions[v],b.positions[v],t))<=tolerance+1e-6f);
        }
        // Restored timing paint affects the exported motion, not just JSON data.
        MorphDirector painted;MorphPaint paint{baked.sharedStart,std::vector<float>(baked.sharedStart.size(),0.8f)};
        painted.RestorePaint(0,paint);
        auto wave=seg;wave.style.wave=0.8f;wave.style.origin=OriginMode::None;wave.style.jiggle=0;
        auto unpaintedFrames=SampleSharedMorph(baked,wave,{},options);
        auto paintedFrames=SampleSharedMorph(baked,wave,painted,options);
        bool different=false;
        for(size_t k=0;k<paintedFrames.frames.size();++k)
            different=different||paintedFrames.frames[k].positions!=unpaintedFrames.frames[k].positions;
        CHECK(different);
        auto report=ExportGLB((dir/"morph.glb").u8string(),baked,reduced,2);
        CHECK(report.targets==reduced.frames.size()-1&&report.bytes==fs::file_size(dir/"morph.glb"));

        // Independently parse and validate the GLB using the existing cgltf reader.
        cgltf_options parse{};cgltf_data* data=nullptr;
        CHECK(cgltf_parse_file(&parse,(dir/"morph.glb").string().c_str(),&data)==cgltf_result_success);
        if(!data)throw std::runtime_error("Failed to parse exported GLB");
        CHECK(cgltf_load_buffers(&parse,data,(dir/"morph.glb").string().c_str())==cgltf_result_success);
        CHECK(cgltf_validate(data)==cgltf_result_success);
        CHECK(data->animations_count==1&&data->meshes_count==1&&data->nodes[0].scale[0]==2);
        const auto& primitive=data->meshes[0].primitives[0];
        CHECK(primitive.targets_count==report.targets);
        const auto& sampler=data->animations[0].samplers[0];
        CHECK(sampler.output->count==sampler.input->count*primitive.targets_count);
        // Reconstruct each retained frame from actual accessors, not writer structs.
        cgltf_accessor* pos=nullptr;
        for(size_t a=0;a<primitive.attributes_count;++a) if(primitive.attributes[a].type==cgltf_attribute_type_position) pos=primitive.attributes[a].data;
        if(!pos)throw std::runtime_error("Missing position accessor");
        for(size_t k=0;k<reduced.frames.size();++k) {
            std::vector<float> weights(report.targets);
            for(size_t t=0;t<report.targets;++t)cgltf_accessor_read_float(sampler.output,k*report.targets+t,&weights[t],1);
            for(size_t v=0;v<pos->count;++v) {
                float xyz[3];cgltf_accessor_read_float(pos,v,xyz,3);glm::vec3 value(xyz[0],xyz[1],xyz[2]);
                for(size_t t=0;t<report.targets;++t)if(weights[t]!=0)for(size_t a=0;a<primitive.targets[t].attributes_count;++a)
                    if(primitive.targets[t].attributes[a].type==cgltf_attribute_type_position){cgltf_accessor_read_float(primitive.targets[t].attributes[a].data,v,xyz,3);value+=weights[t]*glm::vec3(xyz[0],xyz[1],xyz[2]);}
                CHECK(glm::length(value-reduced.frames[k].positions[v])<1e-5f);
            }
        }
        cgltf_free(data);
        // Source textures stay embedded and retain their top-left UV convention.
        {
            std::ofstream ppm(dir/"texture.ppm",std::ios::binary);
            const unsigned char pixels[]={255,0,0, 0,255,0, 0,0,255, 255,255,255};
            ppm<<"P6\n2 2\n255\n";ppm.write(reinterpret_cast<const char*>(pixels),sizeof(pixels));
        }
        auto texture=std::make_shared<Texture>();CHECK(texture->LoadFile((dir/"texture.ppm").u8string()));
        Material material;material.texture=texture;baked.dataA.materials={material};
        // Coincident corners on either side of a seam keep their own UVs,
        // including when winding repair has swapped the first two indices.
        MeshData source;
        source.materials={material};
        std::vector<glm::vec3> verts={{0,0,0},{1,0,0},{0,1,0},{1,1,0}};
        source.tris={{verts[0],verts[1],verts[2]},{verts[1],verts[2],verts[3]}};
        for (auto& tri:source.tris) tri.material=0;
        source.tris[0].uv1={0.1f,0.2f}; source.tris[1].uv0={0.9f,0.8f};
        SurfaceColor surface;
        surface.Build(source,glm::vec3(1));
        auto uv=PullBackCorners(verts,verts,{0,1,2,2,1,3},surface,surface,true);
        CHECK(uv[1].uvA==source.tris[0].uv1 && uv[4].uvA==source.tris[1].uv0);
        CHECK(uv[1].matA==0 && uv[4].matA==0 && uv[4].uvB==uv[4].uvA);
        baked.sharedCorners.resize(baked.sharedIndices.size());
        for(size_t c=0;c<baked.sharedCorners.size();++c) {
            auto& uv=baked.sharedCorners[c];uv.matA=0;uv.uvA=glm::vec2(c%3==1?1:0,c%3==2?1:0);
        }
        ExportGLB((dir/"textured.glb").u8string(),baked,reduced);
        data=nullptr;CHECK(cgltf_parse_file(&parse,(dir/"textured.glb").string().c_str(),&data)==cgltf_result_success);
        if(!data)throw std::runtime_error("Failed to parse textured GLB");
        CHECK(cgltf_load_buffers(&parse,data,(dir/"textured.glb").string().c_str())==cgltf_result_success);
        CHECK(cgltf_validate(data)==cgltf_result_success&&data->images_count==1);
        auto* view=data->images[0].buffer_view;
        Texture decoded;CHECK(decoded.LoadMemory(static_cast<const unsigned char*>(view->buffer->data)+view->offset,view->size));
        CHECK(decoded.Width()==2&&decoded.Height()==2&&decoded.Sample(glm::vec2(0.25f,0.25f))==glm::vec3(1,0,0));
        cgltf_free(data);
        CHECK(Throws([&]{ExportProjectGLB(p,0,p.assets[0].path);}));
        p.assets[0].path=(dir/"absent.obj").u8string();CHECK(!ValidateProject(p,error));
        std::cout<<(failures?"Export checks FAILED":"All project/export checks passed")<<'\n';
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
    return failures?1:0;
}
