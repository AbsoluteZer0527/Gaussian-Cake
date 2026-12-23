#include "SplatExporter.h"
#include "SplatPlayback.h"
#include "HybridMorph.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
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

static void CheckHybrid(MorphProject project, const fs::path& dir) {
    project.mode = MorphProject::Mode::Hybrid;
    project.sampling.fps = 2; // flight shorter than a frame
    project.splatAreaPreserve = true;
    auto& step = project.segments[0].spec;
    CHECK(step.hybrid.flight == HybridFlight::Direct);
    step.hybrid = {0.31f, 0.68f, 0.8f, 0.16f, HybridFlight::Scatter, 0.42f};
    std::string error;
    const auto path = (dir/"hybrid.gcproject").u8string();
    CHECK(SaveProject(path, project, error));
    MorphProject loaded;
    CHECK(LoadProject(path, loaded, error));
    CHECK(loaded.mode == MorphProject::Mode::Hybrid);
    const auto& h = loaded.segments.at(0).spec.hybrid;
    CHECK(h.detach == 0.31f && h.reattach == 0.68f && h.surfaceMotion == 0.8f && h.scatter == 0.16f);
    CHECK(h.flight == HybridFlight::Scatter && h.fogStrength == 0.42f);
    {
        nlohmann::json legacy;
        std::ifstream(path) >> legacy;
        auto& fields = legacy["segments"][0]["hybrid"];
        fields.erase("flight");
        fields.erase("fog_strength");
        fields["scatter"] = 0;
        const auto oldPath = (dir/"old_hybrid.gcproject").u8string();
        std::ofstream(oldPath) << legacy;
        MorphProject old;
        CHECK(LoadProject(oldPath, old, error) && old.segments[0].spec.hybrid.flight == HybridFlight::Scatter);
        fields["flight"] = "unknown";
        std::ofstream(oldPath) << legacy;
        CHECK(!LoadProject(oldPath, old, error));
    }
    auto settings = ProjectSplatSettings(loaded, 0);
    auto bake = RunSplatBake(settings);
    CHECK(bake.ok && bake.hybrid && bake.start.size() == 48);
    if (!bake.hybrid) throw std::runtime_error(bake.status);
    CHECK(bake.hybrid->source.rigid.Ready() && bake.hybrid->target.rigid.Ready());

    // Every target binding must follow the same permutation as its splat.
    for (bool first : {true, false}) {
        const auto& surface = first ? bake.hybrid->source : bake.hybrid->target;
        const auto& endpoint = first ? bake.start : bake.end;
        for (size_t i = 0; i < endpoint.size(); ++i) {
            const auto& s = surface.samples.at(i);
            glm::vec3 point(0);
            for (int j = 0; j < 3; ++j)
                point += s.bary[j] * surface.rest.at(surface.indices.at(3 * s.face + j));
            CHECK(glm::length(point - endpoint[i].mean) < 1e-6f);
        }
    }
    auto director = ProjectDirector(loaded, 0);
    std::vector<glm::vec3> points;
    for (const auto& s : bake.start) points.push_back(s.mean);
    director.Bind(points, bake.waveCell, 0);
    director.UpdateDelay(step.style.origin);
    HybridPlayback player;
    auto evaluate = [&](float t) {
        std::vector<Splat> frame;
        player.Evaluate(bake, step, director.Delay(), true, t, frame);
        return frame;
    };
    auto distance = [](const std::vector<Splat>& a, const std::vector<Splat>& b) {
        float result = 0;
        for (size_t i = 0; i < a.size(); ++i)
            result = std::max(result, glm::length(a[i].mean - b.at(i).mean));
        return result;
    };
    auto mid = evaluate(0.5f); // random access without visiting either attached phase
    CHECK(distance(evaluate(0), bake.start) == 0 && distance(evaluate(1), bake.end) == 0);
    CHECK(distance(evaluate(0.2f), bake.start) > 0.001f);
    CHECK(distance(evaluate(0.8f), bake.end) > 0.001f);
    // Halfway through each attached phase, independently reconstruct the
    // triangle pose. An interpolated cloud with static holds fails this test.
    for (bool first : {true, false}) {
        const auto& surface = first ? bake.hybrid->source : bake.hybrid->target;
        float duration = first ? h.detach : 1 - h.reattach;
        auto frame = evaluate(first ? duration * 0.5f : 1 - duration * 0.5f);
        std::vector<glm::vec3> pose;
        surface.rigid.Evaluate(h.surfaceMotion * duration, pose);
        for (size_t i = 0; i < frame.size(); ++i) {
            const auto& s = surface.samples.at(i);
            auto f = &surface.indices[3 * s.face];
            auto a = pose.at(f[0]), b = pose.at(f[1]), c = pose.at(f[2]);
            auto n = glm::normalize(glm::cross(b - a, c - a));
            CHECK(glm::length(frame[i].mean - (s.bary.x*a + s.bary.y*b + s.bary.z*c)) < 1e-5f);
            CHECK(std::abs(glm::dot(frame[i].rot * glm::vec3(0,0,1), n)) > 0.9999f);
        }
    }
    for (auto flight : {HybridFlight::Direct, HybridFlight::Fog, HybridFlight::Scatter}) {
        step.hybrid.flight = flight;
        for (float gate : {h.detach, h.reattach}) {
            auto boundary = evaluate(gate);
            for (float offset : {-1e-5f, 1e-5f}) {
                auto side = evaluate(gate + offset);
                CHECK(distance(boundary, side) < 0.001f);
                for (size_t i = 0; i < side.size(); ++i) {
                    CHECK(glm::length(boundary[i].scale - side[i].scale) < 0.001f);
                    CHECK(glm::length(boundary[i].color - side[i].color) < 0.001f);
                    CHECK(std::abs(boundary[i].opacity - side[i].opacity) < 0.001f);
                    CHECK(std::abs(glm::dot(boundary[i].rot, side[i].rot)) > 0.999f);
                }
            }
        }
    }
    step.hybrid = h;
    step.hybrid.surfaceMotion = 0;
    CHECK(distance(evaluate(0.3f), bake.start) == 0 && distance(evaluate(0.7f), bake.end) == 0);
    step.hybrid.detach = 0.55f;
    CHECK(distance(evaluate(0.5f), bake.start) == 0);
    step.hybrid = h;
    step.hybrid.reattach = 0.45f;
    step.hybrid.surfaceMotion = 0;
    CHECK(distance(evaluate(0.5f), bake.end) == 0);
    step.hybrid = h;
    step.hybrid.scatter = 0;
    CHECK(distance(evaluate(0.5f), mid) > 0.01f);
    step.hybrid = {0, 1, 1, 0};
    CHECK(distance(evaluate(0), bake.start) == 0 && distance(evaluate(1), bake.end) == 0);
    step.hybrid = h;
    CHECK(distance(evaluate(0.5f), mid) < 1e-6f);

    // Measure against the actual moving triangles at release and landing.
    // A full Scatter / Puff / Clump setting must have no effect in Direct.
    const auto original = step;
    step.style = BuiltinStyles()[FindStyle("classic")];
    step.style.midGrow = step.style.cohesion = step.hybrid.scatter = 1;
    step.hybrid.flight = HybridFlight::Direct;
    float halfway = (h.detach + h.reattach) * 0.5f;
    auto release = evaluate(h.detach), landing = evaluate(h.reattach);
    auto direct = evaluate(halfway);
    step.hybrid.flight = HybridFlight::Fog;
    auto fog = evaluate(halfway);
    step.hybrid.fogStrength = 0;
    auto clear = evaluate(halfway);
    CHECK(distance(direct, fog) == 0 && distance(direct, clear) == 0);
    for (size_t i = 0; i < direct.size(); ++i) {
        CHECK(glm::length(direct[i].mean - 0.5f * (release[i].mean + landing[i].mean)) < 1e-5f);
        CHECK(glm::length(direct[i].scale - glm::sqrt(release[i].scale * landing[i].scale)) < 1e-5f);
        CHECK(direct[i].scale == clear[i].scale && direct[i].opacity == clear[i].opacity);
        CHECK(fog[i].opacity > 0 && fog[i].opacity < direct[i].opacity);
        CHECK(glm::all(glm::greaterThan(fog[i].scale, direct[i].scale)));
    }
    step.hybrid.fogStrength = 1.01f;
    CHECK(!ValidateProject(project, error));
    CHECK(Throws([&] { evaluate(halfway); }));
    // An overshooting curve cannot send a Direct splat past its target.
    step.hybrid = h;
    step.hybrid.flight = HybridFlight::Direct;
    step.style.early = step.style.late = MorphCurve(0.2f, 1.5f, 0.4f, 1.5f);
    auto clamped = evaluate(halfway);
    CHECK(distance(clamped, landing) < 1e-6f);
    for (size_t i = 0; i < clamped.size(); ++i)
        CHECK(glm::length(clamped[i].scale - landing[i].scale) < 1e-6f);
    step = original;

    // Round-trip the same CPU poses as the editor, including the exact gates.
    auto clip = (dir/"hybrid.gcsplat").u8string();
    for (auto flight : {HybridFlight::Direct, HybridFlight::Fog, HybridFlight::Scatter}) {
        step.hybrid.flight = flight;
        CHECK(SaveProject(path, project, error));
        MorphProject reloaded;
        CHECK(LoadProject(path, reloaded, error) && reloaded.segments.at(0).spec.hybrid.flight == flight);
        auto report = ExportProjectSplats(reloaded, 0, clip);
        auto bytes = Read(clip);
        CHECK(report.frames == 5 && bytes.size() == report.bytes);
        CHECK(F32(bytes, 68) == h.detach * step.duration && F32(bytes, 76) == h.reattach * step.duration);
        for (unsigned f = 0; f < report.frames; ++f) {
            auto expected = evaluate(F32(bytes, 64 + 4*f) / step.duration);
            for (size_t i = 0; i < expected.size(); ++i) {
                size_t o = 64 + 4*report.frames + 56*(report.splats*f+i);
                glm::vec3 position(F32(bytes,o), F32(bytes,o+4), F32(bytes,o+8));
                CHECK(glm::length(position - expected[i].mean) < 2e-6f);
                for (int axis = 0; axis < 3; ++axis)
                    CHECK(std::abs(std::exp(F32(bytes, o+28+4*axis)) - expected[i].scale[axis]) < 2e-6f);
                CHECK(std::abs(F32(bytes, o+52) - expected[i].opacity) < 2e-6f);
            }
        }
    }
    step.hybrid = h;
    auto aligned = step;
    aligned.duration = 3;
    aligned.hybrid.detach = 0.3f;
    aligned.hybrid.reattach = 0.7f;
    CHECK(ExportSplatAnimation(clip, bake, aligned, {}, 30, 1).frames == 91);
    // Different connectivity and multiple components on the target.
    std::ofstream(dir/"parts.obj") << "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1 0 1\nv 0 1 1\nv 1 1 1\nf 1 2 3\nf 4 5 6\n";
    settings.pathB = (dir/"parts.obj").u8string();
    auto parts = RunSplatBake(settings);
    CHECK(parts.ok && parts.hybrid && !parts.hybrid->target.rigid.Ready());
    std::vector<Splat> multipart;
    player.Evaluate(parts, step, {}, true, 0.85f, multipart);
    CHECK(multipart.size() == parts.end.size() && distance(multipart, parts.end) > 0.001f);
    CHECK(distance(evaluate(0.5f), mid) < 1e-6f);
    for (float invalid : {-1.f, h.reattach, 0.99f, std::numeric_limits<float>::quiet_NaN()}) {
        step.hybrid.detach = invalid;
        CHECK(!ValidateProject(project, error));
        CHECK(Throws([&] { evaluate(0.5f); }));
    }
    step.hybrid = h;
    project.assets[1].path = (dir/"no_faces.ply").u8string();
    std::ofstream(dir/"no_faces.ply") << "ply\nformat ascii 1.0\nelement vertex 1\nend_header\n";
    CHECK(!ValidateProject(project, error));
    MorphTimeline timeline;
    timeline.segs[0].hybrid = h;
    timeline.AddKey(3);
    timeline.ApplyPreset(1, FindStyle("melt"));
    timeline.Retime(1, 1.5f);
    CHECK(timeline.segs[1].hybrid.detach == h.detach);
    timeline.segs[0].hybrid.detach = 0;
    CHECK(timeline.segs[1].hybrid.detach == h.detach);
}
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
        CheckHybrid(p, dir);
        std::cout<<"Splat export checks: "<<failures<<" failures\n";
    } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';++failures;}
    return failures?1:0;
}
