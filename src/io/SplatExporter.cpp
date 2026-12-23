#include "SplatExporter.h"
#include "SplatPlayback.h"
#include "HybridMorph.h"
#include "AtomicFile.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace {
void U32(std::ostream& out, uint32_t n) {
    char bytes[4]; for(int i=0;i<4;++i) bytes[i]=char((n>>(8*i))&255);
    out.write(bytes,4);
}
void F32(std::ostream& out, float n) {
    if (!std::isfinite(n)) throw std::runtime_error("Splat animation contains non-finite values");
    static_assert(sizeof(float)==4 && std::numeric_limits<float>::is_iec559,"IEEE float32 required");
    uint32_t bits; std::memcpy(&bits,&n,4); U32(out,bits);
}
void Vec(std::ostream& out, glm::vec3 v) { F32(out,v.x);F32(out,v.y);F32(out,v.z); }
float Linear(float x) { x=std::clamp(x,0.0f,1.0f); return x<=0.04045f?x/12.92f:std::pow((x+0.055f)/1.055f,2.4f); }
}

SplatExportReport ExportSplatAnimation(const std::string& path,const SplatBakeResult& b,
    const MorphSegmentSpec& seg,MorphDirector director,int fps,float scale,bool areaPreserve,bool dcOnly,uint64_t maxBytes) {
    if (!b.ok || b.start.empty() || b.start.size()!=b.end.size() || b.start.size()>500000)
        throw std::runtime_error("A valid splat bake is required");
    if (fps<1||fps>120||!std::isfinite(seg.duration)||seg.duration<0.01f||seg.duration>3600||
        !std::isfinite(scale)||scale<0.0001f||scale>10000)
        throw std::runtime_error("Invalid splat animation sampling settings");
    SplatExportReport report;
    // Compare the float32 timestamps that will actually be stored. A nominal
    // frame boundary (e.g. 0.1 seconds at 30 FPS) can round to the endpoint.
    std::vector<float> times;
    times.reserve(size_t(std::ceil(double(seg.duration)*fps))+1);
    for(uint32_t f=0;;++f) {
        float time=float(double(f)/fps);
        if(time>=seg.duration) break;
        times.push_back(time);
    }
    times.push_back(seg.duration);
    if (b.hybrid) {
        const auto& h = seg.hybrid;
        if (!h.Valid()) throw std::runtime_error("Invalid Hybrid attachment settings");
        // Preserve the gates and sample the flight even if it fits between
        // two nominal frames. GCSPLAT readers interpolate by timestamp.
        const size_t last = times.size() - 1;
        for (float t : {h.detach, (h.detach + h.reattach) * 0.5f, h.reattach}) {
            float time = t * seg.duration;
            // 0.3 * 3 and 27 / 30 can differ by one float. Snap the
            // interior frame to the gate instead of writing a near-duplicate.
            size_t index = size_t(std::round(double(time) * fps));
            if (index > 0 && index < last &&
                std::abs(times[index] - time) <= std::numeric_limits<float>::epsilon() * time)
                times[index] = time;
            else times.push_back(time);
        }
        std::sort(times.begin(), times.end());
        times.erase(std::unique(times.begin(), times.end()), times.end());
    }
    report.splats=uint32_t(b.start.size()); report.frames=uint32_t(times.size());
    report.duration=seg.duration;
    report.bytes=64ull+4ull*report.frames+56ull*report.splats*report.frames;
    if (report.bytes>maxBytes) throw std::runtime_error("Splat cache exceeds 512 MiB; lower splat count/FPS or shorten the step");
    bool hasSH=false;
    for (size_t i=0;i<b.start.size();++i) {
        for(const auto* s:{&b.start[i],&b.end[i]}) {
            for(int axis=0;axis<3;++axis)
                if(!std::isfinite(s->mean[axis])||!std::isfinite(s->scale[axis])||s->scale[axis]<=0||!std::isfinite(s->color[axis]))
                    throw std::runtime_error("Invalid source splat position, scale or color");
            if(!std::isfinite(glm::dot(s->rot,s->rot))||std::abs(glm::dot(s->rot,s->rot)-1)>0.01f||!std::isfinite(s->opacity))
                throw std::runtime_error("Invalid source splat rotation or opacity");
        }
        hasSH|=!SH::IsZero(b.start[i].sh)||!SH::IsZero(b.end[i].sh);
    }
    if(hasSH&&!dcOnly) throw std::runtime_error("Capture contains view-dependent SH. Enable base-color-only export (CLI: --dc-only 1) to discard it explicitly");
    if(hasSH) report.warnings.push_back("Higher-order SH discarded; exported colors are view-independent DC only");
    if(!b.restA.empty()||!b.restB.empty()) report.warnings.push_back("Fixed baked subset at both endpoints; full-resolution rest previews are not exported");
    if(!seg.pins.empty()||seg.style.jiggle>0||seg.style.sag>0)
        report.warnings.push_back("Pins, spring jiggle and sag do not affect splat playback");
    std::vector<glm::vec3> positions;
    positions.reserve(b.start.size()); for(const auto& s:b.start) positions.push_back(s.mean);
    director.Bind(positions,b.waveCell,0); director.UpdateDelay(seg.style.origin);
    const auto delays=director.Delay();
    WriteFileAtomic(std::filesystem::u8path(path),[&](std::ostream& out) {
        out.write("GCSPLAT\0",8); U32(out,1); U32(out,64); U32(out,report.splats); U32(out,report.frames);
        U32(out,uint32_t(fps)); U32(out,1); F32(out,seg.duration); U32(out,56);
        Vec(out,glm::vec3(0)); Vec(out,glm::vec3(0)); // patched with bounds after streaming
        for(float time:times) F32(out,time);
        glm::vec3 lo(std::numeric_limits<float>::max()),hi(-std::numeric_limits<float>::max());
        std::vector<Splat> frame;
        HybridPlayback hybrid;
        for(uint32_t f=0;f<report.frames;++f) {
            float t=times[f]/seg.duration;
            if (b.hybrid) hybrid.Evaluate(b,seg,delays,areaPreserve,t,frame);
            else EvaluateSplatMorph(b,seg.style,delays,areaPreserve,t,frame);
            for(const auto& s:frame) {
                auto p=s.mean*scale, size=s.scale*scale;
                if (!(size.x>0&&size.y>0&&size.z>0)) throw std::runtime_error("Splat scales must remain positive");
                Vec(out,p);
                // Explicit xyzw on disk; never serialize GLM's implementation layout.
                F32(out,s.rot.x);F32(out,s.rot.y);F32(out,s.rot.z);F32(out,s.rot.w);
                Vec(out,glm::log(size)); Vec(out,{Linear(s.color.r),Linear(s.color.g),Linear(s.color.b)});
                F32(out,std::clamp(s.opacity,0.0f,1.0f));
                // A sphere contains every orientation, including between sampled rotations.
                float radius=3*std::max({size.x,size.y,size.z});
                lo=glm::min(lo,p-glm::vec3(radius));hi=glm::max(hi,p+glm::vec3(radius));
            }
        }
        out.seekp(40); Vec(out,lo);Vec(out,hi);
        if(!out) throw std::runtime_error("Could not write splat cache");
    });
    return report;
}

SplatExportReport ExportProjectSplats(const MorphProject& p,size_t segment,const std::string& path,const BakeProgress& progress) {
    std::string error; if(!ValidateProject(p,error)) throw std::runtime_error(error);
    if(p.mode==MorphProject::Mode::Topology) throw std::runtime_error("Choose Splats or Hybrid mode before exporting .gcsplat");
    if(std::filesystem::u8path(path).extension()!=".gcsplat") throw std::runtime_error("Splat filename must end in .gcsplat");
    auto destination=std::filesystem::weakly_canonical(std::filesystem::u8path(path));
    for(const auto& a:p.assets) {
        std::error_code ec;
        if(destination==std::filesystem::weakly_canonical(std::filesystem::u8path(a.path))||
           (std::filesystem::exists(destination)&&std::filesystem::equivalent(destination,std::filesystem::u8path(a.path),ec)))
            throw std::runtime_error("Export destination is a source asset");
    }
    auto baked=RunSplatBake(ProjectSplatSettings(p,segment),progress);
    if(!baked.ok) throw std::runtime_error(baked.status);
    return ExportSplatAnimation(path,baked,p.segments.at(segment).spec,ProjectDirector(p,segment),
        p.sampling.fps,p.exportScale,p.splatAreaPreserve,p.splatDcOnly);
}
