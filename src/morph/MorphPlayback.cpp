#include "MorphPlayback.h"
#include "GeometryTools.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

void EvaluateSharedMorph(const std::vector<glm::vec3>& start,
                         const std::vector<glm::vec3>& end,
                         const std::vector<float>& times, float sag,
                         const RigidInterp* rigid, std::vector<glm::vec3>& positions) {
    if (start.size() != end.size() || times.size() != start.size())
        throw std::invalid_argument("Morph vertex counts do not match");
    if (rigid && rigid->Ready()) rigid->Evaluate(times, positions);
    else {
        positions.resize(start.size());
        for (size_t i = 0; i < start.size(); ++i)
            positions[i] = start[i] + times[i] * (end[i] - start[i]);
    }
    for (size_t i = 0; i < positions.size(); ++i) {
        float t = std::clamp(times[i], 0.0f, 1.0f);
        positions[i].y -= sag * 4.0f * t * (1.0f - t);
    }
}

void ApplyGeometryStyle(const std::vector<glm::vec3>& a,const std::vector<glm::vec3>& b,
    const std::vector<unsigned>& indices,float progress,const MorphStyle& style,std::vector<glm::vec3>& p) {
    float t=std::clamp(progress,0.f,1.f);
    if(style.flow!=0 && t>0 && t<1) {
        // Cache the field while scrubbing. Export workers have independent caches.
        thread_local std::vector<glm::vec3> cachedA,field;
        thread_local std::vector<unsigned> cachedIndices;
        thread_local std::vector<std::pair<glm::vec3,glm::vec3>> cachedPins;
        thread_local glm::vec3 cachedDirection(0);
        if(cachedA!=a || cachedIndices!=indices || cachedPins!=style.flowPins || cachedDirection!=style.flowDirection) {
            IndexedMesh mesh{a,indices};auto normals=MeshTopology::VertexNormals(mesh,a);
            if(style.flowPins.empty()) {field.resize(a.size());for(size_t i=0;i<a.size();++i)field[i]=style.flowDirection-normals[i]*glm::dot(style.flowDirection,normals[i]);}
            else {std::vector<glm::vec3> constraints(a.size(),glm::vec3(0));
                for(auto pin:style.flowPins){size_t nearest=0;for(size_t i=1;i<a.size();++i)if(glm::length(a[i]-pin.first)<glm::length(a[nearest]-pin.first))nearest=i;constraints[nearest]=pin.second;}
                field=GeometryTools::TangentField(mesh,constraints,200);
            }
            cachedA=a;cachedIndices=indices;cachedPins=style.flowPins;cachedDirection=style.flowDirection;
        }
        for(size_t i=0;i<p.size();++i)p[i]+=16*t*t*(1-t)*(1-t)*style.flow*field[i];
    }
    if(style.volume>0 && !GeometryTools::MatchVolume(p,a,b,indices,t,style.volume))
        throw std::runtime_error("Volume correction requires closed, consistently wound, noncollapsed components");
}

std::vector<glm::vec3> MorphNormals(const std::vector<glm::vec3>& p, const std::vector<unsigned>& idx) {
    if (idx.size() % 3) throw std::invalid_argument("Invalid triangle index count");
    std::vector<glm::vec3> n(p.size(), glm::vec3(0));
    for (size_t i = 0; i < idx.size(); i += 3) {
        auto a = idx[i], b = idx[i+1], c = idx[i+2];
        if (a >= p.size() || b >= p.size() || c >= p.size()) throw std::invalid_argument("Invalid mesh index");
        auto v = glm::cross(p[b]-p[a], p[c]-p[a]);
        n[a] += v; n[b] += v; n[c] += v;
    }
    for (auto& v : n) v = glm::dot(v,v) > 1e-20f ? glm::normalize(v) : glm::vec3(0,1,0);
    return n;
}

MorphSamples SampleSharedMorph(const TrueMorphResult& b, const MorphSegmentSpec& seg,
                               MorphDirector director, const MorphSampleOptions& o) {
    if (!b.ok || !b.shared || b.sharedStart.empty() || b.sharedIndices.empty())
        throw std::invalid_argument("GLB export requires a baked shared-topology mesh step");
    if (!std::isfinite(seg.duration) || seg.duration <= 0 || o.fps < 1 || o.fps > 120 ||
        !std::isfinite(o.positionTolerance) || o.positionTolerance < 0 ||
        !std::isfinite(o.normalTolerance) || o.normalTolerance < 0 ||
        !std::isfinite(o.maxSettleSeconds) || o.maxSettleSeconds < 0 || o.maxSettleSeconds > 30)
        throw std::invalid_argument("Invalid animation sampling settings");
    double tail = seg.style.jiggle > 0.001f ? o.maxSettleSeconds : 0;
    double frameLimit = std::ceil((seg.duration + tail) * o.fps) + 2;
    if (frameLimit * b.sharedStart.size() * 2 * sizeof(glm::vec3) > double(o.maxBytes))
        throw std::runtime_error("Animation samples exceed the memory budget; lower FPS or shorten the step");

    director.Bind(b.sharedStart, 0, 0);
    director.SetSurface(b.sharedIndices);director.surfaceAware=seg.style.surfaceAware;
    director.UpdateDelay(seg.style.origin);
    director.Snap(0, seg.style);
    RigidInterp rigid;
    if (o.rigid) rigid.Build(b.sharedStart, b.sharedEnd, b.sharedIndices);
    MorphSamples result;
    result.indices = b.sharedIndices;
    double simulated = 0;
    const std::vector<float>* times = &director.Evaluate(0, 0, seg.style);
    auto capture = [&](double t) {
        MorphFrame frame; frame.time = float(t);
        EvaluateSharedMorph(b.sharedStart, b.sharedEnd, *times, seg.style.sag,
                            o.rigid ? &rigid : nullptr, frame.positions);
        ApplyGeometryStyle(b.sharedStart,b.sharedEnd,b.sharedIndices,float(t/seg.duration),seg.style,frame.positions);
        if (b.floorY) PlaceOnFloor(frame.positions, *b.floorY);
        frame.normals = MorphNormals(frame.positions, result.indices);
        result.frames.push_back(std::move(frame));
    };
    capture(0);
    const int motionFrames = std::max(1, int(std::ceil(seg.duration * o.fps)));
    const int tailFrames = int(std::ceil(tail * o.fps));
    for (int i = 1; i <= motionFrames + tailFrames; ++i) {
        double t = i <= motionFrames ? std::min(double(i) / o.fps, double(seg.duration))
                                    : double(seg.duration) + double(i - motionFrames) / o.fps;
        while (simulated < t - 1e-10) {
            double dt = std::min(1.0 / 120.0, t - simulated);
            simulated += dt;
            times = &director.Evaluate(float(std::min(simulated / seg.duration, 1.0)), float(dt), seg.style);
        }
        if (i >= motionFrames && director.Settled()) {
            times = &director.Evaluate(1, 0, seg.style);
            capture(t);
            break;
        }
        capture(t);
    }
    if (!director.Settled()) throw std::runtime_error("Bounce has not settled; increase the settling limit");
    // Keep endpoints and split at the largest positional/normal interpolation error.
    if (o.positionTolerance > 0 && result.frames.size() > 2) {
        glm::vec3 lo = b.sharedStart[0], hi = lo;
        for (const auto& p : b.sharedStart) { lo = glm::min(lo,p); hi = glm::max(hi,p); }
        float tolerance = o.positionTolerance * std::max(glm::length(hi-lo), 1e-6f);
        std::vector<bool> keep(result.frames.size(), false);
        keep.front() = keep.back() = true;
        std::vector<std::pair<size_t,size_t>> work{{0, result.frames.size()-1}};
        while (!work.empty()) {
            auto range = work.back(); work.pop_back();
            auto a = range.first, z = range.second;
            float worst = 1; size_t split = a;
            for (size_t k = a+1; k < z; ++k) {
                float t = (result.frames[k].time-result.frames[a].time) / (result.frames[z].time-result.frames[a].time);
                for (size_t v = 0; v < b.sharedStart.size(); ++v) {
                    float e = glm::length(result.frames[k].positions[v] - glm::mix(result.frames[a].positions[v],result.frames[z].positions[v],t)) / tolerance;
                    auto n = glm::mix(result.frames[a].normals[v], result.frames[z].normals[v],t);
                    float ne = glm::dot(n,n) > 1e-12f ? glm::length(result.frames[k].normals[v]-glm::normalize(n)) : 2;
                    e = std::max(e, ne / std::max(o.normalTolerance,1e-6f));
                    if (e > worst) { worst = e; split = k; }
                }
            }
            if (split != a) { keep[split] = true; work.push_back({a,split}); work.push_back({split,z}); }
        }
        std::vector<MorphFrame> reduced;
        for (size_t i = 0; i < keep.size(); ++i) if (keep[i]) reduced.push_back(std::move(result.frames[i]));
        result.frames = std::move(reduced);
    }
    return result;
}
