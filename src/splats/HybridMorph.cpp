#include "HybridMorph.h"
#include "MorphPlayback.h"
#include "Parallel.h"
#include "SplatPlayback.h"
#include <glm/gtx/hash.hpp>
#include <glm/gtx/quaternion.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

void HybridSurface::Build(const MeshData& mesh, const MixtureOTMap& map, bool useRigid) {
    // Weld exact positions only. Dropping a sliver or changing winding would
    // invalidate the sampler's face IDs and the corner order of its weights.
    std::unordered_map<glm::vec3, unsigned> vertices;
    rest.clear();
    indices.clear();
    rigid.Clear();
    indices.reserve(3 * mesh.tris.size());
    for (const Triangle& f : mesh.tris) {
        for (glm::vec3 p : {f.v0, f.v1, f.v2}) {
            auto entry = vertices.emplace(p, unsigned(rest.size()));
            if (entry.second) rest.push_back(p);
            indices.push_back(entry.first->second);
        }
    }
    goal.resize(rest.size());
    ParallelFor(int(rest.size()), [&](int i) {
        glm::vec3 mapped;
        Eigen::Matrix3d jacobian;
        OptimalTransport::ApplyMixture(map, rest[i], mapped, jacobian);
        // The mesh carries only its half of the deformation. No requirement
        // that a whole mesh can be fitted to the other side's topology.
        goal[i] = glm::mix(rest[i], mapped, 0.5f);
    });
    // The rigid solver fixes one centroid. Independent components need their
    // own translations, so use the shared linear vertex path for those and
    // avoid unbounded sparse factorizations on very dense inputs.
    if (useRigid && mesh.tris.size() <= 40000 && MeshTopology::Analyze({rest, indices}).parts == 1)
        rigid.Build(rest, goal, indices);
}

namespace {
void Pose(const HybridSurface& surface, float time, std::vector<glm::vec3>& vertices) {
    if (time == 0) {
        vertices = surface.rest;
        return;
    }
    EvaluateSharedMorph(surface.rest, surface.goal, std::vector<float>(surface.rest.size(), time),
                        0, &surface.rigid, vertices);
}

Splat Attached(const HybridSurface& surface, const std::vector<glm::vec3>& pose,
               int i, const Splat& rest, bool areaPreserve) {
    const SurfaceSample& sample = surface.samples[i];
    const unsigned* face = &surface.indices[3 * size_t(sample.face)];
    const auto& v = surface.rest;
    const glm::vec3 a = pose[face[0]], b = pose[face[1]], c = pose[face[2]];
    const glm::vec3 w = sample.bary;
    Splat s = rest;
    s.mean = w.x * a + w.y * b + w.z * c;
    const glm::vec3 oldN = glm::cross(v[face[1]] - v[face[0]], v[face[2]] - v[face[0]]);
    const glm::vec3 newN = glm::cross(b - a, c - a);
    const float before = glm::length(oldN), after = glm::length(newN);
    // A collapsed face still has a valid center. Keep the rest footprint.
    if (before <= 1e-12f || after <= 1e-12f) return s;
    glm::vec3 n = newN / after;
    s.rot = glm::normalize(glm::rotation(oldN / before, n) * rest.rot);
    if (areaPreserve) {
        float scale = std::clamp(std::sqrt(after / before), 0.25f, 4.0f);
        s.scale.x *= scale;
        s.scale.y *= scale;
    }
    s.color = SplatGenerator::ShadeNormal(n, sample.albedo);
    return s;
}

// Stable per-splat drift. The envelope vanishes at both attachment poses.
glm::vec3 Scatter(unsigned i) {
    unsigned seed = (i + 1) * 2654435761u;
    auto next = [&]() {
        seed = seed * 1664525u + 1013904223u;
        return float(seed >> 8) / 8388608.f - 1.f;
    };
    glm::vec3 v{next(), next(), next()};
    return v / std::max(1.f, glm::length(v));
}
}

void HybridPlayback::Evaluate(const SplatBakeResult& b, const MorphSegmentSpec& step,
                              const std::vector<float>& delays, bool areaPreserve, float t,
                              std::vector<Splat>& output) {
    const auto& h = step.hybrid;
    const auto& style = step.style;
    const size_t n = b.start.size();
    if (!b.ok || !b.hybrid || !h.Valid() || !std::isfinite(t) || n == 0 || b.end.size() != n ||
        b.hybrid->source.samples.size() != n || b.hybrid->target.samples.size() != n ||
        b.smoothDisp.size() != n || b.stretch.size() != n || (!delays.empty() && delays.size() != n))
        throw std::invalid_argument("Invalid Hybrid bake, timings or delay count");
    const HybridSurface& a = b.hybrid->source;
    const HybridSurface& z = b.hybrid->target;
    const float ta = h.surfaceMotion * std::min(2 * h.detach, 1.f);
    const float tz = h.surfaceMotion * std::min(2 * (1 - h.reattach), 1.f);
    if (t <= h.detach || t >= h.reattach) {
        bool first = t <= h.detach;
        const auto& surface = first ? a : z;
        const auto& rest = first ? b.start : b.end;
        const float length = first ? h.detach : 1 - h.reattach;
        const float elapsed = first ? t : 1 - t;
        const float amount = first ? ta : tz;
        if (elapsed <= 0 || amount == 0) {
            output = rest;
            return;
        }
        Pose(surface, amount * glm::smoothstep(0.f, length, elapsed), moving);
        output.resize(n);
        ParallelFor(int(n), [&](int i) { output[i] = Attached(surface, moving, i, rest[i], areaPreserve); });
        return;
    }

    if (cached.lock() != b.hybrid || releaseTime != ta || landingTime != tz) {
        Pose(a, ta, release);
        Pose(z, tz, landing);
        cached = b.hybrid;
        releaseTime = ta;
        landingTime = tz;
    }
    // Waves, paint and anticipation affect only flight. Smooth the joins
    // before the style clock so overshoot stays inside the free interval.
    const float u = glm::smoothstep(h.detach, h.reattach, t);
    output.resize(n);
    ParallelFor(int(n), [&](int i) {
        const Splat from = ta == 0 ? b.start[i] : Attached(a, release, i, b.start[i], areaPreserve);
        const Splat to = tz == 0 ? b.end[i] : Attached(z, landing, i, b.end[i], areaPreserve);
        auto clock = SplatClockAt(u, delays.empty() ? 0 : style.wave, delays.empty() ? 0 : delays[i],
                                  1 + 4 * style.cohesion, style.midGrow, &style.early, &style.late);
        if (h.flight != HybridFlight::Scatter) {
            // Keep even overshooting presets on the segment between the two
            // attachment poses. Only their endpoint log-scales set the size.
            clock.e = std::clamp(clock.e, 0.f, 1.f);
            clock.grow = 1.f;
            Splat s = EvaluateSplat(from, to, nullptr, 1.f, clock);
            if (h.flight == HybridFlight::Fog && h.fogStrength > 0) {
                // Thicken the disks into overlapping ellipsoids. Compensate
                // for the increased area and thin the haze as it spreads.
                float fog = h.fogStrength * clock.stretchExp;
                float radius = 1.f + 2.f * fog;
                s.scale.x *= radius;
                s.scale.y *= radius;
                s.scale.z = glm::mix(s.scale.z, std::sqrt(s.scale.x * s.scale.y), fog);
                s.opacity /= radius * radius * (1.f + 10.f * fog);
            }
            output[i] = s;
            return;
        }
        // Carry the baked neighbor correction onto the shorter free path.
        glm::vec3 smooth = (to.mean - from.mean) + (b.smoothDisp[i] - (b.end[i].mean - b.start[i].mean));
        Splat s = EvaluateSplat(from, to, &smooth, areaPreserve ? b.stretch[i] : 1.f, clock);
        if (h.scatter > 0) {
            // Loose surface disks look like flying slivers edge-on. Round
            // them into smaller grains as they drift apart, then unfurl
            // the exact landing footprint as the drift returns to zero.
            float drift = h.scatter * clock.stretchExp;
            s.mean += drift * Scatter(unsigned(i));
            float grain = 0.15f * std::sqrt(s.scale.x * s.scale.y);
            float rounding = glm::smoothstep(0.f, 0.18f, drift);
            s.scale = glm::mix(s.scale, glm::vec3(grain), rounding);
        }
        output[i] = s;
    });
}
