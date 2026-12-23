#include "SplatBake.h"
#include "Parallel.h"
#include "MeshSampler.h"
#include "SplatGenerator.h"
#include "HybridMorph.h"
#include "GaussianMixture.h"
#include "OptimalTransport.h"
#include "SplatHeat.h"
#include "ModelFile.h"
#include "SurfaceQuery.h"
#include <filesystem>
#include <future>
#include <mutex>
#include <numeric>
#include <random>
#include <array>
#include <chrono>
#include <iostream>
#include <algorithm>
#include <cmath>
#include <unordered_map>
namespace {
constexpr int kSplatMax = 500000, kSplatNeighbors = 8;
constexpr double kWaveSigma = 0.6, kWaveSeedFraction = 0.02;
double MsSince(std::chrono::steady_clock::time_point t) { return std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count(); }
static bool IsCapture(const std::string& path) {
    return ModelFile::Extension(path)==".ply" && !PlyMeshLoader::IsMesh(path);
}

static glm::quat FrameFacing(glm::vec3 n, const glm::quat& ref) {
    glm::vec3 refZ = ref * glm::vec3(0, 0, 1);
    glm::vec3 refX = ref * glm::vec3(1, 0, 0);
    if (glm::dot(n, refZ) < 0.0f) n = -n;

    glm::vec3 t1 = refX - n * glm::dot(n, refX);
    if (glm::length(t1) < 1e-6f) {
        t1 = (std::abs(n.x) < 0.9f) ? glm::vec3(1, 0, 0) : glm::vec3(0, 1, 0);
        t1 -= n * glm::dot(n, t1);
    }
    t1 = glm::normalize(t1);
    glm::vec3 t2 = glm::cross(n, t1);
    return glm::normalize(glm::quat_cast(glm::mat3(t1, t2, n)));
}

// Per-shape work that doesn't depend on the other shape, kept between bakes.
// A shape is a mesh (.obj -> tris) or a capture (.ply -> splats).
// The bake and the capture preview both run on workers and share it, so each
// holds g_meshCacheMutex while it uses the cache.
struct SplatMeshCache {
    MeshData              mesh;          // meshes
    std::vector<Splat>    splats;        // captures
    bool  capture  = false;
    float cropUsed = -1.0f;              // plyOptions the splats were loaded with
    int   upUsed   = -1;
    int mixK = -1, mixSamples = -1;      // settings the mixture was fit with
    GaussianMixture mix;
    std::filesystem::file_time_type modified{};
    uintmax_t bytes = 0;
};
static std::unordered_map<std::string, SplatMeshCache> g_meshCache;
static std::mutex g_meshCacheMutex;

static SplatMeshCache* GetMeshCache(const std::string& path, const PlyLoadOptions& ply) {
    SplatMeshCache& c = g_meshCache[path];   // an empty entry the first time
    std::error_code ec;
    auto modified = std::filesystem::last_write_time(std::filesystem::u8path(path), ec);
    auto bytes = ec ? 0 : std::filesystem::file_size(std::filesystem::u8path(path), ec);
    if (ec) { g_meshCache.erase(path); return nullptr; }
    if (c.modified != modified || c.bytes != bytes) c = SplatMeshCache();
    c.modified = modified; c.bytes = bytes;
    if (IsCapture(path)) {
        if (c.capture && c.cropUsed == ply.cropRadius && c.upUsed == (int)ply.up) return &c;
        c = SplatMeshCache();                // new crop or up axis: reload everything
        c.capture = true;
        c.modified = modified; c.bytes = bytes;
        if (!PlyLoader::Load(path, c.splats, ply)) {
            g_meshCache.erase(path);
            return nullptr;
        }
        c.cropUsed = ply.cropRadius;
        c.upUsed   = (int)ply.up;
        return &c;
    }
    if (c.mesh.tris.empty() && !ModelFile::LoadNormalized(path, c.mesh)) {
        g_meshCache.erase(path);
        return nullptr;
    }
    return &c;
}

// How much of the shape a capture splat stands for: opacity x footprint.
static float SplatWeight(const Splat& s) {
    return s.opacity * s.scale.x * s.scale.y;
}

// Points spread over a capture the way MeshSampler spreads them over a mesh:
// pick splats in proportion to their weight, then a random point inside each
// picked splat's Gaussian.
static std::vector<glm::vec3> SampleSplats(const std::vector<Splat>& splats, int count,
                                           unsigned int seed) {
    std::vector<double> w(splats.size());
    for (size_t i = 0; i < splats.size(); ++i) w[i] = SplatWeight(splats[i]);
    std::discrete_distribution<size_t> pick(w.begin(), w.end());
    std::normal_distribution<float> gauss(0.0f, 1.0f);
    std::mt19937 rng(seed);

    std::vector<glm::vec3> pts(count);
    for (glm::vec3& p : pts) {
        const Splat& s = splats[pick(rng)];
        glm::vec3 local(gauss(rng), gauss(rng), gauss(rng));
        p = s.mean + s.rot * (s.scale * local);
    }
    return pts;
}

// n of a capture's m splats, without replacement, in proportion to their
// weight (weighted reservoir sampling: the n smallest -log(u) / w win). The
// kept splats widen by sqrt(m / n), so n of them still cover what m did, but
// at most 2x: captures are many splats thick, so they keep covering anyway,
// and wider splats only blur.
static std::vector<Splat> SubsampleSplats(const std::vector<Splat>& splats, int n,
                                          float sizeMul, unsigned int seed) {
    const size_t m = splats.size();
    std::vector<int> order(m);
    std::iota(order.begin(), order.end(), 0);
    if ((size_t)n < m) {
        std::mt19937 rng(seed);
        std::uniform_real_distribution<float> uni(1e-7f, 1.0f);
        std::vector<float> key(m);
        for (size_t i = 0; i < m; ++i)
            key[i] = -std::log(uni(rng)) / std::max(SplatWeight(splats[i]), 1e-12f);
        std::nth_element(order.begin(), order.begin() + n, order.end(),
                         [&](int a, int b) { return key[a] < key[b]; });
        order.resize(n);
    }

    float widen = std::min(std::sqrt((float)m / (float)order.size()), 2.0f);
    std::vector<Splat> out(order.size());
    for (size_t k = 0; k < order.size(); ++k) {
        Splat s = splats[order[k]];
        s.scale *= sizeMul * glm::vec3(widen, widen, 1.0f);   // z is the thin axis
        out[k] = s;
    }
    return out;
}

// The n splats a shape brings to the bake.
static std::vector<Splat> BakeSplats(const SplatMeshCache& c, int n, float sizeMul, unsigned int seed,
                                     float curvature, std::vector<SurfaceSample>* bindings) {
    return c.capture ? SubsampleSplats(c.splats, n, sizeMul, seed)
                     : SplatGenerator::FromMesh(c.mesh, n, sizeMul, seed, curvature, bindings);
}

// Typical splat radius among the n baked splats; sets the neighbour-search cell size.
static float SplatRadius(const SplatMeshCache& c, const std::vector<Splat>& splats, float sizeMul) {
    if (!c.capture) return sizeMul * SplatGenerator::BaseSigma(c.mesh.tris, (int)splats.size());
    std::vector<float> r(splats.size());
    for (size_t i = 0; i < splats.size(); ++i) r[i] = std::sqrt(splats[i].scale.x * splats[i].scale.y);
    std::nth_element(r.begin(), r.begin() + r.size() / 2, r.end());
    return r[r.size() / 2];
}

static void EnsureMixture(SplatMeshCache& c, int K, int samples) {
    if (c.mixK == K && c.mixSamples == samples) return;
    c.mix.Fit(c.capture ? SampleSplats(c.splats, samples, 7u) : MeshSampler::Sample(c.mesh.tris, samples), K);
    c.mixK = K;
    c.mixSamples = samples;
}

// Run f(a) and f(b) on two threads, or once if a and b are the same mesh
// (they share one cache entry, so building it twice in parallel would race).
template <typename F>
static void ForBoth(SplatMeshCache& a, SplatMeshCache& b, F f) {
    if (&a == &b) { f(a); return; }
    auto job = std::async(std::launch::async, [&] { f(b); });
    f(a);
    job.get();
}

// Total squared distance of a matching y[i] -> b[perm[i]].
static double MatchCost(const std::vector<glm::vec3>& y, const std::vector<glm::vec3>& b,
                        const std::vector<int>& perm) {
    return ParallelSum((int)y.size(), [&](int i) { return (double)Dist2(y[i], b[perm[i]]); });
}

// A point as the matching sees it: position, then colour times the colour
// weight. With weight 0 the colour axes are flat and never split on, so the
// matching is purely by position.
using MatchPoint = std::array<float, 6>;

static std::vector<MatchPoint> MatchPoints(const std::vector<glm::vec3>& pos,
                                           const std::vector<glm::vec3>& color) {
    std::vector<MatchPoint> pts(pos.size());
    for (size_t i = 0; i < pos.size(); ++i)
        pts[i] = { pos[i].x, pos[i].y, pos[i].z, color[i].x, color[i].y, color[i].z };
    return pts;
}

// One-to-one matching by recursive median splits: split both point sets at
// their median along the longest axis of the region, so each half of y gets
// the same number of b points, and recurse. Small leaves are matched by
// sorting along their longest axis (exact in 1D). Every b is used once.
static void SplitMatch(const std::vector<MatchPoint>& y, const std::vector<MatchPoint>& b,
                       int* iy, int* ib, int n, std::vector<int>& perm, int depth) {
    MatchPoint lo, hi;
    lo.fill(1e30f);
    hi.fill(-1e30f);
    for (int k = 0; k < n; ++k)
        for (int d = 0; d < 6; ++d) {
            lo[d] = std::min({ lo[d], y[iy[k]][d], b[ib[k]][d] });
            hi[d] = std::max({ hi[d], y[iy[k]][d], b[ib[k]][d] });
        }
    int axis = 0;
    for (int d = 1; d < 6; ++d)
        if (hi[d] - lo[d] > hi[axis] - lo[axis]) axis = d;

    if (n <= 16) {
        std::sort(iy, iy + n, [&](int a, int c) { return y[a][axis] < y[c][axis]; });
        std::sort(ib, ib + n, [&](int a, int c) { return b[a][axis] < b[c][axis]; });
        for (int k = 0; k < n; ++k) perm[iy[k]] = ib[k];

        return;
    }

    int mid = n / 2;
    std::nth_element(iy, iy + mid, iy + n, [&](int a, int c) { return y[a][axis] < y[c][axis]; });
    std::nth_element(ib, ib + mid, ib + n, [&](int a, int c) { return b[a][axis] < b[c][axis]; });

    if (depth < 4) {   // top levels run in parallel
        auto job = std::async(std::launch::async, [&] {
            SplitMatch(y, b, iy, ib, mid, perm, depth + 1);
        });
        SplitMatch(y, b, iy + mid, ib + mid, n - mid, perm, depth + 1);
        job.get();
    } else {
        SplitMatch(y, b, iy, ib, mid, perm, depth + 1);
        SplitMatch(y, b, iy + mid, ib + mid, n - mid, perm, depth + 1);
    }
}

static std::vector<int> MedianSplitMatch(const std::vector<MatchPoint>& y,
                                         const std::vector<MatchPoint>& b) {
    const int n = (int)y.size();
    std::vector<int> iy(n), ib(n), perm(n);
    std::iota(iy.begin(), iy.end(), 0);
    std::iota(ib.begin(), ib.end(), 0);
    SplitMatch(y, b, iy.data(), ib.data(), n, perm, 0);
    return perm;
}

// Local improvement: for each i, try swapping partners with the owners of
// nearby b points; keep a swap when it lowers the total cost, squared
// distance plus squared (weighted) colour difference. Candidates come from
// the positions; yc / bc are the weighted colours (zero = position only).
// Returns the number of passes run.
static int RefineMatch(const std::vector<glm::vec3>& y, const std::vector<glm::vec3>& b,
                       const std::vector<glm::vec3>& yc, const std::vector<glm::vec3>& bc,
                       std::vector<int>& perm, float cellSize, int maxPasses) {
    const int n = (int)y.size();
    PointGrid grid;
    grid.Build(b, cellSize);

    std::vector<int> owner(n);
    for (int i = 0; i < n; ++i) owner[perm[i]] = i;

    int pass = 0;
    for (; pass < maxPasses; ++pass) {
        int swaps = 0;
        for (int i = 0; i < n; ++i) {
            grid.ForEachNear(y[i], [&](int j2) {   // candidate b point
                int i2 = owner[j2];                // its current partner
                int j  = perm[i];
                if (i2 == i) return;
                auto cost = [&](int a, int bi) { return Dist2(y[a], b[bi]) + Dist2(yc[a], bc[bi]); };
                float before = cost(i, j)  + cost(i2, j2);
                float after  = cost(i, j2) + cost(i2, j);
                if (after < before - 1e-12f) {
                    perm[i] = j2;  perm[i2] = j;
                    owner[j2] = i; owner[j] = i2;
                    ++swaps;
                }
            });
        }

        if (swaps == 0) { ++pass; break; }
    }
    return pass;
}

// How much the OT path stretches a splat's surface patch halfway, beyond what
// the log-lerp of its end sizes already does. Under a linear map M the patch
// spanned by unit tangents t1, t2 gets area |M t1 x M t2|: the area 2-form
// pulled back by M, i.e. the wedge of the pushed tangents. Along the path
// M_t = (1 - t) I + t J that area is a(t), with a(0) = 1. The log-lerp of the
// end sizes already reaches sqrt(a(1)) halfway, so the extra linear size is
//   s = sqrt(a(1/2) / sqrt(a(1)))
// Clamped to [0.5, 2] so one badly stretched splat can't blow up.
static float MidwayStretch(const glm::quat& rot, const Eigen::Matrix3d& J) {
    glm::vec3 t1 = rot * glm::vec3(1, 0, 0);
    glm::vec3 t2 = rot * glm::vec3(0, 1, 0);
    Eigen::Vector3d u(t1.x, t1.y, t1.z);
    Eigen::Vector3d v(t2.x, t2.y, t2.z);
    Eigen::Matrix3d Mhalf = 0.5 * (Eigen::Matrix3d::Identity() + J);
    double aHalf = (Mhalf * u).cross(Mhalf * v).norm();
    double aEnd  = (J * u).cross(J * v).norm();
    if (aEnd < 1e-12) return 1.0f;
    double s = std::sqrt(aHalf / std::sqrt(aEnd));
    return (float)std::clamp(s, 0.5, 2.0);
}

} // namespace

// A shape's own random seed for turning it into splats (stable per file).
unsigned int SplatShapeSeed(const std::string& path) {
    unsigned int h = 2166136261u;
    for (char c : std::filesystem::u8path(path).filename().u8string()) h = (h ^ (unsigned char)c) * 16777619u;
    return 42u + h % 100000u;
}

SplatBakeResult RunSplatBake(const SplatBakeSettings& st, const BakeProgress& progress) {
    int currentStage=0,currentTotal=1;
    auto SetBakeStage = [&](int stage, int total) { currentStage=stage;currentTotal=total;if(progress)progress(stage,0,total); };
    auto Done = [&](int done) { if(progress)progress(currentStage,done,currentTotal); };
    SplatBakeResult res;
    res.pathA = st.pathA;
    res.pathB = st.pathB;
    res.ply   = st.ply;
    if (!std::isfinite(st.curvatureSampling)||st.curvatureSampling<0||st.curvatureSampling>10 || st.splatCount < 1 || st.splatCount > kSplatMax || st.sampleCount < 4 || st.sampleCount > 1000000 ||
        st.mixtureK < 1 || st.mixtureK > 128 || st.mixtureK > st.sampleCount ||
        !std::isfinite(st.sizeMul) || st.sizeMul <= 0 || !std::isfinite(st.sinkhornEps) || st.sinkhornEps <= 0 ||
        !std::isfinite(st.posteriorTemp) || st.posteriorTemp <= 0 || !std::isfinite(st.colorMatch) || st.colorMatch < 0 ||
        !std::isfinite(st.ply.cropRadius) || st.ply.cropRadius <= 0 || int(st.ply.up)<0 || int(st.ply.up)>3) {
        res.status = "Invalid splat bake settings"; return res;
    }
    auto t0 = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(g_meshCacheMutex);   // A and B live in the shared cache

    SetBakeStage(0, 2);
    SplatMeshCache* A = GetMeshCache(st.pathA, st.ply);
    Done(1);
    SplatMeshCache* B = GetMeshCache(st.pathB, st.ply);
    Done(2);
    res.loadMs = MsSince(t0);
    if (!A || !B) { res.status = "Could not load splat source assets"; return res; }
    if (st.hybrid && (A->capture || B->capture)) {
        res.status = "Hybrid requires two triangle meshes. Use Splats for captures.";
        return res;
    }
    if (A->capture) res.cleanedA = A->splats.size();
    if (B->capture) res.cleanedB = B->splats.size();

    // Same count on both shapes (a capture can't give more splats than it has);
    // each shape sizes its own splats, so both ends are fully covered.
    int count = st.splatCount;
    if (A->capture) count = std::min(count, (int)A->splats.size());
    if (B->capture) count = std::min(count, (int)B->splats.size());
    if (count < 1) { res.status = "No splats remain after capture cleaning"; return res; }
    // Seeds belong to the shape, not to its role: a shape between two steps
    // of a timeline is the same splats at the end of one and the start of the
    // next, so the steps join without a pop
    auto hybrid = st.hybrid ? std::make_shared<HybridBake>() : nullptr;
    std::vector<SurfaceSample> targets;
    auto splatsA = BakeSplats(*A, count, st.sizeMul, SplatShapeSeed(st.pathA), st.curvatureSampling,
                              hybrid ? &hybrid->source.samples : nullptr);
    auto splatsB = BakeSplats(*B, count, st.sizeMul, SplatShapeSeed(st.pathB), st.curvatureSampling,
                              hybrid ? &targets : nullptr);
    const int n = (int)std::min(splatsA.size(), splatsB.size());
    if (n < 1) { res.status="Source has no sampleable surface"; return res; }
    splatsA.resize(n);
    splatsB.resize(n);
    const float radiusA = SplatRadius(*A, splatsA, st.sizeMul);
    const float radiusB = SplatRadius(*B, splatsB, st.sizeMul);

    // A capture that lost splats to the subsample is shown in full at rest
    // (up to kSplatMax, the most the GPU path is built for)
    auto fullCapture = [&](const SplatMeshCache& c, unsigned int seed) {
        std::vector<Splat> full;
        if (!c.capture || c.splats.size() <= (size_t)n) return full;
        if (c.splats.size() > (size_t)kSplatMax) return SubsampleSplats(c.splats, kSplatMax, st.sizeMul, seed);
        full = c.splats;
        for (Splat& s : full) s.scale *= st.sizeMul;
        return full;
    };
    res.restA = fullCapture(*A, SplatShapeSeed(st.pathA) + 1u);
    res.restB = fullCapture(*B, SplatShapeSeed(st.pathB) + 1u);

    // Mixture fit on surface samples; K = 1 reproduces the original single map
    SetBakeStage(1, 1);
    ForBoth(*A, *B, [&](SplatMeshCache& c) { EnsureMixture(c, st.mixtureK, st.sampleCount); });
    Done(1);

    SetBakeStage(2, 1);
    MixtureOTMap map = OptimalTransport::ComputeMixture(A->mix, B->mix, st.sinkhornEps, st.posteriorTemp);
    if (hybrid) {
        hybrid->source.Build(A->mesh, map, st.rigid);
        auto reverse = OptimalTransport::ComputeMixture(B->mix, A->mix, st.sinkhornEps, st.posteriorTemp);
        hybrid->target.Build(B->mesh, reverse, st.rigid);
        hybrid->target.samples.resize(n);
    }
    Done(1);

    // Coarse: the mixture map sends each A splat roughly where its part of A
    // should go on B (keeps "which part goes where").
    SetBakeStage(3, n);
    std::vector<glm::vec3> y(n), bPos(n);
    std::vector<double> detJ(n);
    res.stretch.resize(n);
    {
        ParallelFor(n, [&](int i) {
            Eigen::Matrix3d J;
            OptimalTransport::ApplyMixture(map, splatsA[i].mean, y[i], J);
            bPos[i] = splatsB[i].mean;
            detJ[i] = J.determinant();   // volume form ratio: the Monge-Ampere factor
            res.stretch[i] = MidwayStretch(splatsA[i].rot, J);
        });

    }
    if (n > 0) {
        std::vector<double> d = detJ;
        std::sort(d.begin(), d.end());
        res.detMin = d.front();
        res.detMed = d[d.size() / 2];
        res.detMax = d.back();
    }
    // K = 1: one Gaussian map, so det J must equal sqrt(det Sigma_B / det Sigma_A)
    if (st.mixtureK == 1 && !map.maps.empty()) {
        double expect = std::sqrt(B->mix.components[0].covariance.determinant() /
                                  A->mix.components[0].covariance.determinant());
        std::cout << "[Splats] det J " << res.detMed << " vs closed form sqrt(det SB / det SA) "
                  << expect << "\n";
    }

    // Fine: one-to-one matching of the mapped points to B's splats
    const int maxPasses = 20;
    SetBakeStage(4, n + maxPasses);
    // Colour-aware: a colour difference of 1 (one full channel) costs as much
    // as colorMatch * kColorUnits of distance (the shapes span about 2 units)
    const float kColorUnits = 0.5f;
    const float colorWeight = st.colorMatch * kColorUnits;
    std::vector<glm::vec3> yColor(n), bColor(n);
    for (int i = 0; i < n; ++i) {
        yColor[i] = colorWeight * splatsA[i].color;
        bColor[i] = colorWeight * splatsB[i].color;
    }
    std::vector<int> perm = MedianSplitMatch(MatchPoints(y, yColor), MatchPoints(bPos, bColor));
    Done(n);
    double splitCost = MatchCost(y, bPos, perm);

    float cell = 2.0f * radiusB;
    int passes = RefineMatch(y, bPos, yColor, bColor, perm, cell, maxPasses);
    Done(n+passes);
    double refinedCost = MatchCost(y, bPos, perm);
    res.meanMatchDist = std::sqrt(refinedCost / n);

    // Lower bound for reference: every mapped point to its nearest b point,
    // ignoring the one-to-one constraint.
    {
        PointGrid g;
        g.Build(bPos, cell);
        double nn = ParallelSum(n, [&](int i) { return (double)Dist2(y[i], bPos[g.Nearest(y[i])]); });
        res.nearestBound = std::sqrt(nn / n);
    }

    // Keyframes: start = A's real splats, end = the matched B splat, with its
    // disk frame turned to stay close to the start frame (less spinning).
    res.start = std::move(splatsA);
    res.end.resize(n);
    for (int i = 0; i < n; ++i) {
        Splat e = splatsB[perm[i]];
        if (hybrid) hybrid->target.samples[i] = targets[perm[i]];
        e.rot = FrameFacing(e.rot * glm::vec3(0, 0, 1), res.start[i].rot);
        res.end[i] = e;
    }
    res.hybrid = std::move(hybrid);

    // Cohesion: smooth each splat's displacement over A by heat flow (DEC:
    // *0 du/dt = -d0^T *1 d0 u on the splats' neighbour graph), one implicit
    // step. At runtime splats travel along this smooth field first, so
    // neighbours move together as chunks, and only add their own correction
    // near the end, so the endpoints stay exact. The heat time sets the chunk
    // size in distance, so it's the same at every splat count (repeated
    // neighbour averaging reached a fixed number of neighbours instead, so
    // chunks shrank as the count grew).
    const int kNN = kSplatNeighbors;
    const double kChunkSigma = 0.07;   // chunk size (the shapes span about 2 units)
    SetBakeStage(5, 3);
    std::vector<glm::vec3> aPos(n);
    for (int i = 0; i < n; ++i) aPos[i] = res.start[i].mean;
    res.knn = NearestNeighbors(aPos, kNN, 2.0f * radiusA);
    Done(1);

    std::vector<glm::vec3> disp(n);
    for (int i = 0; i < n; ++i) disp[i] = res.end[i].mean - res.start[i].mean;
    {
        Eigen::SparseMatrix<double> L;
        Eigen::VectorXd mass;
        SplatGraphLaplacian(aPos, res.knn, kNN, L, mass);
        Eigen::MatrixXd d(n, 3);
        for (int i = 0; i < n; ++i) d.row(i) = Eigen::RowVector3d(disp[i].x, disp[i].y, disp[i].z);
        Eigen::MatrixXd smooth = HeatStep(L, mass, d, 0.5 * kChunkSigma * kChunkSigma);
        res.smoothDisp.resize(n);
        for (int i = 0; i < n; ++i)
            res.smoothDisp[i] = glm::vec3((float)smooth(i, 0), (float)smooth(i, 1), (float)smooth(i, 2));
    }


    // Heat wave: when heat spreading from A's lowest splats (the pan) reaches
    // each splat. Only needed when the Heat Wave slider is above 0.
    res.waveCell = 2.0f * radiusA;
    Done(2);
    if (st.heatWave) res.delay = HeatWaveDelay(aPos, res.waveCell, kWaveSigma, kWaveSeedFraction);
    Done(3);

    // How differently neighbours move: mean |d_i - d_j| over neighbour pairs
    auto neighborSpread = [&](const std::vector<glm::vec3>& d) {
        return ParallelSum(n, [&](int i) {
                double s = 0.0;
                for (int k = 0; k < kNN; ++k) {
                    int j = res.knn[(size_t)i * kNN + k];
                    if (j >= 0) s += glm::length(d[i] - d[j]);
                }
                return s;
            }) / ((double)n * kNN);
    };
    double rawSpread = neighborSpread(disp), smoothSpread = neighborSpread(res.smoothDisp);

    SetBakeStage(6, 1);
    res.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::cout << "[Splats] matching: split cost " << splitCost << " -> refined " << refinedCost
              << " (" << passes << " passes), rms dist " << res.meanMatchDist
              << " vs nearest-point bound " << res.nearestBound << "\n";
    std::cout << "[Splats] neighbour displacement spread: raw " << rawSpread
              << " -> smoothed " << smoothSpread << "\n";
    std::cout << "[Splats] map volume ratio det J: min " << res.detMin << ", median " << res.detMed
              << ", max " << res.detMax << "\n";
    res.ok = true;
    Done(1);
    return res;
}


std::vector<glm::vec3> SampleSplatSource(const std::string& path, const PlyLoadOptions& options, int count, unsigned seed) {
    std::lock_guard<std::mutex> lock(g_meshCacheMutex);
    auto* c = GetMeshCache(path, options);
    if (!c || c->splats.empty() || count <= 0) return {};
    return SampleSplats(c->splats,count,seed);
}
std::vector<Splat> LoadSplatPreview(const std::string& path, const PlyLoadOptions& options, int maxCount, size_t& cleaned) {
    std::lock_guard<std::mutex> lock(g_meshCacheMutex);
    cleaned = 0;
    auto* c = GetMeshCache(path, options);
    if (!c || maxCount <= 0) return {};
    cleaned = c->splats.size();
    return cleaned > size_t(maxCount) ? SubsampleSplats(c->splats,maxCount,1.0f,42u) : c->splats;
}
