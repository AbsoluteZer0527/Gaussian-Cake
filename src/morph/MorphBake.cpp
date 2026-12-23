#include "MorphBake.h"
#include "ModelFile.h"
#include "MeshSampler.h"
#include "SphereMap.h"
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <cstring>
#include <cstdio>

static double MsSince(std::chrono::steady_clock::time_point t) { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-t).count(); }
static const int kMaxTemplateFaces = 40000;

static float MinY(const std::vector<glm::vec3>& positions) {
    return std::min_element(positions.begin(), positions.end(),
        [](const glm::vec3& a, const glm::vec3& b) { return a.y < b.y; })->y;
}

float PlaceOnFloor(std::vector<glm::vec3>& positions, float floorY) {
    if (positions.empty()) return 0;
    float shift = floorY - MinY(positions);
    if (shift != 0) for (auto& p : positions) p.y += shift;
    return shift;
}

// Match and look up appearance in the original normalized space first. Align
// both poses before per-vertex timing, then remove any drift during playback.
static bool GroundSharedStep(const TrueMorphSettings& st, TrueMorphResult& res) {
    const auto& ref = st.groundReference;
    if (ref.empty() || ref == st.pathA) res.floorY = MinY(res.a.verts);
    else if (ref == st.pathB) res.floorY = MinY(res.b.verts);
    else {
        MeshData first;
        if (!ModelFile::LoadNormalized(ref, first) || first.tris.empty()) {
            res.status = "Cannot load the first key for ground alignment: " + ref;
            return false;
        }
        IndexedMesh mesh;
        MeshTopology::Build(first.tris, mesh);
        res.floorY = MinY(mesh.verts);
    }
    // The desktop swaps in the original meshes (including textured triangles)
    // at rest. Their bounds can differ slightly from the fitted template.
    auto placeOriginal = [&](IndexedMesh& mesh, MeshData& data) {
        float shift = PlaceOnFloor(mesh.verts, *res.floorY);
        for (auto& t : data.tris) {
            t.v0.y += shift;
            t.v1.y += shift;
            t.v2.y += shift;
        }
    };
    placeOriginal(res.a, res.dataA);
    placeOriginal(res.b, res.dataB);
    res.groundShift.x = PlaceOnFloor(res.sharedStart, *res.floorY);
    res.groundShift.y = PlaceOnFloor(res.sharedEnd, *res.floorY);
    return true;
}

// Load, normalize, weld, close small holes, orient outward.
// m: the cleaned, welded mesh the morph uses; data: the file as loaded, with its colours.
static bool LoadMorphMesh(const std::string& path, IndexedMesh& m, TopologyInfo& info, MeshData& data) {
    if (!ModelFile::LoadNormalized(path, data)) return false;
    MeshTopology::Build(data.tris, m);
    int filled = MeshTopology::FillSmallHoles(m, 40);
    // the signed volume in OrientOutward only means something once the winding agrees
    bool orientable = MeshTopology::OrientConsistently(m);
    MeshTopology::OrientOutward(m);
    info = MeshTopology::Analyze(m);
    info.orientable = orientable;
    std::cout << "[Morph] " << path << ": " << info.Describe();
    if (filled) std::cout << " (" << filled << " small holes filled)";
    std::cout << "\n";
    return true;
}

// Empty if the two meshes can share one topology, else the reason they can't.
static std::string TopologyMismatch(const TopologyInfo& a, const std::string& nameA,
                                    const TopologyInfo& b, const std::string& nameB) {
    const TopologyInfo* infos[2] = { &a, &b };
    const std::string*  names[2] = { &nameA, &nameB };
    for (int k = 0; k < 2; ++k) {
        if (infos[k]->parts != 1)
            return *names[k] + " has " + std::to_string(infos[k]->parts) + " parts";
        if (infos[k]->nonManifoldEdges > 0)
            return *names[k] + " has non-manifold edges";
        if (!infos[k]->orientable)
            return *names[k] + " is non-orientable";
    }
    if (a.genus != b.genus)
        return "different genus (" + std::to_string(a.genus) + " vs " + std::to_string(b.genus) + ")";
    if (a.euler != b.euler)
        return "different Euler characteristic (chi " + std::to_string(a.euler) + " vs " +
               std::to_string(b.euler) + ")";
    if (a.boundaryLoops != b.boundaryLoops)
        return "different number of holes (" + std::to_string(a.boundaryLoops) + " vs " +
               std::to_string(b.boundaryLoops) + ")";
    return "";
}

TrueMorphResult RunTrueMorphBake(const TrueMorphSettings& st, const BakeProgress& progress) {
    TrueMorphResult res;
    if(!std::isfinite(st.spectralWeight)||st.spectralWeight<0||st.spectralWeight>10){res.status="Invalid spectral matching strength";return res;}
    auto t0 = std::chrono::steady_clock::now();

    auto report = [&](int stage, int done, int total) { if (progress) progress(stage, done, total); };
    auto SetBakeStage = [&](int stage, int total) { report(stage, 0, total); };
    SetBakeStage(0, 2);
    TopologyInfo infoA, infoB;
    MeshData dataA, dataB;
    if (!LoadMorphMesh(st.pathA, res.a, infoA, dataA)) { res.status = "Cannot load mesh: " + st.pathA; return res; }
    report(0, 1, 2);
    if (!LoadMorphMesh(st.pathB, res.b, infoB, dataB)) { res.status = "Cannot load mesh: " + st.pathB; return res; }
    report(0, 2, 2);

    // Colours: every surface the morph shows takes them from the closest
    // point of the original meshes. Only if at least one of them has any.
    const bool colored = dataA.HasAppearance() || dataB.HasAppearance();
    SurfaceColor colorA, colorB;
    if (colored) {
        colorA.Build(dataA, st.fallbackColor);
        colorB.Build(dataB, st.fallbackColor);
        res.colorsA = colorA.At(res.a.verts);
        res.colorsB = colorB.At(res.b.verts);
    }
    if (dataA.HasAppearance()) res.dataA = std::move(dataA);
    if (dataB.HasAppearance()) res.dataB = std::move(dataB);
    std::string nameA = std::filesystem::u8path(st.pathA).filename().u8string();
    std::string nameB = std::filesystem::u8path(st.pathB).filename().u8string();

    std::string mismatch = TopologyMismatch(infoA, nameA, infoB, nameB);
    if (st.sharedOnly && !mismatch.empty()) {
        res.status = "Shared-topology export is unavailable: " + mismatch;
        return res;
    }
    res.shared = (st.method == MorphMethod::SharedTopology) ||
                 (st.method == MorphMethod::Auto && mismatch.empty());

    // Welding numbers positions on first encounter. Check every triangle
    // corner, so UV splits may differ but equal vertex counts alone never match.
    res.matchedByOrder = res.shared && st.matchOrder && mismatch.empty() &&
        st.pins.empty() && st.spectralWeight == 0 &&
        res.a.verts.size() == res.b.verts.size() && res.a.indices == res.b.indices;

    std::vector<Triangle> trisA, trisB;
    std::vector<glm::vec3> samplesA, samplesB;
    if (!res.matchedByOrder) {
        SetBakeStage(1, 1);   // aligning shapes
        trisA = MeshTopology::ToTriangles(res.a);
        trisB = MeshTopology::ToTriangles(res.b);
        samplesA = MeshSampler::Sample(trisA, st.sampleCount, st.seed);
        samplesB = MeshSampler::Sample(trisB, st.sampleCount, st.seed);
        res.gA.FitFromPoints(samplesA);
        res.gB.FitFromPoints(samplesB);
        res.map = OptimalTransport::Compute(res.gA, res.gB);
    }

    char buf[512];
    SetBakeStage(res.shared ? 2 : 3, 1);   // matching surfaces / building the distance field
    if (res.matchedByOrder) {
        res.sharedIndices = res.a.indices;
        res.sharedStart = res.a.verts;
        res.sharedEnd = res.b.verts;
        res.fitError = 0;
        res.inverted = 0;
        snprintf(buf, sizeof(buf), "Direct vertex match: all %d welded triangles match in order.", res.a.FaceCount());
    } else if (res.shared) {
        // The template is the mesh with more faces, unless it is too big to fit
        // quickly; then the smaller one is subdivided up to a similar size.
        bool templateIsA = res.a.FaceCount() >= res.b.FaceCount();
        if ((templateIsA ? res.a : res.b).FaceCount() > kMaxTemplateFaces)
            templateIsA = !templateIsA;
        const IndexedMesh& other = templateIsA ? res.b : res.a;

        IndexedMesh tmpl = templateIsA ? res.a : res.b;
        bool subdivided = false;
        while (tmpl.FaceCount() * 4 <= kMaxTemplateFaces && tmpl.FaceCount() < other.FaceCount()) {
            std::vector<Triangle> t = MeshTopology::ToTriangles(tmpl);
            MeshTopology::Subdivide(t, 1);
            MeshTopology::Build(t, tmpl);
            subdivided = true;
        }

        // Rough affine alignment by the Gaussian OT map, template -> target.
        // (The part-by-part mixture map was tried here: its seams between
        // parts make the template fold more, so the fit starts from the
        // smooth affine map and does the fine alignment itself.)
        OTMap toTarget = templateIsA ? res.map : OptimalTransport::Compute(res.gB, res.gA);
        std::vector<glm::vec3> aligned(tmpl.verts.size());
        for (size_t i = 0; i < aligned.size(); ++i)
            aligned[i] = OptimalTransport::Apply(toTarget, tmpl.verts[i]);

        if(st.spectralWeight>0 && (tmpl.verts.size()>2048 || other.verts.size()>2048)){res.status="Spectral matching requires at most 2048 vertices per mesh; simplify first";return res;}
        FitParams params;
        params.stiffnessScale = st.fitStiffness;
        params.cotanLaplacian = st.fitCotan;
        params.spectralWeight = st.spectralWeight;
        // Pins: the template vertex nearest the pin's end on the template's
        // shape must land on its other end (on the fitted shape)
        if (!st.pins.empty()) {
            PointGrid grid;
            grid.Build(tmpl.verts, 0.05f);
            SurfaceBVH onTarget;   // a pin's other end, snapped onto the target's surface
            onTarget.Build(templateIsA ? trisB : trisA);
            for (const MorphPin& pin : st.pins) {
                int v = grid.Nearest(templateIsA ? pin.onA : pin.onB);
                if (v >= 0) params.pins.push_back({ v, onTarget.Closest(templateIsA ? pin.onB : pin.onA).point });
            }
        }
        FitStats stats;
        std::vector<glm::vec3> fitted;
        // Fold-free matching: when both are closed genus-0 surfaces, match
        // them through the sphere (SphereMap) instead of pulling the template
        // onto the target, which folds where the shapes differ a lot.
        std::string matchNote;
        if (st.spectralWeight==0 && st.sphereMatch) {
            const std::vector<Triangle>& targetTris = templateIsA ? trisB : trisA;
            auto t1 = std::chrono::steady_clock::now();
            std::vector<glm::vec3> sT, sO;
            SphereStats ssT, ssO;
            bool ok = SphereMap::Compute(tmpl, sT, &ssT) && SphereMap::Compute(other, sO, &ssO);
            if (ok) {
                // turn the template's sphere to agree with the rough OT alignment:
                // where each (aligned) template vertex lands on the target, on its sphere
                SurfaceBVH bvhO;
                bvhO.Build(targetTris);
                std::vector<std::pair<glm::vec3, glm::vec3>> pairs;
                std::vector<float> weights;
                int stride = std::max(1, (int)tmpl.verts.size() / 2000);
                for (size_t i = 0; i < tmpl.verts.size(); i += stride) {
                    SurfaceBVH::Hit h = bvhO.Closest(aligned[i]);
                    if (h.tri < 0) continue;
                    unsigned a = other.indices[3 * h.tri], b = other.indices[3 * h.tri + 1], c = other.indices[3 * h.tri + 2];
                    glm::vec3 w = Barycentric(h.point, other.verts[a], other.verts[b], other.verts[c]);
                    pairs.push_back({ sT[i], glm::normalize(w.x * sO[a] + w.y * sO[b] + w.z * sO[c]) });
                    weights.push_back(1.0f);
                }
                float pinW = 0.1f * (float)pairs.size();   // a pin counts like a tenth of everything else
                for (const auto& pin : params.pins) {
                    pairs.push_back({ sT[pin.first], SphereMap::SpherePointOf(other, sO, pin.second) });
                    weights.push_back(pinW);
                }
                glm::mat3 R = SphereMap::Kabsch(pairs, weights);
                std::vector<glm::vec3> turned(sT.size());
                for (size_t i = 0; i < sT.size(); ++i) turned[i] = R * sT[i];
                // Pins: a Moebius map of the sphere takes up to 3 of them
                // exactly where they belong, and stays one-to-one (no folds)
                std::vector<glm::vec3> pinFrom, pinTo;
                for (size_t k = 0; k < params.pins.size() && k < 3; ++k) {
                    pinFrom.push_back(turned[params.pins[k].first]);
                    pinTo.push_back(SphereMap::SpherePointOf(other, sO, params.pins[k].second));
                }
                SphereMap::MoebiusFit(pinFrom, pinTo, turned);
                fitted = SphereMap::Transfer(turned, other, sO);
                // a 4th pin and beyond: a light, stiff fit from here that holds them all
                FitStats pinStats;
                if (params.pins.size() > 3) {
                    FitParams light = params;
                    light.stages = 3;
                    light.stiffnessEnd = 5.0f;
                    fitted = MeshFitter::Fit(tmpl, fitted, targetTris, light, &pinStats);
                } else {
                    float err = 0.0f;
                    for (const auto& pin : params.pins) err += glm::length(fitted[pin.first] - pin.second);
                    pinStats.pinError = params.pins.empty() ? 0.0f : err / params.pins.size();
                }
                stats.flipped  = MeshFitter::CountFlips(tmpl, aligned, fitted);
                stats.inverted = MeshFitter::CountInverted(tmpl, fitted, bvhO);
                stats.meanDist = params.pins.empty() ? 0.0f : pinStats.meanDist;
                stats.pinError = pinStats.pinError;
                stats.ms = MsSince(t1);
                char note[128];
                snprintf(note, sizeof(note), " Matched through the sphere (%d + %d flow steps).",
                         ssT.flowSteps, ssO.flowSteps);
                matchNote = note;
            } else {
                matchNote = " Sphere matching unavailable (not two closed genus-0 surfaces, or the sphere map folded): fitted instead.";
            }
        }
        if (fitted.empty())
            fitted = MeshFitter::Fit(tmpl, aligned, templateIsA ? trisB : trisA, params, &stats);
        res.folds    = stats.flipped;
        res.inverted = stats.inverted;
        res.fitError = stats.meanDist;
        res.fitMs    = stats.ms;

        res.sharedIndices = tmpl.indices;
        res.sharedStart   = templateIsA ? tmpl.verts : fitted;
        res.sharedEnd     = templateIsA ? fitted : tmpl.verts;

        char pinText[96] = "";
        if (!params.pins.empty())
            snprintf(pinText, sizeof(pinText), " %d pins (off by %.3f before the lock).",
                     (int)params.pins.size(), stats.pinError);
        snprintf(buf, sizeof(buf),
                 "Shared topology (OT fit): %s (%d tris%s) fitted onto %s in %.0f ms. "
                 "Mean error %.4f, %d folded tris.%s%s%s",   // folded = facing against the target
                 (templateIsA ? nameA : nameB).c_str(), tmpl.FaceCount(),
                 subdivided ? ", subdivided" : "", (templateIsA ? nameB : nameA).c_str(),
                 stats.ms, stats.meanDist, stats.inverted, pinText,
                 mismatch.empty() ? "" : " Warning: ", mismatch.c_str());
        strncat(buf, matchNote.c_str(), sizeof(buf) - strlen(buf) - 1);
    } else {
        res.piecewise = st.method == MorphMethod::Piecewise ||
                        (st.method == MorphMethod::Auto && !mismatch.empty());
        // Part-by-part alignment is only used by the distance field.
        MixtureOTMap mixAB;
        const bool useMixture = st.mixtureK > 1;
        if (useMixture) {
            GaussianMixture mA, mB;
            mA.Fit(samplesA, st.mixtureK);
            mB.Fit(samplesB, st.mixtureK);
            mixAB = OptimalTransport::ComputeMixture(mA, mB, st.sinkhornEps, st.posteriorTemp);
        }
        res.sdf.Build(trisA, trisB, res.map, st.sdfResolution,
                      colored ? &colorA : nullptr, colored ? &colorB : nullptr,
                      useMixture ? &mixAB : nullptr);
        std::vector<glm::vec3> probe(samplesA.begin(), samplesA.begin() + std::min<size_t>(samplesA.size(), 4000));
        float errAffine = res.sdf.AlignmentError(probe, true);
        float errUsed   = res.sdf.AlignmentError(probe, false);

        // Size the GPU buffers from a few CPU extractions, with room to spare
        size_t maxVerts = 0, maxIndices = 0;
        for (float t : { 0.0f, 0.5f, 1.0f }) {
            std::vector<glm::vec3> v;
            std::vector<unsigned int> idx;
            res.sdf.Extract(t, v, idx);
            maxVerts   = std::max(maxVerts, v.size());
            maxIndices = std::max(maxIndices, idx.size());
        }
        res.sdfVertCap  = (int)(2 * maxVerts + 1024);
        res.sdfIndexCap = (int)(2 * maxIndices + 6 * 1024);

        char align[160];
        if (useMixture)
            snprintf(align, sizeof(align), " Aligned by %d parts (%.0f%% strength, no folds): "
                     "A lands %.3f from B (one affine map: %.3f).",
                     st.mixtureK, 100.0f * res.sdf.warpStrength, errUsed, errAffine);
        else
            snprintf(align, sizeof(align), " Aligned by one affine map: A lands %.3f from B.", errAffine);
        snprintf(buf, sizeof(buf), "SDF morph (%d^3 grid) built in %.0f ms%s%s.%s",
                 st.sdfResolution, res.sdf.buildMs,
                 mismatch.empty() ? "" : ": ", mismatch.c_str(), align);

        if (res.piecewise) {
            // real meshes following the SDF surface, switching at topology events
            PiecewiseMorph::Params pp;
            pp.progress = [&](int phase, int done, int total) {
                int stage = phase == 0 ? 4 : 5;   // finding topology changes / fitting meshes
                report(stage, done, std::max(1, total));
            };
            pp.fit.stiffnessScale = st.fitStiffness;
            pp.fit.cotanLaplacian = st.fitCotan;
            // Each fit starts close (from the last keyframe), so fewer stiffness
            // stages, and it stays stiffer: following a surface, not finding it
            pp.fit.stages = 4;
            pp.fit.stiffnessEnd = 1.5f;
            pp.fit.relaxRounds = 3;
            pp.fit.constantWeights = true;   // each fit starts from the last keyframe: close
            res.piecewise = res.pieces.Build(res.sdf, res.a, res.b, res.colorsA, res.colorsB,
                                             colored ? &colorA : nullptr, colored ? &colorB : nullptr, pp);
            if (res.piecewise) {
                std::string ev;
                for (const PiecewiseEvent& e : res.pieces.events) {
                    char one[96];
                    if (e.what.empty()) snprintf(one, sizeof(one), " switch at t = %.2f (same topology)", e.t);
                    else snprintf(one, sizeof(one), " %s at t = %.2f;", e.what.c_str(), e.t);
                    ev += one;
                }
                std::string sdfPart = buf;
                snprintf(buf, sizeof(buf), "Piecewise: %d meshes (%d fits, %.0f ms):%s %s",
                         (int)res.pieces.segments.size(), res.pieces.fits, res.pieces.ms, ev.c_str(),
                         sdfPart.c_str());
            }
        }
    }
    res.status = buf;
    if (res.shared) {
        if (st.matchOrder && !res.matchedByOrder && mismatch.empty()) {
            if (!st.pins.empty()) res.status += " Pins require fitting.";
            else if (st.spectralWeight > 0) res.status += " Spectral matching requires fitting.";
            else res.status += " Welded triangle order differs.";
        }
        if (colored) {
            res.sharedColorStart = res.matchedByOrder ? res.colorsA : colorA.At(res.sharedStart);
            res.sharedColorEnd   = res.matchedByOrder ? res.colorsB : colorB.At(res.sharedEnd);
            bool textured = false;
            for (const MeshData* data : { &res.dataA, &res.dataB })
                for (const Material& m : data->materials)
                    if (m.texture) textured = true;
            if (textured)
                res.sharedCorners = PullBackCorners(res.sharedStart, res.sharedEnd, res.sharedIndices,
                                                    colorA, colorB, res.matchedByOrder);
        }
        if (st.groundBase) {
            if (!GroundSharedStep(st, res)) return res;
            res.status += " Base planted.";
        }
    } else if (st.groundBase) {
        res.status += " Grounding only applies to shared topology.";
    }
    if (!res.shared && !st.pins.empty())
        res.status += " Pins ignored: they only steer a shared-topology fit.";
    SetBakeStage(6, 1);   // done
    res.bakeMs = MsSince(t0);
    std::cout << "[Morph] " << res.status << " (bake " << (int)res.bakeMs << " ms)\n";
    res.ok = true;
    return res;
}

