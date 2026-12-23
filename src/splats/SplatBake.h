#pragma once
#include "MorphBake.h"
#include "PlyLoader.h"
#include <memory>

struct HybridBake;

struct SplatBakeSettings {
    std::string pathA, pathB;
    int splatCount = 5000, sampleCount = 5000, mixtureK = 8;
    float sizeMul = 1.0f, sinkhornEps = 0.05f, posteriorTemp = 1.0f;
    float colorMatch = 0.0f;
    float curvatureSampling = 0.0f;
    PlyLoadOptions ply;
    bool heatWave = false;   // also compute the heat wave's delays (else EnsureSplatDelay does, if needed)
    bool hybrid = false;
    bool rigid = true;      // Hybrid mesh deformation
};

struct SplatBakeResult {
    bool ok = false;
    std::string status;
    std::vector<Splat> start, end;   // start[i] travels to end[i]
    std::vector<glm::vec3> smoothDisp;   // neighbour-averaged end - start
    std::vector<float> stretch;      // per splat: the OT map's extra size factor halfway (MidwayStretch)
    std::vector<float> delay;        // per splat: when the heat wave reaches it, in [0, 1] (empty: not computed)
    float waveCell = 0.0f;           // neighbour-search cell for HeatWaveDelay
    double detMin = 0.0, detMed = 0.0, detMax = 0.0;   // det J of the map over the splats
    std::vector<int> knn;            // kSplatNeighbors nearest A-neighbours per splat (-1 = none)
    std::vector<Splat> restA, restB; // full captures shown at rest (empty when nothing was dropped)
    size_t cleanedA = 0, cleanedB = 0; // splats each capture kept after cleaning (0 = a mesh)
    double ms = 0.0;
    double loadMs = 0.0;             // part of ms spent reading the files
    double meanMatchDist = 0.0;      // rms |T(a_i) - b_match(i)| after refinement
    double nearestBound  = 0.0;      // rms distance to the nearest b (no one-to-one)
    std::string pathA, pathB;        // what was baked, for RecordCleanedCount
    PlyLoadOptions ply;
    std::shared_ptr<const HybridBake> hybrid; // both mesh attachments in matched splat order
};

// These entry points are CPU-only and safe to call on background workers.
unsigned int SplatShapeSeed(const std::string& path);
SplatBakeResult RunSplatBake(const SplatBakeSettings& settings, const BakeProgress& progress = {});
std::vector<glm::vec3> SampleSplatSource(const std::string& path, const PlyLoadOptions& options, int count, unsigned seed);
std::vector<Splat> LoadSplatPreview(const std::string& path, const PlyLoadOptions& options, int maxCount, size_t& cleaned);
