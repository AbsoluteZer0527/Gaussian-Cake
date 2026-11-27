#pragma once
#include "Project.h"
#include <cstdint>

struct SplatExportReport {
    uint32_t splats = 0, frames = 0;
    uint64_t bytes = 0;
    float duration = 0;
    std::vector<std::string> warnings;
};

// GCSPLAT v1: little-endian, fixed identity, sampled camera-independent motion.
// One selected transition per file. No GPU or window is needed.
SplatExportReport ExportSplatAnimation(const std::string& path, const SplatBakeResult& bake,
    const MorphSegmentSpec& segment, MorphDirector director, int fps, float scale,
    bool areaPreserve = true, bool dcOnly = false, uint64_t maxBytes = 512ull*1024*1024);
SplatExportReport ExportProjectSplats(const MorphProject& project, size_t segment,
    const std::string& path, const BakeProgress& progress = {});
