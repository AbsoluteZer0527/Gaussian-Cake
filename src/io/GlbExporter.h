#pragma once
#include "Project.h"

struct GlbExportReport {
    size_t bytes = 0, vertices = 0, targets = 0;
    float duration = 0;
    std::vector<std::string> warnings;
};
// Uses one shared template throughout. Original endpoint mesh swaps and animated
// appearance are not representable in this portable profile.
GlbExportReport ExportGLB(const std::string& path, const TrueMorphResult& baked,
                         const MorphSamples& samples, float scale = 1,
                         glm::vec3 fallbackDisplayColor = glm::vec3(0.85f));
GlbExportReport ExportProjectGLB(const MorphProject& project, size_t segment,
                                const std::string& path, const BakeProgress& progress = {});
