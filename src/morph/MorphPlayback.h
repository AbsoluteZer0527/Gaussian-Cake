#pragma once
#include "RigidInterp.h"
#include "MorphBake.h"
#include "MorphDirector.h"

// Shared CPU deformation used by the desktop preview and offline exporter.
void EvaluateSharedMorph(const std::vector<glm::vec3>& start,
                         const std::vector<glm::vec3>& end,
                         const std::vector<float>& times, float sag,
                         const RigidInterp* rigid, std::vector<glm::vec3>& positions);
void ApplyGeometryStyle(const std::vector<glm::vec3>& start, const std::vector<glm::vec3>& end,
    const std::vector<unsigned>& indices, float progress, const MorphStyle& style,
    std::vector<glm::vec3>& positions);
std::vector<glm::vec3> MorphNormals(const std::vector<glm::vec3>& positions,
                                  const std::vector<unsigned>& indices);

struct MorphFrame {
    float time = 0;
    std::vector<glm::vec3> positions, normals;
};
struct MorphSamples {
    std::vector<unsigned> indices;
    std::vector<MorphFrame> frames;
};
struct MorphSampleOptions {
    int fps = 30;
    bool rigid = true;
    // Relative to the base mesh diagonal. Zero retains all sampled frames.
    float positionTolerance = 0.001f;
    float normalTolerance = 0.01f;
    float maxSettleSeconds = 5.0f;
    size_t maxBytes = 512u * 1024u * 1024u;
};
// A fresh director is owned by this call; the author's live playback is untouched.
MorphSamples SampleSharedMorph(const TrueMorphResult& baked, const MorphSegmentSpec& segment,
                               MorphDirector director, const MorphSampleOptions& options);
