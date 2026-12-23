#pragma once
#include "MorphTimeline.h"
#include "RigidInterp.h"
#include "SplatGenerator.h"
#include "OptimalTransport.h"
#include <memory>

struct SplatBakeResult;

// Each side has its own connectivity. The OT map drives the mesh vertices,
// while the one-to-one assignment tells each free splat which face to land on.
struct HybridSurface {
    std::vector<SurfaceSample> samples;
    std::vector<unsigned> indices; // same triangle order as the original MeshData
    std::vector<glm::vec3> rest, goal;
    RigidInterp rigid;

    void Build(const MeshData& mesh, const MixtureOTMap& map, bool useRigid);
};

struct HybridBake {
    HybridSurface source, target;
};

// Per-player scratch space. Seeking into free flight works without playing
// the source phase first. Only the two boundary poses need caching.
class HybridPlayback {
public:
    void Evaluate(const SplatBakeResult& bake, const MorphSegmentSpec& step,
                  const std::vector<float>& delays, bool areaPreserve, float progress,
                  std::vector<Splat>& output);

private:
    std::weak_ptr<const HybridBake> cached;
    float releaseTime = -1, landingTime = -1;
    std::vector<glm::vec3> release, landing, moving;
};
