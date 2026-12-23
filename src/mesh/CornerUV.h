#pragma once
#include "SurfaceColor.h"
// Where one template corner lands in A's and in B's texture.
struct CornerUV {
    glm::vec2 uvA{0.0f};
    glm::vec2 uvB{0.0f};
    glm::vec3 tintA{1.0f};   // what multiplies texture A there: vertex colour x material colour
    glm::vec3 tintB{1.0f};
    int matA = -1;           // A's textured material there; -1 = use the vertex colour instead
    int matB = -1;
};

// For every corner of the template (3 per triangle, in index order): its uv,
// tint and material on A, found at the closest point of A's surface to
// startPositions, and the same on B from endPositions. A triangle whose
// corners land on different materials or straddle a UV seam (its uvs spread
// far more than its size) gets -1 on that side, so it falls back to vertex
// colours there instead of smearing across the texture. With matching mesh
// order, use the original triangle's own UVs wherever possible, including seams.
std::vector<CornerUV> PullBackCorners(const std::vector<glm::vec3>& startPositions,
                                      const std::vector<glm::vec3>& endPositions,
                                      const std::vector<unsigned int>& indices,
                                      const SurfaceColor& colorA, const SurfaceColor& colorB,
                                      bool matchedByOrder = false);

