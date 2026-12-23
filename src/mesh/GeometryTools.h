#pragma once
#include "MeshTopology.h"
#include <array>

namespace GeometryTools {
// Edge-path distance: intrinsic to mesh connectivity, an upper-bound approximation
// to continuous geodesics. Unreachable vertices have infinite distance.
std::vector<float> Distances(const IndexedMesh& mesh, const std::vector<unsigned>& seeds);
// Smooth prescribed tangent directions using parallel transport across normals.
// Zero constraints mean unconstrained. Singularities are allowed; never normalize zero.
std::vector<glm::vec3> TangentField(const IndexedMesh& mesh,
    const std::vector<glm::vec3>& constraints, int iterations = 40);
// Scale-invariant integrated mean-curvature magnitude per vertex.
std::vector<float> Curvature(const IndexedMesh& mesh);
// Area-normalized heat kernel signatures. Dense reference solver is deliberately
// bounded to 2048 vertices; larger meshes must be simplified before opting in.
std::vector<std::array<double, 8>> HeatSignature(const IndexedMesh& mesh);
double Volume(const std::vector<glm::vec3>& positions, const std::vector<unsigned>& indices);
// Per-component volume projection, only for closed oriented manifold meshes.
// Fails safely on invalid/collapsed geometry; does not claim collision prevention.
bool MatchVolume(std::vector<glm::vec3>& positions, const std::vector<glm::vec3>& a,
    const std::vector<glm::vec3>& b, const std::vector<unsigned>& indices, float t, float strength);
}
