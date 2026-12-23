#include "CornerUV.h"
#include "Parallel.h"
#include <algorithm>
// ---- Bake: where each corner lands in each texture ----

namespace {

// One side's lookup for one corner
struct SideHit {
    glm::vec3 point{0.0f};   // closest point on the side's surface
    glm::vec2 uv{0.0f};
    glm::vec3 tint{1.0f};
    int material = -1;       // a textured material, or -1
};

SideHit SampleCorner(const MeshData& mesh, const Triangle& t, glm::vec3 point, glm::vec3 w) {
    SideHit out;
    out.point = point;
    out.uv    = w.x * t.uv0 + w.y * t.uv1 + w.z * t.uv2;
    out.tint  = w.x * t.c0 + w.y * t.c1 + w.z * t.c2;
    if (t.material >= 0 && t.material < (int)mesh.materials.size()) {
        const Material& m = mesh.materials[t.material];
        out.tint *= m.baseColor;
        if (m.texture) out.material = t.material;
    }
    return out;
}

float Longest(float a, float b, float c) { return std::max(a, std::max(b, c)); }

// Every corner's hit on one side, then the per-triangle checks
std::vector<SideHit> PullBackSide(const std::vector<glm::vec3>& pos,
                                  const std::vector<unsigned int>& indices,
                                  const SurfaceColor& color, bool matchedByOrder) {
    const int corners = (int)indices.size();
    const int faces = corners / 3;
    std::vector<SideHit> hits(corners);
    const MeshData& mesh = color.Mesh();
    if (matchedByOrder && mesh.tris.size() == size_t(faces)) {
        // Winding repair can permute corners. If welding or hole repair
        // changed the source faces, fall through to the usual projection.
        int c = 0;
        for (; c < corners; ++c) {
            const Triangle& t = mesh.tris[c / 3];
            glm::vec3 p = pos[indices[c]];
            glm::vec3 w(p == t.v0, p == t.v1, p == t.v2);
            if (w.x + w.y + w.z != 1) break;
            hits[c] = SampleCorner(mesh, t, p, w);
        }
        if (c == corners) return hits;
    }
    ParallelFor(corners, [&](int c) {
        auto hit = color.Closest(pos[indices[c]]);
        if (hit.tri < 0) { hits[c] = SideHit{}; return; }
        const Triangle& t = mesh.tris[hit.tri];
        hits[c] = SampleCorner(mesh, t, hit.point, Barycentric(hit.point, t.v0, t.v1, t.v2));
    });

    // How stretched each triangle is in uv: its longest uv edge over its longest
    // edge on the surface. Inside one texture island that's about the same
    // everywhere; a triangle across a seam reaches over to another island, so
    // its uv edges are far longer than usual.
    std::vector<float> stretch(faces, -1.0f);
    for (int f = 0; f < faces; ++f) {
        const SideHit& h0 = hits[3 * f + 0];
        const SideHit& h1 = hits[3 * f + 1];
        const SideHit& h2 = hits[3 * f + 2];
        float uvLen = Longest(glm::length(h1.uv - h0.uv), glm::length(h2.uv - h1.uv), glm::length(h0.uv - h2.uv));
        float len   = Longest(glm::length(h1.point - h0.point), glm::length(h2.point - h1.point),
                              glm::length(h0.point - h2.point));
        if (len > 1e-6f) stretch[f] = uvLen / len;
    }
    std::vector<float> valid;
    for (float s : stretch) {
        if (s >= 0.0f) valid.push_back(s);
    }
    float typical = 0.0f;
    if (!valid.empty()) {
        std::nth_element(valid.begin(), valid.begin() + valid.size() / 2, valid.end());
        typical = valid[valid.size() / 2];
    }

    // Untextured on this side if its corners use different materials, or a
    // corner has none, or it straddles a seam
    const float kSeamStretch = 4.0f;
    for (int f = 0; f < faces; ++f) {
        int m0 = hits[3 * f + 0].material;
        int m1 = hits[3 * f + 1].material;
        int m2 = hits[3 * f + 2].material;
        bool mixed = m0 < 0 || m0 != m1 || m0 != m2;
        bool seam  = typical > 0.0f && stretch[f] > kSeamStretch * typical;
        if (mixed || seam) {
            for (int k = 0; k < 3; ++k) hits[3 * f + k].material = -1;
        }
    }
    return hits;
}

}   // namespace

std::vector<CornerUV> PullBackCorners(const std::vector<glm::vec3>& startPositions,
                                      const std::vector<glm::vec3>& endPositions,
                                      const std::vector<unsigned int>& indices,
                                      const SurfaceColor& colorA, const SurfaceColor& colorB,
                                      bool matchedByOrder) {
    std::vector<SideHit> a = PullBackSide(startPositions, indices, colorA, matchedByOrder);
    std::vector<SideHit> b = PullBackSide(endPositions, indices, colorB, matchedByOrder);
    std::vector<CornerUV> out(indices.size());
    for (size_t c = 0; c < indices.size(); ++c) {
        out[c].uvA   = a[c].uv;
        out[c].tintA = a[c].tint;
        out[c].matA  = a[c].material;
        out[c].uvB   = b[c].uv;
        out[c].tintB = b[c].tint;
        out[c].matB  = b[c].material;
    }
    return out;
}

