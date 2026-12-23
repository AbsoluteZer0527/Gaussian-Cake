#include "SplatGenerator.h"
#include "MeshSampler.h"
#include "GeometryTools.h"
#include "SurfaceQuery.h"
#include <cmath>

// same gray as the triangle-morph meshes
glm::vec3 SplatGenerator::baseColor = glm::vec3(0.72f, 0.72f, 0.74f);

float SplatGenerator::BaseSigma(const std::vector<Triangle>& tris, int N) {
    if (N <= 0) return 0.01f;
    return std::sqrt(MeshSampler::TotalArea(tris) / (float)N);
}

glm::vec3 SplatGenerator::TriangleNormal(const Triangle& t) {
    glm::vec3 n = glm::cross(t.v1 - t.v0, t.v2 - t.v0);
    float len = glm::length(n);
    return (len > 1e-12f) ? n / len : glm::vec3(0.0f, 1.0f, 0.0f);
}

glm::quat SplatGenerator::TriangleFrame(const Triangle& t) {
    glm::vec3 n = TriangleNormal(t);

    //tangent = first edge, re-orthogonalized against the normal
    glm::vec3 t1 = t.v1 - t.v0;
    t1 -= n * glm::dot(n, t1);
    if (glm::length(t1) < 1e-12f) {
        //degenerate edge: pick any vector perpendicular to n
        t1 = (std::abs(n.x) < 0.9f) ? glm::vec3(1, 0, 0) : glm::vec3(0, 1, 0);
        t1 -= n * glm::dot(n, t1);
    }
    t1 = glm::normalize(t1);
    glm::vec3 t2 = glm::cross(n, t1);   // right-handed: t1 x t2 = n

    return glm::normalize(glm::quat_cast(glm::mat3(t1, t2, n)));
}

glm::vec3 SplatGenerator::ShadeNormal(const glm::vec3& n) {
    //matches shaders/shader.frag: ambient 0.2, white light, sqrt as cheap gamma
    const glm::vec3 lightDir = glm::normalize(glm::vec3(1.0f, 5.0f, 2.0f));
    float irradiance = 0.2f + std::abs(glm::dot(lightDir, n));
    return glm::sqrt(irradiance * baseColor);
}

glm::vec3 SplatGenerator::ShadeNormal(const glm::vec3& n, const glm::vec3& albedo) {
    // sqrt(irradiance * linear) = sqrt(irradiance) * display, for display = sqrt(linear)
    const glm::vec3 lightDir = glm::normalize(glm::vec3(1.0f, 5.0f, 2.0f));
    float irradiance = 0.2f + std::abs(glm::dot(lightDir, n));
    return glm::min(std::sqrt(irradiance) * albedo, glm::vec3(1.0f));
}

std::vector<Splat> SplatGenerator::FromTriangles(const std::vector<Triangle>& tris,
                                                 int N, float sizeMul, unsigned int seed) {
    MeshData mesh;
    mesh.tris = tris;
    return FromMesh(mesh, N, sizeMul, seed);
}

std::vector<Splat> SplatGenerator::FromMesh(const MeshData& mesh, int N, float sizeMul, unsigned int seed,
                                            float curvature, std::vector<SurfaceSample>* bindings) {
    if (bindings) bindings->clear();
    std::vector<Splat> result;
    const std::vector<Triangle>& tris = mesh.tris;
    if (tris.empty() || N <= 0) return result;

    std::vector<int> triIdx;
    std::vector<glm::vec3> bary;
    std::vector<float> density(tris.size(),1.f);
    float area=MeshSampler::TotalArea(tris),weightedArea=area;
    if(!std::isfinite(curvature)||curvature<0||curvature>10) throw std::invalid_argument("Invalid curvature sampling strength");
    if(curvature>0){
        IndexedMesh surface;MeshTopology::Build(tris,surface);auto c=GeometryTools::Curvature(surface);
        PointGrid grid;grid.Build(surface.verts,std::max(std::sqrt(area/std::max(size_t(1),surface.verts.size())),1e-5f));
        weightedArea=0;
        for(size_t f=0;f<tris.size();++f){float value=0;for(auto p:{tris[f].v0,tris[f].v1,tris[f].v2}){int i=grid.Nearest(p);if(i>=0)value+=c[i]/3;}
            density[f]=1+curvature*std::min(value,4.f);
            weightedArea+=.5f*glm::length(glm::cross(tris[f].v1-tris[f].v0,tris[f].v2-tris[f].v0))*density[f];}
    }
    auto pts = MeshSampler::Sample(tris, N, seed, triIdx, &bary, &density);

    float sigma = sizeMul * BaseSigma(tris, N);
    const bool coloured = mesh.HasAppearance();

    result.resize(pts.size());
    if (bindings) bindings->reserve(pts.size());
    for (size_t i = 0; i < pts.size(); ++i) {
        const Triangle& t = tris[triIdx[i]];
        Splat& s = result[i];
        s.mean    = pts[i];
        s.rot     = TriangleFrame(t);
        float localSigma=sigma*std::sqrt(weightedArea/std::max(area*density[triIdx[i]],1e-20f));
        s.scale   = glm::vec3(localSigma, localSigma, 0.05f * localSigma);  // flat disk
        const glm::vec3 albedo = coloured ? mesh.Albedo(triIdx[i], bary[i]) : glm::sqrt(baseColor);
        s.color   = coloured ? ShadeNormal(TriangleNormal(t), albedo) : ShadeNormal(TriangleNormal(t));
        if (bindings) bindings->push_back({triIdx[i], bary[i], albedo});
        s.opacity = 0.9f;
    }
    return result;
}
