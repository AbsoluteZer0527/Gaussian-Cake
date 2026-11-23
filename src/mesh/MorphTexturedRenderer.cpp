#include "MorphTexturedRenderer.h"
#include "Parallel.h"
#include "SurfaceQuery.h"

#include <glm/gtc/type_ptr.hpp>
#include <algorithm>
#include <cstddef>
#include <numeric>

// ---- Renderer ----

MorphTexturedRenderer::~MorphTexturedRenderer() { Release(); }

void MorphTexturedRenderer::Release() {
    if (vao) glDeleteVertexArrays(1, &vao);
    if (vbo) glDeleteBuffers(1, &vbo);
    if (vboTime) glDeleteBuffers(1, &vboTime);
    vao = vbo = vboTime = 0;
    cornerVertex.clear();
    uploaded.clear();
    positionsSet = false;
    hasVertexTimes = false;
    ranges.clear();
    texturesA.clear();
    texturesB.clear();
}

// One GL texture per material of `data` (0 = untextured)
static std::vector<GLuint> MaterialTextures(const MeshData& data, TextureCache& textures) {
    std::vector<GLuint> ids;
    for (const Material& m : data.materials) {
        ids.push_back(m.texture ? textures.Get(m.texture) : 0);
    }
    return ids;
}

// Area-weighted vertex normals (as MeshRenderer::ComputeNormals)
static std::vector<glm::vec3> VertexNormals(const std::vector<glm::vec3>& pos,
                                            const std::vector<unsigned int>& indices) {
    std::vector<glm::vec3> n(pos.size(), glm::vec3(0.0f));
    for (size_t t = 0; t + 2 < indices.size(); t += 3) {
        unsigned int i0 = indices[t];
        unsigned int i1 = indices[t + 1];
        unsigned int i2 = indices[t + 2];
        glm::vec3 faceN = glm::cross(pos[i1] - pos[i0], pos[i2] - pos[i0]);   // length = 2 x area
        n[i0] += faceN;
        n[i1] += faceN;
        n[i2] += faceN;
    }
    for (glm::vec3& v : n) {
        float len = glm::length(v);
        v = (len > 1e-20f) ? v / len : glm::vec3(0.0f, 1.0f, 0.0f);
    }
    return n;
}

void MorphTexturedRenderer::Initialize(const std::vector<glm::vec3>& startPositions,
                                       const std::vector<glm::vec3>& endPositions,
                                       const std::vector<unsigned int>& indices,
                                       const std::vector<glm::vec3>& startColors,
                                       const std::vector<glm::vec3>& endColors,
                                       const std::vector<CornerUV>& corners,
                                       const MeshData& dataA, const MeshData& dataB,
                                       TextureCache& textures) {
    Release();
    if (indices.empty() || corners.size() != indices.size()) return;
    texturesA = MaterialTextures(dataA, textures);
    texturesB = MaterialTextures(dataB, textures);

    std::vector<glm::vec3> normalsStart = VertexNormals(startPositions, indices);
    std::vector<glm::vec3> normalsEnd   = VertexNormals(endPositions, indices);

    // Triangles sorted by their (A material, B material) pair, so each pair
    // is one draw call. All 3 corners of a triangle share its materials.
    const int faces = (int)indices.size() / 3;
    std::vector<int> order(faces);
    std::iota(order.begin(), order.end(), 0);
    auto materialsOf = [&](int f) { return std::make_pair(corners[3 * f].matA, corners[3 * f].matB); };
    std::stable_sort(order.begin(), order.end(), [&](int f, int g) { return materialsOf(f) < materialsOf(g); });

    std::vector<Vertex> verts;
    verts.reserve(indices.size());
    for (int f : order) {
        auto mats = materialsOf(f);
        if (ranges.empty() || ranges.back().matA != mats.first || ranges.back().matB != mats.second)
            ranges.push_back({ (int)verts.size(), 0, mats.first, mats.second });
        for (int k = 0; k < 3; ++k) {
            int c = 3 * f + k;
            unsigned int v = indices[c];
            const CornerUV& uv = corners[c];
            glm::vec3 vertexStart = startColors.empty() ? glm::vec3(1.0f) : startColors[v];
            glm::vec3 vertexEnd   = endColors.empty() ? glm::vec3(1.0f) : endColors[v];

            cornerVertex.push_back(v);
            Vertex out;
            out.positionStart = startPositions[v];
            out.normalStart   = normalsStart[v];
            out.positionEnd   = endPositions[v];
            out.normalEnd     = normalsEnd[v];
            out.colorStart    = (uv.matA >= 0) ? uv.tintA : vertexStart;
            out.colorEnd      = (uv.matB >= 0) ? uv.tintB : vertexEnd;
            out.uvA           = uv.uvA;
            out.uvB           = uv.uvB;
            verts.push_back(out);
        }
        ranges.back().count += 3;
    }

    glGenVertexArrays(1, &vao);
    glGenBuffers(1, &vbo);
    glBindVertexArray(vao);
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferData(GL_ARRAY_BUFFER, verts.size() * sizeof(Vertex), verts.data(), GL_DYNAMIC_DRAW);
    uploaded = verts;
    positionsSet = false;
    auto attrib = [](GLuint loc, int size, size_t offset) {
        glEnableVertexAttribArray(loc);
        glVertexAttribPointer(loc, size, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offset);
    };
    attrib(0, 3, offsetof(Vertex, positionStart));
    attrib(1, 3, offsetof(Vertex, normalStart));
    attrib(2, 3, offsetof(Vertex, positionEnd));
    attrib(3, 3, offsetof(Vertex, normalEnd));
    attrib(4, 3, offsetof(Vertex, colorStart));
    attrib(5, 3, offsetof(Vertex, colorEnd));
    attrib(6, 2, offsetof(Vertex, uvA));
    attrib(7, 2, offsetof(Vertex, uvB));
    glBindVertexArray(0);
}

void MorphTexturedRenderer::SetVertexTimes(const std::vector<float>& times) {
    if (!vao || cornerVertex.empty()) return;
    cornerTimes.resize(cornerVertex.size());
    for (size_t c = 0; c < cornerVertex.size(); ++c) {
        unsigned int v = cornerVertex[c];
        cornerTimes[c] = v < times.size() ? times[v] : 0.0f;
    }
    glBindVertexArray(vao);
    bool fresh = !vboTime;
    if (fresh) glGenBuffers(1, &vboTime);
    glBindBuffer(GL_ARRAY_BUFFER, vboTime);
    if (fresh) glBufferData(GL_ARRAY_BUFFER, cornerTimes.size() * sizeof(float), cornerTimes.data(), GL_DYNAMIC_DRAW);
    else       glBufferSubData(GL_ARRAY_BUFFER, 0, cornerTimes.size() * sizeof(float), cornerTimes.data());
    glEnableVertexAttribArray(8);
    glVertexAttribPointer(8, 1, GL_FLOAT, GL_FALSE, sizeof(float), (void*)0);
    glBindVertexArray(0);
    hasVertexTimes = true;
}

void MorphTexturedRenderer::SetPositions(const std::vector<glm::vec3>& positions,
                                         const std::vector<unsigned int>& indices) {
    if (!vao || uploaded.size() != cornerVertex.size()) return;
    std::vector<glm::vec3> normals = VertexNormals(positions, indices);
    overridden = uploaded;
    for (size_t c = 0; c < overridden.size(); ++c) {
        unsigned int v = cornerVertex[c];
        if (v >= positions.size()) continue;
        // both ends at the solved position: the blend then leaves it there
        overridden[c].positionStart = overridden[c].positionEnd = positions[v];
        overridden[c].normalStart   = overridden[c].normalEnd   = normals[v];
    }
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0, overridden.size() * sizeof(Vertex), overridden.data());
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    positionsSet = true;
}

void MorphTexturedRenderer::ClearPositions() {
    if (!vao || !positionsSet) return;
    glBindBuffer(GL_ARRAY_BUFFER, vbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0, uploaded.size() * sizeof(Vertex), uploaded.data());
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    positionsSet = false;
}

void MorphTexturedRenderer::ClearVertexTimes() {
    if (!vao || !hasVertexTimes) return;
    glBindVertexArray(vao);
    glDisableVertexAttribArray(8);
    glBindVertexArray(0);
    hasVertexTimes = false;
}

void MorphTexturedRenderer::Draw(GLuint shaderProgram, const glm::mat4& viewProj, float morphT) {
    if (!vao) return;
    glUseProgram(shaderProgram);
    glm::mat4 model(1.0f);
    auto loc = [&](const char* name) { return glGetUniformLocation(shaderProgram, name); };
    glUniformMatrix4fv(loc("viewProj"), 1, GL_FALSE, glm::value_ptr(viewProj));
    glUniformMatrix4fv(loc("model"), 1, GL_FALSE, glm::value_ptr(model));
    glUniform1f(loc("alpha"), 1.0f);
    glUniform1f(loc("morphT"), morphT);
    glUniform1i(loc("useMorphTexture"), 1);
    glUniform1i(loc("usePerVertexT"), hasVertexTimes ? 1 : 0);
    glUniform1f(loc("sag"), sag);
    glUniform1i(loc("albedoTex"), 0);
    glUniform1i(loc("albedoTexB"), 1);

    glEnable(GL_DEPTH_TEST);
    glBindVertexArray(vao);
    for (const Range& r : ranges) {
        GLuint texA = (r.matA >= 0 && r.matA < (int)texturesA.size()) ? texturesA[r.matA] : 0;
        GLuint texB = (r.matB >= 0 && r.matB < (int)texturesB.size()) ? texturesB[r.matB] : 0;
        glUniform1i(loc("useTexture"), texA ? 1 : 0);
        glUniform1i(loc("useTextureB"), texB ? 1 : 0);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, texA);
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, texB);
        glDrawArrays(GL_TRIANGLES, r.first, r.count);
    }
    glBindTexture(GL_TEXTURE_2D, 0);   // unit 1
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, 0);
    // the uniforms stay set on the program: reset them for MeshRenderer's draws
    glUniform1i(loc("useMorphTexture"), 0);
    glUniform1i(loc("useTexture"), 0);
    glUniform1i(loc("useTextureB"), 0);
    glUniform1i(loc("usePerVertexT"), 0);
    glUniform1f(loc("sag"), 0.0f);
    glBindVertexArray(0);
    glUseProgram(0);
}
