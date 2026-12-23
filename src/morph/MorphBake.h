#pragma once
#include "PiecewiseMorph.h"
#include "CornerUV.h"
#include "MorphTimeline.h"
#include <functional>
#include <optional>
// How TriangleMorph builds the in-between surfaces.
enum class MorphMethod {
    Auto           = 0,  // shared topology when both meshes allow it, else Piecewise
    SharedTopology = 1,  // use matching vertex order or fit one mesh to the other
    SDF            = 2,  // OT-aligned distance-field blend, re-meshed per frame
    Piecewise      = 3,  // A's mesh, then B's, following the SDF surface; switch where the topology changes
};


struct TrueMorphSettings {
    std::string pathA, pathB;
    MorphMethod method = MorphMethod::Auto;
    int sdfResolution = 64, sampleCount = 5000;
    unsigned seed = 42;
    bool sharedOnly = false; // exporter: reject topology changes before building an SDF
    float fitStiffness = 1.0f;
    bool fitCotan = true;
    float spectralWeight = 0.0f;
    int mixtureK = 8;
    float sinkhornEps = 0.05f, posteriorTemp = 1.0f;
    glm::vec3 fallbackColor = glm::sqrt(glm::vec3(0.72f, 0.72f, 0.74f));   // display colour of a mesh without colours, beside one with them
    std::vector<MorphPin> pins;   // Morph Director: points on A that must land on points on B
    bool sphereMatch = true;      // shared topology: fold-free matching through the sphere
    bool matchOrder = true;      // automatically use matching welded triangle order before OT
    bool groundBase = false;     // keep the lowest point at the first key's height
    std::string groundReference; // first key of a longer timeline, empty for a standalone pair
};

struct TrueMorphResult {
    bool ok = false;
    IndexedMesh a, b;                    // cleaned endpoint meshes
    MeshData dataA, dataB;               // the files as loaded (with materials), if coloured
    std::vector<glm::vec3> colorsA, colorsB;               // per vertex of a / b (empty: no colours)
    std::vector<glm::vec3> sharedColorStart, sharedColorEnd;
    std::vector<CornerUV>  sharedCorners;   // textured meshes: each template corner's uv on A and B
    bool shared = false;
    bool matchedByOrder = false;
    std::optional<float> floorY; // shared poses are pre-aligned, playback corrects residual motion
    glm::vec2 groundShift{0};    // A and B translations from the space used by correspondence pins
    std::vector<unsigned int> sharedIndices;
    std::vector<glm::vec3>    sharedStart, sharedEnd;
    SDFMorph sdf;
    bool piecewise = false;
    PiecewiseMorph pieces;               // Piecewise: the meshes that follow the SDF surface
    int sdfVertCap = 0, sdfIndexCap = 0; // GPU buffer sizes that fit every frame (with room)
    Gaussian gA, gB;
    // Direct vertex matches skip Gaussian alignment. Leave a neutral map in that case.
    OTMap map{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity()};
    std::string status;
    // Bench numbers (Window::BenchReport)
    int    folds = -1;          // shared: template triangles turned > 90 degrees by the fit
    int    inverted = -1;       // shared: ...and those facing against the target (visible folds)
    float  fitError = -1.0f;    // shared: mean template-to-target distance before the lock
    double fitMs = 0.0, bakeMs = 0.0;
};


// Callback runs on the caller/bake thread; no UI or global progress state.
using BakeProgress = std::function<void(int stage, int done, int total)>;
TrueMorphResult RunTrueMorphBake(const TrueMorphSettings& settings, const BakeProgress& progress = {});

// Apply one translation to the entire pose. Returns the shift for any companion geometry.
float PlaceOnFloor(std::vector<glm::vec3>& positions, float floorY);
