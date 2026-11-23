#pragma once
#include "MorphPlayback.h"
#include <string>

struct ProjectAsset { std::string id, path; }; // paths absolute in memory, relative on disk
struct ProjectSegment {
    MorphSegmentSpec spec;
    MorphPaint paint;
};
struct MorphProject {
    std::vector<ProjectAsset> assets;
    std::vector<std::string> keys; // asset IDs, independent of directory ordering
    std::vector<ProjectSegment> segments;
    TrueMorphSettings bake;
    MorphSampleOptions sampling;
    bool hasOrigin = false;
    glm::vec3 origin{0};
    float exportScale = 1;
    bool loop = false;
    int selected = 0;
};

bool ValidateProject(const MorphProject& project, std::string& error, bool checkFiles = true);
bool SaveProject(const std::string& path, const MorphProject& project, std::string& error);
bool LoadProject(const std::string& path, MorphProject& project, std::string& error);
TrueMorphSettings ProjectBakeSettings(const MorphProject& project, size_t segment);
MorphDirector ProjectDirector(const MorphProject& project, size_t segment);
