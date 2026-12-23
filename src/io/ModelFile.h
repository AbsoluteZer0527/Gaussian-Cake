#pragma once
#include "GltfLoader.h"
#include "OBJLoader.h"
#include "PlyMeshLoader.h"
#include <filesystem>

// Use the same UTF-8 paths and format detection in the editor and both bakers.
namespace ModelFile {
inline std::string Extension(const std::string& path) {
    auto ext = std::filesystem::u8path(path).extension().u8string();
    for (char& c : ext) if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
    return ext;
}

inline bool IsSupported(const std::string& path) {
    auto ext = Extension(path);
    return ext == ".obj" || ext == ".glb" || ext == ".gltf" || ext == ".ply";
}

// Face-free PLY captures go through PlyLoader separately.
inline bool LoadNormalized(const std::string& path, MeshData& mesh) {
    auto ext = Extension(path);
    bool ok = (ext == ".glb" || ext == ".gltf") ? GltfLoader::Load(path, mesh)
            : (ext == ".ply")                   ? PlyMeshLoader::Load(path, mesh)
                                                : OBJLoader::Load(path, mesh);
    if (!ok) return false;
    OBJLoader::Normalize(mesh.tris);
    return true;
}
}
