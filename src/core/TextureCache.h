#pragma once
#include "GL.h"
#include "Texture.h"
#include <unordered_map>
// GL copies of images, one per image, shared by every renderer that draws them
// (so the rest mesh and the textured morph don't each upload the same image).
// Clear() frees them all; call it before the GL context goes away.
class TextureCache {
public:
    GLuint Get(const std::shared_ptr<Texture>& image);   // uploads on first use
    void Clear();

private:
    std::unordered_map<const Texture*, GLuint> ids;
    // Holding the images keeps their addresses (the keys above) from being
    // reused by a new image while the cache still maps them
    std::vector<std::shared_ptr<Texture>> images;
};
