#pragma once
#include "MorphCurve.h"
#include "GL.h"
#include "Splat.h"
#include "GpuTimer.h"
#include <vector>
#include <cstdint>

// Renders 3D Gaussian splats with EWA splatting (Zwicker et al. 2001, as used
// by 3DGS): each splat is projected to a 2D screen-space Gaussian, drawn as an
// instanced quad, sorted back-to-front and alpha-blended.
//
// Two paths:
//   Draw():      splats come from the CPU each frame and are sorted there.
//   DrawMorph(): the morph keyframes were uploaded once (UploadKeyframes) and
//                everything per frame runs on the GPU (needs OpenGL 4.3):
//                interpolate + project (splat_prep.comp), radix sort by depth
//                (radix_*.comp), draw (splat_gpu.vert).
class SplatRenderer {
public:
    SplatRenderer();
    ~SplatRenderer();

    // Load splat shaders and allocate GL objects. Call once a GL context exists.
    bool Initialize();

    // Sort + upload + draw. opacityScale multiplies every splat's opacity
    // (used for the A/B crossfade during a morph).
    void Draw(const std::vector<Splat>& splats,
              const glm::mat4& view,
              const glm::mat4& proj,
              float opacityScale = 1.0f);

    // ---- GPU morph path ----
    // Compiles the compute programs; false if unavailable.
    bool InitializeGpu();

    // start[i] travels to end[i]; smoothDisp may be empty (straight paths).
    // stretch: per-splat halfway size factor (empty = 1 for every splat).
    // delay: per-splat heat-wave delay in [0, 1] (empty = 0 for every splat).
    void UploadKeyframes(const std::vector<Splat>& start, const std::vector<Splat>& end,
                         const std::vector<glm::vec3>& smoothDisp,
                         const std::vector<float>& stretch = {},
                         const std::vector<float>& delay = {});

    // How each splat's clock follows the timeline in the next DrawMorph
    // (SplatClockAt in SplatHeat.h): heat-wave width (0 = off), cohesion
    // exponent and mid-flight growth. The defaults are a plain lerp.
    // early / late: the style's timing curves (null = e is already eased)
    void SetClock(float wave, float cohesionExp, float midGrow,
                  const MorphCurve* early = nullptr, const MorphCurve* late = nullptr);

    // e = eased time, sizeMul scales every splat,
    // stretchOn = 1 applies the per-splat stretch, 0 ignores it
    void DrawMorph(float e, float sizeMul, float stretchOn, const glm::mat4& view, const glm::mat4& proj);

    bool HasKeyframes() const { return gpuCount > 0; }
    int  Count() const { return gpuCount; }

    // Splats sorted on the GPU last frame, back to front (debug readback; stalls).
    bool CheckGpuSortOrder(std::vector<uint32_t>* keysOut = nullptr);

    // GPU time (ms, smoothed) of interpolate + sort, and of the draw
    double PrepSortMs() const { return prepTimer.Ms(); }
    double DrawMs() const { return drawTimer.Ms(); }

    bool isInitialized;

    // Spherical-harmonic degree used for view-dependent colour (0 = flat DC
    // colour, up to 3); shared by every renderer.
    static int shDegree;
    // Form libraries interpolate prelit linear colors; legacy captures use display RGB.
    bool linearColorInput = false;

private:
    GLuint program;
    GLuint vao;
    GLuint quadVbo;
    GLuint instanceVbo;
    size_t instanceCapacity;   // in splats

    // CPU staging, reused across frames to avoid reallocations
    std::vector<std::pair<float, uint32_t>> depthKeys;
    std::vector<float> instanceData;

    // GPU morph path
    GLuint gpuDrawProgram = 0, progPrep = 0, progHist = 0, progScan = 0, progScatter = 0;
    GLuint gpuVao = 0;          // only the quad corners: per-splat data comes from buffers
    GLuint keyframeBuf = 0, prepBuf = 0, histBuf = 0;
    GLuint shBuf = 0;           // half-float SH coefficients of both ends (only if any splat has them)
    GLuint sortKeys[2] = {}, sortVals[2] = {};
    int    gpuCount = 0;
    bool   gpuHasSmooth = false;
    void   ReleaseGpuBuffers();
    void   SortByDepth();

    GpuTimer prepTimer, drawTimer;
    float  waveWidth = 0.0f, waveCohesionExp = 1.0f, waveMidGrow = 0.0f;   // SetClock
    bool   useCurves = false;
    glm::vec4 curveEarly = glm::vec4(0.0f, 0.0f, 1.0f, 1.0f), curveLate = glm::vec4(0.0f, 0.0f, 1.0f, 1.0f);

    void   SetBlendState(bool begin);
};
