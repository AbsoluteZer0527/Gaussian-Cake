#include "Window.h"
#include "Parallel.h"
#include "PiecewiseMorph.h"
#include "RigidInterp.h"
#include "MorphPlayback.h"
#include "Project.h"
#include "GlbExporter.h"
#include "FilePicker.h"
#include "FormLibraryPreview.h"
#include "SphereMap.h"

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include "ModelFile.h"
#include "MeshSampler.h"
#include "SplatGenerator.h"
#include "GaussianMixture.h"
#include "MeshTopology.h"
#include "SurfaceQuery.h"
#include "MeshFitter.h"
#include "SDFMorph.h"
#include "GpuSDFMorph.h"
#include "GpuTimer.h"
#include "PerfModel.h"
#include "SurfaceColor.h"
#include "TexturedMeshRenderer.h"
#include "MorphTexturedRenderer.h"
#include "SplatHeat.h"
#include "SplatBake.h"
#include "SplatPlayback.h"
#include "HybridMorph.h"
#include "SplatExporter.h"
#include "MorphDirector.h"
#include "MorphTimeline.h"
#include "Picking.h"
#include "DirectorWidgets.h"

#include <glm/gtc/quaternion.hpp>
#include <chrono>
#include <atomic>
#include <fstream>
#include <future>
#include <mutex>
#include <array>
#include <numeric>
#include <cmath>

#include <filesystem>
#include <algorithm>
#include <unordered_map>
#include <random>

//Window Properties
int Window::width;
int Window::height;
const char* Window::windowTitle = "Gaussian Cake";

//Camera Properties
Camera* Cam;

//Object particles
ParticleSystem* Window::particleSystem = nullptr;
MeshRenderer*   Window::meshRenderer   = nullptr;

//Render mode
RenderMode Window::renderMode = RenderMode::Particles;

static bool UsesSplats() {
    return Window::renderMode == RenderMode::Splats || Window::renderMode == RenderMode::Hybrid;
}

//True morph state
MorphMethod Window::morphMethod     = MorphMethod::Auto;
int         Window::sdfResolution   = 64;
float       Window::fitStiffness    = 1.0f;
bool        Window::fitCotan        = true;
bool        Window::trueMorphActive = false;
bool        Window::morphBaking     = false;
std::string Window::morphStatus;

//GPU playback
bool Window::gpuAvailable = false;
bool Window::useGpu       = false;

// Real endpoint meshes (shown exactly at t = 0 and t = 1) and the in-between data.
static IndexedMesh               g_morphA, g_morphB;
// Per-vertex colours (all empty when neither mesh has colours)
static std::vector<glm::vec3>    g_colorsA, g_colorsB;                   // of g_morphA / g_morphB
static std::vector<glm::vec3>    g_sharedColorStart, g_sharedColorEnd;   // shared topology ends
static std::vector<glm::vec3>    g_sharedColorCurrent;                   // CPU path only
// The coloured originals, drawn with their real textures while the timeline
// rests at A or B (in-between surfaces only have vertex colours)
static MeshData                  g_dataA, g_dataB;
static TexturedMeshRenderer*     g_restMesh = nullptr;
static bool                      g_restTextured = false;   // g_restMesh is what's shown at rest
// Shared topology with textures: the in-between surface keeps both meshes'
// textures per pixel (instead of g_sharedColorStart/End at the vertices)
static MorphTexturedRenderer*    g_morphTextured = nullptr;
static bool                      g_morphTexturedOn = false;   // g_morphTextured holds this bake
static float                     g_morphTexT = 0.0f;          // its morphT this frame
// GL textures of the baked meshes (shared by g_restMesh and g_morphTextured)
// and of the topology preview
static TextureCache              g_morphTextures;
static TextureCache              g_previewTextures;
static bool                      g_morphShared = false;   // shared topology vs SDF
static std::vector<glm::vec3>    g_sharedStart, g_sharedEnd;
static glm::vec2                 g_groundShift(0); // active segment's pin display offsets
static std::vector<glm::vec3>    g_sharedCurrent;         // CPU path only
static std::vector<unsigned int> g_sharedIndices;
static SDFMorph                  g_sdfMorph;
static GpuSDFMorph*              g_gpuSdf   = nullptr;    // GPU copy of g_sdfMorph
static bool                      g_sdfOnGpu = false;      // the in-between SDF surface lives on the GPU
enum class MorphShown { None, A, Blend, B };
static MorphShown                g_morphShown = MorphShown::None;
static float                     g_lastSdfT   = -1.0f;

static unsigned g_projectSeed = 42;
static MorphSampleOptions g_exportSampling;
static float g_exportScale = 1.0f;
static bool g_exportDcOnly = false;
static bool g_projectExportBusy = false;

// ---- Morph Director ----
MorphTimeline Window::timeline;
MorphDirector Window::director;
// What is on screen right now, in the normalized space the morph works in:
// the tools pick from these points, and the overlay recolours them.
static std::vector<glm::vec3>    g_pickPoints;
static std::vector<unsigned int> g_pickIndices;   // its triangles (empty: points only)
static int  g_pickGen = 0;                        // bumped when the points change
static MeshRenderer* g_overlayMesh = nullptr;     // the shown surface, coloured by the director
static int  g_previewIndexOverride = -1;          // Pin tool: preview this mesh instead of A
static bool g_toolDragging = false;               // a paint stroke is in progress
static bool g_directorBoundToPreview = false;     // director holds the preview's points

static void SetPickSurface(const std::vector<glm::vec3>& pts, const std::vector<unsigned int>& idx) {
    g_pickPoints  = pts;
    g_pickIndices = idx;
    ++g_pickGen;
}

static void ShowPinStage(bool endShape);

static bool OverlayActive() {
    return Window::director.tool != MorphDirector::Tool::Navigate &&
           Window::renderMode == RenderMode::TriangleMorph && !g_pickIndices.empty();
}

// Performance readout: smoothed CPU times (ms) and GPU timers
static double    g_cpuUpdateMs = -1.0;   // idleCallback
static double    g_cpuDrawMs   = -1.0;   // submitting this frame's scene draw
static GpuTimer* g_morphTimer  = nullptr;   // SDF extraction on the GPU
static GpuTimer* g_drawTimer   = nullptr;   // the scene draw (except GPU splats, timed by the renderer)
static std::string g_verifyText;

static void SmoothMs(double& avg, double sample) {
    avg = (avg < 0.0) ? sample : 0.9 * avg + 0.1 * sample;
}

static double MsSince(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

// Splat attributes for this frame on the GPU path (computed in idleCallback)
static float g_splatE = 0.0f, g_splatStretchOn = 1.0f;
static float g_splatMidGrow = 0.3f;   // splats grow up to +30% halfway (SplatClockAt); set by the style

// Heat wave (HeatWaveDelay): only computed once the Heat Wave slider is above 0
static float g_splatWaveCell = 0.0f;            // neighbour-search cell of the baked splats
static void EnsureSplatDelay();
// The splat timeline (defined with the splat bake)
static void ActivateSplatSegment(int k);
static int  SplatSegCount();
static int  ActiveSplatSeg();
static std::vector<SplatBakeResult> g_splatSegs;
static HybridPlayback g_hybridPlayback;

// Full-resolution captures on the GPU: [0] = A, [1] = B. Shown while the
// timeline rests at that end (the morph itself moves a subsample), and [0]
// also holds the static preview of a capture source.
static SplatRenderer* g_fullSplats[2] = { nullptr, nullptr };
static bool g_previewOnGpu = false;   // the splat preview lives in g_fullSplats[0]

static bool SplatsOnGpu() {
    return Window::renderMode == RenderMode::Splats && Window::useGpu &&
           Window::gpuAvailable && Window::splatRenderer->HasKeyframes();
}

// The GPU splat set to draw this frame, or nullptr for the CPU path.
static SplatRenderer* GpuSplatSet() {
    if (Window::renderMode == RenderMode::Hybrid) return nullptr;
    if (!Window::useGpu || !Window::gpuAvailable) return nullptr;
    if (!Window::splatMorphActive) return g_previewOnGpu ? g_fullSplats[0] : nullptr;
    if (!Window::animator->IsTransporting()) {
        int end = (Window::animator->state == AnimationState::GAUSSIAN_B) ? 1 : 0;
        if (g_fullSplats[end]->HasKeyframes()) return g_fullSplats[end];
    }
    return SplatsOnGpu() ? Window::splatRenderer : nullptr;
}

//Splat mode state
SplatRenderer*     Window::splatRenderer = nullptr;
std::vector<Splat> Window::splatStart, Window::splatEnd, Window::splatCurrent;
bool  Window::splatMorphActive = false;
bool  Window::splatBaking      = false;
float Window::lastBakeMs       = -1.0f;
int   Window::splatCount       = 20000;
float Window::splatSizeMul     = 1.0f;
int   Window::mixtureK         = 32;
float Window::sinkhornEps      = 0.05f;
float Window::posteriorTemp    = 1.0f;
float Window::colorMatch       = 0.0f;
static float curvatureSampling=0, spectralWeight=0;
PlyLoadOptions Window::plyOptions;
float Window::splatCohesion    = 0.6f;
bool  Window::splatAreaPreserve = true;
std::vector<float> Window::splatStretch;
float Window::splatWave         = 0.0f;
std::vector<float> Window::splatDelay;
std::vector<glm::vec3> Window::splatSmoothDisp;
static int splatPreviewGen     = 0;   // bump to force the static preview to rebuild

//Gaussian OT pipeline
Gaussian*        Window::gaussianA     = nullptr;
Gaussian*        Window::gaussianB     = nullptr;
OTMap*           Window::otMap         = nullptr;
TransportAnimator* Window::animator    = nullptr;
bool             Window::particleMorphActive = false;
int              Window::particleCount = 3000;
std::vector<std::string> Window::meshNames;
std::vector<std::string> Window::meshPaths;
std::string Window::screenshotPath;
bool Window::hideGui = false;
ParticleTransport Window::particleTransport = ParticleTransport::Auto;
int Window::particleMixtureK = 8;
int Window::morphMixtureK = 8;
int              Window::meshIndexA    = 0;
int              Window::meshIndexB    = 0;
int              Window::sampleCount   = 5000;
float            Window::quality       = 0.5f;
bool             Window::autoQuality   = true;

//Interaction Variables
bool LeftDown, RightDown;
int MouseX, MouseY;

//The shader program id
GLuint Window::shaderProgram;
GLuint Window::morphProgram = 0;

// Default blob: isotropic unit 3D Gaussian at the origin
static void SetBlob(Gaussian& g) {
    g.mean       = Eigen::Vector3d::Zero();
    g.covariance = Eigen::Matrix3d::Identity();
}

// A .ply without faces is a 3D Gaussian Splatting capture (Splats or Particles);
// with faces it's a mesh like .obj / .glb. Asked every frame and from the bake
// thread, so the header check is cached behind a mutex.
static bool IsCapture(const std::string& path) {
    if (ModelFile::Extension(path) != ".ply") return false;
    static std::unordered_map<std::string, bool> known;
    static std::mutex knownMutex;
    std::lock_guard<std::mutex> lock(knownMutex);
    auto it = known.find(path);
    if (it == known.end()) it = known.emplace(path, !PlyMeshLoader::IsMesh(path)).first;
    return it->second;
}

// Geometry only, for the modes that don't use colour yet.
static bool LoadNormalized(const std::string& path, std::vector<Triangle>& tris) {
    MeshData mesh;
    if (!ModelFile::LoadNormalized(path, mesh)) return false;
    tris = std::move(mesh.tris);
    return true;
}

// ---- Quality bar ----
// Every costly setting, as a function of one quality q in [0, 1].
struct QualitySettings {
    int splatCount;
    int mixtureK;
    int sampleCount;
    int sdfResolution;
    int particleCount;
};

static const int    kSplatFloor    = 5000;     // splats at q = 0
static const int    kSplatMax      = 500000;   // the most the GPU path is built for
static const double kBakeBudgetMs  = 6000.0;   // Auto keeps the bake under this...
static const double kFrameBudgetMs = 12.0;     // ...and a GPU splat frame under this

static PerfModel g_perf;                // learned bake and frame costs
static bool      g_refitQuality = true; // Auto should pick again (new shapes, mode or costs)

// The settings at quality q (0 = fastest, 1 = finest). Blended in log space:
// cost grows with each value, so every step of the bar multiplies it by the
// same factor (5k..500k gives 50k at q = 0.5, not 252k).
static QualitySettings SettingsFor(float q, int splatCeiling) {
    auto logLerp = [q](int lo, int hi) {
        return (int)std::lround(lo * std::pow((double)hi / lo, (double)q));
    };
    return { logLerp(kSplatFloor, splatCeiling),
             logLerp(16, 64),
             logLerp(4000, 20000),
             logLerp(32, 160),
             logLerp(500, 10000) };
}

// A capture as loaded with these options (cleaning and cropping depend on them)
static std::string CaptureKey(const std::string& path, const PlyLoadOptions& ply) {
    return path + "|" + std::to_string(ply.cropRadius) + "|" + std::to_string((int)ply.up);
}

// Splats each capture kept after cleaning and cropping, once the preview or a
// bake has loaded it (main thread only).
static std::unordered_map<std::string, size_t> g_cleanedCounts;

static void RecordCleanedCount(const std::string& key, size_t count) {
    auto it = g_cleanedCounts.find(key);
    if (it != g_cleanedCounts.end() && it->second == count) return;
    g_cleanedCounts[key] = count;
    g_refitQuality = true;   // the ceiling changed
}

// The splat count both shapes can supply: a capture can't give more than it
// has. The header count is only an upper bound (cleaning drops splats), so
// the cleaned count wins once it's known.
static int SplatCeiling() {
    static std::unordered_map<std::string, size_t> headerCounts;   // header reads, once per file
    int ceiling = kSplatMax;
    for (int idx : { Window::meshIndexA, Window::meshIndexB }) {
        if (idx <= 0 || idx > (int)Window::meshPaths.size()) continue;
        const std::string& path = Window::meshPaths[idx - 1];
        if (!IsCapture(path)) continue;
        size_t have = 0;
        auto cleaned = g_cleanedCounts.find(CaptureKey(path, Window::plyOptions));
        if (cleaned != g_cleanedCounts.end()) {
            have = cleaned->second;
        } else {
            auto it = headerCounts.find(path);
            if (it == headerCounts.end()) it = headerCounts.emplace(path, PlyLoader::CountSplats(path)).first;
            have = it->second;
        }
        if (have > 0) ceiling = std::min(ceiling, (int)have);
    }
    return std::max(ceiling, kSplatFloor);
}

static QualitySettings CurrentSettings() {
    return { Window::splatCount, Window::mixtureK, Window::sampleCount,
             Window::sdfResolution, Window::particleCount };
}

static void ApplySettings(const QualitySettings& s) {
    Window::splatCount    = s.splatCount;
    Window::mixtureK      = s.mixtureK;
    Window::sampleCount   = s.sampleCount;
    Window::sdfResolution = s.sdfResolution;
    Window::particleCount = s.particleCount;
}

// Do this mode's settings still match the bar, or were they edited by hand?
static bool MatchesQuality(const QualitySettings& s) {
    QualitySettings c = CurrentSettings();
    switch (Window::renderMode) {
        case RenderMode::Splats:
        case RenderMode::Hybrid:
            return c.splatCount == s.splatCount && c.mixtureK == s.mixtureK && c.sampleCount == s.sampleCount;
        case RenderMode::TriangleMorph:
            return c.sdfResolution == s.sdfResolution;
        case RenderMode::Particles:
            return c.particleCount == s.particleCount;
    }
    return true;
}

// Highest quality whose splat count fits both the shapes and the time budget.
// Searches q itself, so it works for whatever mapping SettingsFor uses.
static float FitQuality(int ceiling) {
    int target = g_perf.MaxCount(kSplatFloor, ceiling, kBakeBudgetMs, kFrameBudgetMs);
    if (SettingsFor(1.0f, ceiling).splatCount <= target) return 1.0f;
    float lo = 0.0f, hi = 1.0f;
    for (int i = 0; i < 20; ++i) {
        float mid = 0.5f * (lo + hi);
        if (SettingsFor(mid, ceiling).splatCount <= target) lo = mid;
        else                                                 hi = mid;
    }
    return lo;
}

// Auto re-picks only when something it depends on changed, never per frame:
// a new splat count rebuilds the preview.
static void UpdateQuality() {
    static int lastA = -1, lastB = -1;
    static RenderMode lastMode = RenderMode::Particles;
    static bool lastAuto = false;
    if (lastA != Window::meshIndexA || lastB != Window::meshIndexB ||
        lastMode != Window::renderMode || lastAuto != Window::autoQuality) {
        lastA = Window::meshIndexA; lastB = Window::meshIndexB;
        lastMode = Window::renderMode; lastAuto = Window::autoQuality;
        g_refitQuality = true;
    }
    if (!Window::autoQuality || !g_refitQuality) return;
    // Not while a morph is loaded: changing the counts would make the bake
    // that just finished look out of date. The refit waits for the next
    // Reset / new shapes (StopAllMorphs).
    if (Window::splatMorphActive || Window::trueMorphActive) return;
    g_refitQuality = false;

    // only splats have a learned cost; the other modes take the middle
    int ceiling = SplatCeiling();
    // Hybrid evaluates moving attachments on the CPU. Start around 12k splats.
    Window::quality = Window::renderMode == RenderMode::Hybrid ? 0.2f :
                      Window::renderMode == RenderMode::Splats ? FitQuality(ceiling) : 0.5f;
    ApplySettings(SettingsFor(Window::quality, ceiling));
}

// ---- Static previews for Particles / Topology modes ----
// Until a morph is baked, Topology shows mesh A as a solid surface and
// Particles shows particles sampled on A (or the default blob). Rebuilt only
// when the source, particle count, mode or g_previewGen changes.
static MeshRenderer* g_previewMesh = nullptr;
static TexturedMeshRenderer* g_previewTextured = nullptr;   // the preview of a coloured mesh
static bool g_previewIsTextured = false;
static int g_previewGen = 0;   // bump to force the preview to rebuild

static std::vector<glm::vec3> ParticleSamples(int index, int count, unsigned int seed);

// Reuse the mesh checked by the file picker when drawing the source preview.
static const MeshData* PreviewMesh(const std::string& path) {
    static std::string loadedPath;
    static MeshData mesh;
    if (loadedPath != path) {
        loadedPath.clear();
        if (!ModelFile::LoadNormalized(path, mesh)) return nullptr;
        loadedPath = path;
    }
    return &mesh;
}

static void UpdateModePreview() {
    static int lastIndex = -1, lastCount = -1, lastMode = -1, lastGen = -1;
    int mode = (int)Window::renderMode;
    // the Pin tool shows the segment's end shape while it waits for the second click
    int idx = g_previewIndexOverride >= 0 ? g_previewIndexOverride : Window::meshIndexA;
    if (lastIndex == idx && lastCount == Window::particleCount &&
        lastMode == mode && lastGen == g_previewGen)
        return;
    lastIndex = idx; lastCount = Window::particleCount;
    lastMode = mode; lastGen = g_previewGen;

    const MeshData* mesh = nullptr;
    if (idx > 0 && idx <= (int)Window::meshPaths.size() && !IsCapture(Window::meshPaths[idx - 1]))
        mesh = PreviewMesh(Window::meshPaths[idx - 1]);

    if (Window::renderMode == RenderMode::TriangleMorph && mesh) {
        IndexedMesh m;
        MeshTopology::Build(mesh->tris, m);
        if (!g_previewMesh) {
            g_previewMesh = new MeshRenderer();
            g_previewMesh->diffuseColor = Window::meshRenderer->diffuseColor;
        }
        g_previewMesh->alpha = 1.0f;
        g_previewMesh->Initialize(m.verts, m.indices);
        SetPickSurface(m.verts, m.indices);
        g_previewIsTextured = mesh->HasAppearance();
        if (g_previewIsTextured) {
            if (!g_previewTextured) g_previewTextured = new TexturedMeshRenderer();
            g_previewTextures.Clear();
            g_previewTextured->Initialize(*mesh, g_previewTextures);
        }
        return;
    }

    if (mesh) {
        // same samples the mesh-to-mesh particle bake starts from
        Window::particleSystem->SpawnAt(MeshSampler::Sample(mesh->tris, Window::particleCount));
    } else if (idx > 0 && idx <= (int)Window::meshPaths.size()) {
        // a .ply capture: points drawn from its splats
        Window::particleSystem->SpawnAt(ParticleSamples(idx, Window::particleCount, 42u));
    } else {
        SetBlob(*Window::gaussianA);
        Window::particleSystem->SpawnFromGaussian(*Window::gaussianA, Window::particleCount);
    }
}


// Scan the meshes/ directory and populate Window::meshNames / meshPaths.
// Index 0 is always the "blob" sentinel (no path).
static void ScanMeshes() {
    Window::meshNames.clear();
    Window::meshPaths.clear();

    namespace fs = std::filesystem;
    std::string meshDir = "meshes";

    if (fs::is_directory(meshDir)) {
        std::vector<std::string> found;
        for (const auto& entry : fs::directory_iterator(meshDir)) {
            const auto path = entry.path().u8string();
            if (entry.is_regular_file() && ModelFile::IsSupported(path)) found.push_back(path);
        }
        std::sort(found.begin(), found.end());
        for (const auto& p : found) {
            Window::meshPaths.push_back(p);
            Window::meshNames.push_back(fs::u8path(p).filename().u8string());
        }
    }
}

// Projects and the file picker can both refer to a file already in meshes/.
// Append new files so that every existing timeline key keeps its index.
static int RegisterModel(const std::string& path) {
    namespace fs = std::filesystem;
    const auto file = fs::u8path(path);
    for (size_t i = 0; i < Window::meshPaths.size(); ++i) {
        std::error_code ec;
        if (fs::equivalent(file, fs::u8path(Window::meshPaths[i]), ec)) return int(i) + 1;
    }
    Window::meshPaths.push_back(path);
    Window::meshNames.push_back(file.filename().u8string());
    return int(Window::meshPaths.size());
}

// Constructors and desctructors
bool Window::initializeProgram() {
    shaderProgram = LoadShaders("shaders/shader.vert", "shaders/shader.frag");
    morphProgram  = LoadShaders("shaders/morph.vert", "shaders/shader.frag");

    if (!shaderProgram || !morphProgram) {
        std::cerr << "Failed to initialize shader program" << std::endl;
        return false;
    }

    return true;
}

// Find the index of a mesh filename in meshNames (returns 0 if not found → "(blob)").
// meshIndex 0 is the blob sentinel, so real meshes are at index (position_in_meshNames + 1).
static int FindMeshIndex(const std::string& filename) {
    for (size_t i = 0; i < Window::meshNames.size(); ++i) {
        if (Window::meshNames[i] == filename) return (int)i + 1;
    }
    return 0;
}

bool Window::initializeObjects() {
    particleSystem = new ParticleSystem();
    meshRenderer   = new MeshRenderer();
    splatRenderer  = new SplatRenderer();
    if (!splatRenderer->Initialize()) return false;
    for (SplatRenderer*& r : g_fullSplats) {
        r = new SplatRenderer();
        if (!r->Initialize()) return false;
    }

    // GPU playback needs compute shaders (OpenGL 4.3); without them every
    // mode stays on its CPU path.
    g_gpuSdf      = new GpuSDFMorph();
    g_morphTimer  = new GpuTimer();
    g_drawTimer   = new GpuTimer();
    gpuAvailable  = GpuComputeAvailable() && g_gpuSdf->Init() && splatRenderer->InitializeGpu();
    useGpu        = gpuAvailable;
    std::cout << "[GPU] compute playback "
              << (gpuAvailable ? "available" : "unavailable (needs OpenGL 4.3), using the CPU paths") << "\n";

    gaussianA = new Gaussian();
    gaussianB = new Gaussian();
    animator  = new TransportAnimator();

    ScanMeshes();

    // Defaults: source = Guassian.obj, target = teapot.obj
    meshIndexA = FindMeshIndex("Guassian.obj");
    meshIndexB = FindMeshIndex("teapot.obj");

    Cam->SetDistance(8.0f);
    Cam->SetIncline(-20.0f);

    // Spawn initial blob so the scene isn't empty on startup
    SetBlob(*gaussianA);
    particleSystem->SpawnFromGaussian(*gaussianA, particleCount);

    return true;
}

void Window::cleanUp() {
    FormPreview::Shutdown();
    if (particleSystem) particleSystem->ReleaseGL();
    delete particleSystem;
    delete meshRenderer;
    delete splatRenderer;
    for (SplatRenderer* r : g_fullSplats) delete r;
    delete g_previewMesh;
    delete g_previewTextured;
    delete g_restMesh;
    delete g_morphTextured;
    g_morphTextures.Clear();   // while the GL context is still alive
    g_previewTextures.Clear();
    delete g_gpuSdf;
    delete g_morphTimer;
    delete g_drawTimer;
    delete gaussianA;
    delete gaussianB;
    delete otMap;
    delete animator;
    glDeleteProgram(shaderProgram);
    glDeleteProgram(morphProgram);
}

//window settings
GLFWwindow* Window::createWindow(int width, int height) {
    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW" << std::endl;
        return NULL;
    }

    glfwWindowHint(GLFW_SAMPLES, 4);

    // Windows and Linux: no hints, so the driver gives its newest context
    // (4.3+ turns on the compute-shader paths). macOS only offers a 4.1 core
    // context, so ask for exactly that; the CPU paths run there instead.
#ifdef __APPLE__
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#endif

    GLFWwindow* window = glfwCreateWindow(width, height, windowTitle, NULL, NULL);

    if (!window) {
        std::cerr << "Failed to open GLFW window." << std::endl;
        glfwTerminate();
        return NULL;
    }

    glfwMakeContextCurrent(window);
    if (!gladLoadGL(glfwGetProcAddress)) {
        std::cerr << "Failed to load OpenGL functions." << std::endl;
        glfwTerminate();
        return NULL;
    }
    std::cout << "[GL] " << glGetString(GL_VERSION) << " on " << glGetString(GL_RENDERER) << "\n";
    glfwSwapInterval(0);

    Cam = new Camera();
    Cam->SetAspect(float(width) / float(height));

    LeftDown = RightDown = false;
    MouseX = MouseY = 0;

    Window::resizeCallback(window, width, height);

    return window;
}

void Window::resizeCallback(GLFWwindow* window, int width, int height) {
    // minimized: a zero size would give an infinite aspect ratio
    if (width <= 0 || height <= 0) return;
    Window::width = width;
    Window::height = height;
    glViewport(0, 0, width, height);
    Cam->SetAspect(float(width) / float(height));
}

//update and draw functions
// The timeline's first two keys and Source / Target are the same shapes:
// in Topology mode the timeline leads, in the other modes the combos do.
static void SyncTimelineKeys() {
    MorphTimeline& tl = Window::timeline;
    tl.SyncSegments();
    if (Window::renderMode != RenderMode::Particles) {   // Topology and Splats: the timeline leads
        Window::meshIndexA = tl.keys[0];
        Window::meshIndexB = tl.keys[1];
    } else {
        tl.keys[0] = Window::meshIndexA;
        tl.keys[1] = Window::meshIndexB;
    }
    // Before a bake the director works on the preview's points, so the wave
    // and paint can be seen (and placed) on the source shape right away
    static int boundGen = -1;
    bool baked = Window::trueMorphActive || Window::splatMorphActive;
    if (!baked && Window::renderMode == RenderMode::TriangleMorph && !g_pickPoints.empty() &&
        (!g_directorBoundToPreview || boundGen != g_pickGen)) {
        boundGen = g_pickGen;
        // slot 0: the preview is the first key; -1 while the Pin tool shows the end shape
        Window::director.Bind(g_pickPoints, 0.0f, g_previewIndexOverride >= 0 ? -1 : 0);
        if(!g_pickIndices.empty())Window::director.SetSurface(g_pickIndices);
        g_directorBoundToPreview = true;
    }
    if (g_directorBoundToPreview && Window::renderMode == RenderMode::TriangleMorph) {
        bool aware=tl.segs[tl.selected].style.surfaceAware;
        if(Window::director.surfaceAware!=aware){Window::director.surfaceAware=aware;Window::director.InvalidateDelay();}
        Window::director.UpdateDelay(tl.segs[tl.selected].style.origin);
    }
}

void Window::idleCallback() {
    Cam->Update();

    static double lastTime = 0.0;
    double currentTime = glfwGetTime();
    float deltaTime = (lastTime == 0.0) ? 0.016f : (float)(currentTime - lastTime);
    lastTime = currentTime;

    deltaTime = glm::min(deltaTime, 0.05f);

    FormPreview::Tick(deltaTime);
    if (FormPreview::Active() || FormPreview::Preparing()) return;

    auto cpuStart = std::chrono::steady_clock::now();
    SyncTimelineKeys();
    PollSplatBake();
    PollTrueMorphBake();

    if (splatMorphActive) {
        // Animator only drives the timeline here; splat attributes are
        // interpolated below from the baked start/end keyframes.
        static std::vector<glm::vec3> unused;
        animator->Update(deltaTime, unused);

        // Splats play the timeline step by step, each in its own style:
        // progress is linear here, each splat eases itself (wave, then curves)
        animator->transportDuration = timeline.Total();
        MorphTimeline::Place place = timeline.Locate(animator->GetProgress());
        ActivateSplatSegment(std::min(place.seg, SplatSegCount() - 1));
        const auto& step = timeline.segs[std::clamp(ActiveSplatSeg(), 0, (int)timeline.segs.size() - 1)];
        const MorphStyle& style = step.style;
        float e = place.local;
        splatWave     = style.wave;
        splatCohesion = style.cohesion;
        g_splatMidGrow = style.midGrow;
        EnsureSplatDelay();

        if (renderMode == RenderMode::Hybrid) {
            g_hybridPlayback.Evaluate(g_splatSegs[ActiveSplatSeg()], step, splatDelay,
                                      splatAreaPreserve, e, splatCurrent);
        } else {
            // Each splat's clock this frame (SplatClockAt):
            //   cohesion: splats follow the neighbour-smoothed displacement and add
            //     their own correction late (g = e^cohesionExp grows slowly, then
            //     reaches 1); cohesion 0 -> g = e -> plain straight lines.
            //   grow: splats spread apart while travelling, so they grow a little
            //     mid-flight (exact size at both ends).
            //   heat wave: each splat starts when the wave reaches it (its delay).
            //   curves: then the style's timing curve (early / late blended by the delay).
            float cohesionExp = 1.0f + 4.0f * splatCohesion;
            bool smooth = splatSmoothDisp.size() == splatCurrent.size();
            bool hasDelay = splatDelay.size() == splatCurrent.size();
            bool wave = splatWave > 0.0f && hasDelay;
            float waveWidth = wave ? splatWave : 0.0f;

            // GPU path: splat_prep.comp runs the loop below for every splat
            g_splatE = e;
            splatRenderer->SetClock(waveWidth, cohesionExp, g_splatMidGrow, &style.early, &style.late);
            size_t cpuCount = SplatsOnGpu() ? 0 : splatCurrent.size();

            // Area-preserving size: each splat's tangent size also follows the OT
            // map's own area stretch, s_i^(4t(1-t)): 1 at both ends, s_i halfway.
            bool stretch = splatAreaPreserve && splatStretch.size() == splatCurrent.size();
            g_splatStretchOn = splatAreaPreserve ? 1.0f : 0.0f;

            const glm::vec3 camPos = glm::vec3(glm::inverse(Cam->GetViewMtx())[3]);
            for (size_t i = 0; i < cpuCount; ++i) {
                const Splat& a = splatStart[i];
                const Splat& b = splatEnd[i];
                Splat& s = splatCurrent[i];

                float delay = hasDelay ? splatDelay[i] : 0.0f;
                SplatClock clock = SplatClockAt(e, waveWidth, delay, cohesionExp, g_splatMidGrow,
                                                &style.early, &style.late);

                s = EvaluateSplat(a, b, smooth ? &splatSmoothDisp[i] : nullptr,
                                  stretch ? splatStretch[i] : 1.0f, clock);
                if (SplatRenderer::shDegree > 0 && (!SH::IsZero(a.sh) || !SH::IsZero(b.sh))) {
                    // view-dependent colour, turned with the splat (as in splat_prep.comp)
                    glm::vec3 local = glm::transpose(glm::mat3_cast(s.rot)) * glm::normalize(s.mean - camPos);
                    int deg = SplatRenderer::shDegree;
                    glm::vec3 ca = glm::max(a.color + SH::Eval(a.sh, deg, glm::mat3_cast(a.rot) * local), 0.0f);
                    glm::vec3 cb = glm::max(b.color + SH::Eval(b.sh, deg, glm::mat3_cast(b.rot) * local), 0.0f);
                    s.color = glm::clamp(glm::mix(ca, cb, clock.e), 0.0f, 1.0f);
                    s.sh    = SH::Zero();   // already in the colour
                } else {
                    s.color = glm::mix(a.color, b.color, clock.e);
                }
            }
        }
    } else if (trueMorphActive) {
        static std::vector<glm::vec3> unused;
        animator->transportDuration = timeline.Total();
        animator->Update(deltaTime, unused);
        UpdateTrueMorph(deltaTime);
    } else if (particleMorphActive) {
        animator->Update(deltaTime, particleSystem->transportPositions);
    }

    // Loop: start again once the end has shown (and, in Topology, settled)
    if (loopPlayback && (trueMorphActive || splatMorphActive) && animator->state == AnimationState::GAUSSIAN_B &&
        !animator->IsHeld() && (!trueMorphActive || g_morphShown == MorphShown::B))
        animator->Play();

    // after the animator, so particles show this frame's transport positions
    particleSystem->Update(deltaTime);
    SmoothMs(g_cpuUpdateMs, MsSince(cpuStart));
}

// With a Director tool active, draws the shown surface coloured by the
// director (warm = leaves early, cool = late; origin and pins as dots).
static void DrawDirectorOverlay() {
    const MorphTimeline& tl = Window::timeline;
    // which segment's pins, and which end of them, are on screen
    int seg = tl.selected;
    bool showB = g_previewIndexOverride >= 0 && g_previewIndexOverride == tl.keys[std::min(seg + 1, (int)tl.keys.size() - 1)];
    if (Window::trueMorphActive) {
        MorphTimeline::Place place = tl.Locate(Window::animator->GetProgress());
        seg = place.seg;
        showB = place.local >= 0.5f;
    }
    std::vector<glm::vec3> pins;
    for (const MorphPin& p : tl.segs[seg].pins) {
        pins.push_back(showB ? p.onB : p.onA);
        if (Window::trueMorphActive) pins.back().y += showB ? g_groundShift.y : g_groundShift.x;
    }

    static int lastGen = -1, lastVersion = -1;
    static size_t lastPins = (size_t)-1;
    static bool lastWaiting = false;
    static glm::vec3 lastOrigin(1e9f);
    const MorphDirector& d = Window::director;
    if (!g_overlayMesh) {
        g_overlayMesh = new MeshRenderer();
        g_overlayMesh->diffuseColor = Window::meshRenderer->diffuseColor;
    }
    if (lastGen != g_pickGen || lastVersion != d.DelayVersion() || lastPins != pins.size() ||
        lastWaiting != d.pinWaitingForB || lastOrigin != d.origin || !g_overlayMesh->isInitialized) {
        std::vector<glm::vec3> colors = d.OverlayColors(g_pickPoints, pins);
        if (lastGen == g_pickGen && g_overlayMesh->isInitialized &&
            g_overlayMesh->VertexCount() == (int)g_pickPoints.size())
            g_overlayMesh->UpdatePositions(g_pickPoints, colors);
        else
            g_overlayMesh->Initialize(g_pickPoints, g_pickIndices, colors);
        lastGen = g_pickGen; lastVersion = d.DelayVersion(); lastPins = pins.size();
        lastWaiting = d.pinWaitingForB; lastOrigin = d.origin;
    }
    g_overlayMesh->Draw(Window::shaderProgram, Cam->GetViewProjectMtx());
}

void Window::displayCallback(GLFWwindow* window) {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    if (FormPreview::Active()) {
        FormPreview::Draw(Cam->GetViewMtx(), Cam->GetProjectMtx());
    } else if (!FormPreview::Preparing()) {
    auto cpuStart = std::chrono::steady_clock::now();
    UpdateQuality();
    if (UsesSplats() && !splatMorphActive) UpdateSplatPreview();

    // GPU splats time their own passes (timer queries can't nest)
    SplatRenderer* gpuSet = UsesSplats() ? GpuSplatSet() : nullptr;
    if (!gpuSet) g_drawTimer->Begin();

    if (UsesSplats()) {
        if (gpuSet == splatRenderer)
            splatRenderer->DrawMorph(g_splatE, 1.0f, g_splatStretchOn, Cam->GetViewMtx(), Cam->GetProjectMtx());
        else if (gpuSet)   // a full capture: start == end, so the time doesn't matter.
                           // The preview is uploaded unscaled, so Splat Size is applied here.
            gpuSet->DrawMorph(0.0f, splatMorphActive ? 1.0f : splatSizeMul, 0.0f,
                              Cam->GetViewMtx(), Cam->GetProjectMtx());
        else
            splatRenderer->Draw(splatCurrent, Cam->GetViewMtx(), Cam->GetProjectMtx());
    } else if (renderMode == RenderMode::TriangleMorph && (trueMorphActive || meshIndexA > 0) &&
               OverlayActive()) {
        // a Director tool is active: the shown surface, coloured by when each part leaves
        if (!trueMorphActive) UpdateModePreview();
        DrawDirectorOverlay();
    } else if (renderMode == RenderMode::TriangleMorph && trueMorphActive) {
        if (g_sdfOnGpu && g_morphShown == MorphShown::Blend)
            g_gpuSdf->Draw(shaderProgram, Cam->GetViewProjectMtx(), meshRenderer->diffuseColor);
        else if (g_restTextured && g_morphShown != MorphShown::Blend)
            g_restMesh->Draw(shaderProgram, Cam->GetViewProjectMtx());
        else if (g_morphTexturedOn && g_morphShown == MorphShown::Blend)
            g_morphTextured->Draw(morphProgram, Cam->GetViewProjectMtx(), g_morphTexT);
        else
            meshRenderer->Draw(meshRenderer->IsMorphTarget() ? morphProgram : shaderProgram,
                               Cam->GetViewProjectMtx());
    } else if (renderMode == RenderMode::TriangleMorph && meshIndexA > 0) {
        // Topology preview: the source mesh as a solid surface
        UpdateModePreview();
        if (g_previewIsTextured && g_previewTextured)
            g_previewTextured->Draw(shaderProgram, Cam->GetViewProjectMtx());
        else if (g_previewMesh && g_previewMesh->isInitialized)
            g_previewMesh->Draw(shaderProgram, Cam->GetViewProjectMtx());
    } else {
        if (!particleMorphActive) UpdateModePreview();
        particleSystem->Draw(Cam->GetViewProjectMtx());
    }

    if (!gpuSet) g_drawTimer->End();
    SmoothMs(g_cpuDrawMs, MsSince(cpuStart));

    // Teach the quality bar how fast this GPU handles splats (once a second;
    // the timers are already smoothed)
    static double lastObserved = 0.0;
    if (gpuSet && glfwGetTime() - lastObserved > 1.0 &&
        gpuSet->PrepSortMs() >= 0.0 && gpuSet->DrawMs() >= 0.0) {
        lastObserved = glfwGetTime();
        g_perf.ObserveFrame(gpuSet->Count(), gpuSet->PrepSortMs() + gpuSet->DrawMs());
    }

    }
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    if (!hideGui) {
        ImGui::BeginDisabled(FormPreview::Preparing());
        Window::DrawMainGUI();
        if (!FormPreview::Active()) Window::DrawDirectorGUI();
        Window::DrawProjectGUI();    // project files and export, below Animation
        ImGui::EndDisabled();
        FormPreview::GUI(!morphBaking && !splatBaking && !g_projectExportBusy);
    }

    ImGui::Render();
    int display_w, display_h;
    glfwGetFramebufferSize(window, &display_w, &display_h);
    glViewport(0, 0, display_w, display_h);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

    if (!screenshotPath.empty()) {
        SaveScreenshot(screenshotPath, display_w, display_h);
        screenshotPath.clear();
    }

    glfwPollEvents();
    glfwSwapBuffers(window);
}

// Binary PPM (no image library needed); scripts convert it to PNG if wanted.
void Window::SaveScreenshot(const std::string& path, int w, int h) {
    std::vector<unsigned char> px((size_t)w * h * 3);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
    std::ofstream out(path, std::ios::binary);
    out << "P6\n" << w << " " << h << "\n255\n";
    for (int y = h - 1; y >= 0; --y)   // GL rows go bottom-up
        out.write((const char*)&px[(size_t)y * w * 3], (std::streamsize)w * 3);
    std::cout << "[Shot] " << path << "\n";
}

// OT pipeline

// Greedy approximate discrete OT: match each point in ptsA to the nearest
// unmatched point in ptsB. O(N^2) — fine for N <= 2000 on a single Bake click.
static std::vector<glm::vec3> GreedyDiscreteOT(
    const std::vector<glm::vec3>& ptsA,
    const std::vector<glm::vec3>& ptsB)
{
    int N = (int)std::min(ptsA.size(), ptsB.size());
    std::vector<bool>    used(ptsB.size(), false);
    std::vector<glm::vec3> result(N);

    for (int i = 0; i < N; i++) {
        float bestDist = 1e30f;
        int   bestJ    = 0;
        for (int j = 0; j < (int)ptsB.size(); j++) {
            if (used[j]) continue;
            glm::vec3 d = ptsA[i] - ptsB[j];
            float dist = glm::dot(d, d); // squared distance — avoids sqrt
            if (dist < bestDist) { bestDist = dist; bestJ = j; }
        }
        result[i]   = ptsB[bestJ];
        used[bestJ] = true;
    }
    return result;
}

// ---- Splat bake: runs on a background thread, reports progress ----
//
// One splat set travels the whole way: A's splats start exactly on A and each
// one lands on a *distinct* splat of B, so both ends are fully covered and no
// crossfade is needed. Both meshes get the same splat count; each mesh's splat
// size comes from its own surface area.

static const char* kBakeStageNames[] = {
    "Loading meshes", "Fitting mixtures", "Solving OT plan",
    "Mapping splats", "Matching splats", "Smoothing paths", "Done"
};
static const char* kMorphStageNames[] = {
    "Loading meshes", "Aligning shapes", "Matching surfaces", "Building distance field",
    "Finding topology changes", "Fitting meshes", "Done"
};
// Progress labels of the bake that is running (splat or topology)
static const char* const* g_stageNames = kBakeStageNames;
static int g_stageCount = 6;
static std::atomic<int> g_bakeStage{0};
static std::atomic<int> g_bakeDone{0};
static std::atomic<int> g_bakeTotal{1};

// Which of the timeline's steps the running bake is on (topology and splats)
static std::atomic<int> g_segBaking{0}, g_segTotal{1};

// When the bake and its current stage started (ms on the steady clock)
static std::atomic<long long> g_bakeStartMs{0}, g_stageStartMs{0};
static long long NowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

static void SetBakeStage(int stage, int total) {
    g_bakeDone  = 0;
    g_bakeTotal = std::max(1, total);
    g_bakeStage = stage;
    g_stageStartMs = NowMs();
}

// Everything the bake needs, copied when Bake is clicked so GUI changes
// during the bake can't affect it.
// Points on shape `index` (0 = the default blob, else meshPaths[index - 1]),
// whatever kind of shape it is: blob samples, mesh surface samples, or points
// drawn from a capture's splats. Empty if it can't be loaded.
static std::vector<glm::vec3> ParticleSamples(int index, int count, unsigned int seed) {
    if (index <= 0 || index > (int)Window::meshPaths.size()) {
        Gaussian blob;
        SetBlob(blob);
        return blob.Sample(count, seed);
    }
    const std::string& path = Window::meshPaths[index - 1];
    if (IsCapture(path)) {
        return SampleSplatSource(path, Window::plyOptions, count, seed);
    }
    std::vector<Triangle> tris;
    if (!LoadNormalized(path, tris)) return {};
    return MeshSampler::Sample(tris, count);
}

static std::future<std::vector<SplatBakeResult>> g_bakeFuture;   // one result per baked step
static int g_bakeEpoch  = 0;   // bumped by Clear / mode switches; a running bake is then dropped
static int g_bakeLaunchEpoch = 0;   // epoch when the running bake started

// What the scene's current bakes were made from: Bake with the same shapes and
// settings just plays them again instead of baking again
static std::string g_bakedSplatKey;   // empty = nothing baked
static std::string g_bakedMorphKey;
static std::string g_launchKey;       // the running bake's
static std::vector<Splat> g_restSplatsA, g_restSplatsB;   // full captures at rest (the preview reuses g_fullSplats[0])

static std::string SplatBakeKey(const SplatBakeSettings& st) {
    return CaptureKey(st.pathA, st.ply) + "|" + CaptureKey(st.pathB, st.ply) + "|" +
           std::to_string(st.splatCount) + "|" + std::to_string(st.sampleCount) + "|" +
           std::to_string(st.mixtureK) + "|" + std::to_string(st.sizeMul) + "|" +
           std::to_string(st.sinkhornEps) + "|" + std::to_string(st.posteriorTemp) + "|" +
           std::to_string(st.colorMatch)+"|"+std::to_string(st.curvatureSampling) +
           (st.hybrid ? (st.rigid ? "|hybrid-rigid" : "|hybrid-linear") : "|splats");
}

// The splat timeline: one bake per step (key k -> key k + 1), like Topology.
// Steps whose settings didn't change since the last bake are kept.
static std::vector<std::string>     g_splatSegKeys;
static std::vector<std::string>     g_splatLaunchKeys;
static std::vector<int>             g_splatLaunchIdx;   // steps the running bake computes
static int g_activeSplatSeg = -1;                       // step whose keyframes are loaded
static int g_splatBoundSeg  = -1;                       // step the director's delays belong to

// One step's settings. splatCount: the same for every step (the smallest
// capture on the timeline caps it), so a shared key has one set of splats.
static SplatBakeSettings SplatSettings(int k, int count) {
    const MorphTimeline& tl = Window::timeline;
    SplatBakeSettings st;
    st.pathA         = Window::meshPaths[tl.keys[k] - 1];
    st.pathB         = Window::meshPaths[tl.keys[k + 1] - 1];
    st.splatCount    = count;
    st.sampleCount   = Window::sampleCount;
    st.mixtureK      = Window::mixtureK;
    st.sizeMul       = Window::splatSizeMul;
    st.sinkhornEps   = Window::sinkhornEps;
    st.posteriorTemp = Window::posteriorTemp;
    st.colorMatch    = Window::colorMatch;st.curvatureSampling=curvatureSampling;
    st.ply           = Window::plyOptions;
    st.heatWave      = false;   // the director computes the delays (EnsureSplatDelay)
    st.hybrid        = Window::renderMode == RenderMode::Hybrid;
    st.rigid         = Window::rigidInBetweens;
    return st;
}

// The splat count for the whole timeline: the setting, capped by the
// smallest capture on it (as far as known; a bake learns the rest)
static int TimelineSplatCount() {
    int count = Window::splatCount;
    for (int key : Window::timeline.keys) {
        if (key <= 0 || key > (int)Window::meshPaths.size()) continue;
        const std::string& path = Window::meshPaths[key - 1];
        if (!IsCapture(path)) continue;
        auto it = g_cleanedCounts.find(CaptureKey(path, Window::plyOptions));
        if (it != g_cleanedCounts.end()) count = std::min(count, (int)it->second);
    }
    return count;
}

static bool TimelineBakeable();
static bool SplatTimelineBakeable() {
    if (Window::renderMode == RenderMode::Hybrid) return TimelineBakeable();
    for (int key : Window::timeline.keys)
        if (key <= 0 || key > (int)Window::meshPaths.size()) return false;
    return Window::timeline.keys.size() >= 2;
}

static int SplatSegCount()  { return (int)g_splatSegs.size(); }
static int ActiveSplatSeg() { return g_activeSplatSeg; }

// Puts step k's keyframes into the splat globals and on the GPU (main thread).
static void ActivateSplatSegment(int k) {
    if (k < 0 || k >= (int)g_splatSegs.size() || k == g_activeSplatSeg) return;
    const SplatBakeResult& r = g_splatSegs[k];
    g_activeSplatSeg        = k;
    Window::splatStart      = r.start;
    Window::splatEnd        = r.end;
    Window::splatSmoothDisp = r.smoothDisp;
    Window::splatStretch    = r.stretch;
    Window::splatDelay.clear();   // the director fills it (EnsureSplatDelay)
    Window::splatCurrent    = Window::splatStart;
    g_splatWaveCell         = r.waveCell;
    if (Window::gpuAvailable && !r.hybrid)
        Window::splatRenderer->UploadKeyframes(Window::splatStart, Window::splatEnd, Window::splatSmoothDisp,
                                               Window::splatStretch, Window::splatDelay);
}

// Starts the baked splat timeline from its first key
static void PlaySplatMorph() {
    g_activeSplatSeg = -1;
    g_splatBoundSeg  = -1;
    ActivateSplatSegment(0);
    // at rest: the first key's and the last key's full captures (if trimmed)
    g_restSplatsA = g_splatSegs.front().restA;
    g_restSplatsB = g_splatSegs.back().restB;
    if (Window::gpuAvailable) {
        g_fullSplats[0]->UploadKeyframes(g_restSplatsA, g_restSplatsA, {});   // empty = none
        g_fullSplats[1]->UploadKeyframes(g_restSplatsB, g_restSplatsB, {});
    }
    // The animator only provides the clock: progress 0..1 over the timeline
    Window::animator->InitializeWithEndPoints({}, {});
    Window::animator->transportDuration = Window::timeline.Total();
    Window::animator->StartTransport();
    Window::splatMorphActive    = true;
    Window::trueMorphActive     = false;
    Window::particleMorphActive = false;
}

void Window::BakeSplatTimeline() {
    if (splatBaking || morphBaking || !SplatTimelineBakeable()) return;
    timeline.SyncSegments();
    const int n = (int)timeline.segs.size();
    const int count = TimelineSplatCount();
    std::vector<SplatBakeSettings> todo;
    g_splatLaunchKeys.clear();
    g_splatLaunchIdx.clear();
    for (int k = 0; k < n; ++k) {
        SplatBakeSettings st = SplatSettings(k, count);
        std::string key = SplatBakeKey(st);
        g_splatLaunchKeys.push_back(key);
        bool have = std::find(g_splatSegKeys.begin(), g_splatSegKeys.end(), key) != g_splatSegKeys.end();
        if (!have) {
            g_splatLaunchIdx.push_back(k);
            todo.push_back(st);
        }
    }
    if (todo.empty()) {   // already baked: reorder what we have and play it again
        std::vector<SplatBakeResult> results;
        for (int k = 0; k < n; ++k)
            for (size_t j = 0; j < g_splatSegKeys.size(); ++j)
                if (g_splatSegKeys[j] == g_splatLaunchKeys[k]) { results.push_back(g_splatSegs[j]); break; }
        g_splatSegs    = std::move(results);
        g_splatSegKeys = g_splatLaunchKeys;
        PlaySplatMorph();
        return;
    }

    g_stageNames = kBakeStageNames;
    g_stageCount = 6;
    g_bakeStartMs = NowMs();
    SetBakeStage(0, 1);
    g_segBaking = 0;
    g_segTotal  = (int)todo.size();
    splatBaking  = true;
    g_bakeLaunchEpoch = g_bakeEpoch;
    g_bakeFuture = std::async(std::launch::async, [todo]() {
        std::vector<SplatBakeResult> out;
        for (size_t i = 0; i < todo.size(); ++i) {
            g_segBaking = (int)i;
            out.push_back(RunSplatBake(todo[i], [](int stage,int done,int total) {
                if(done==0) SetBakeStage(stage,total);
                g_bakeDone=done;
            }));
        }
        return out;
    });
}

// Called every frame: when the background bake has finished, take its steps
// and start the animation (main thread only).
void Window::PollSplatBake() {
    if (!splatBaking || !g_bakeFuture.valid()) return;
    if (g_bakeFuture.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;

    splatBaking = false;
    std::vector<SplatBakeResult> baked;
    try {
        baked = g_bakeFuture.get();
    } catch (const std::exception& ex) {
        std::cerr << "[Splats] bake failed: " << ex.what() << "\n";
        return;
    }
    for (const SplatBakeResult& res : baked) {
        if (!res.ok) {
            std::cerr << "[Splats] bake failed: " << res.status << "\n";
            return;
        }
        if (res.cleanedA > 0) RecordCleanedCount(CaptureKey(res.pathA, res.ply), res.cleanedA);
        if (res.cleanedB > 0) RecordCleanedCount(CaptureKey(res.pathB, res.ply), res.cleanedB);
    }
    // user pressed Reset or left Splats mode while the bake was running
    if (g_bakeLaunchEpoch != g_bakeEpoch || !UsesSplats()) return;

    double ms = 0.0;
    for (const SplatBakeResult& r : baked) {
        ms += r.ms;
        if (!r.hybrid) g_perf.ObserveBake((int)r.start.size(), r.ms - r.loadMs);
        std::cout << "[Splats] baked " << r.start.size() << " matched splats (" << r.pathA << " -> " << r.pathB
                  << "), K=" << mixtureK << ", mean match distance " << r.meanMatchDist << ", " << r.ms << " ms\n";
    }
    std::vector<SplatBakeResult> results(g_splatLaunchKeys.size());
    for (size_t k = 0; k < g_splatLaunchKeys.size(); ++k) {
        auto it = std::find(g_splatLaunchIdx.begin(), g_splatLaunchIdx.end(), (int)k);
        if (it != g_splatLaunchIdx.end()) {
            results[k] = std::move(baked[it - g_splatLaunchIdx.begin()]);
        } else {
            for (size_t j = 0; j < g_splatSegKeys.size(); ++j)
                if (g_splatSegKeys[j] == g_splatLaunchKeys[k]) { results[k] = g_splatSegs[j]; break; }
        }
    }
    g_splatSegs     = std::move(results);
    g_splatSegKeys  = g_splatLaunchKeys;
    g_bakedSplatKey = g_splatSegKeys.empty() ? "" : g_splatSegKeys[0];

    lastBakeMs     = (float)ms;
    g_refitQuality = true;
    PlaySplatMorph();
}

// The splats' delays come from the director: the style's origin (bottom,
// top, a clicked point) and any paint. Recomputed only when they change;
// the GPU keyframes carry them, so then those go up again.
static int g_splatDelayVersion = -1;
static void EnsureSplatDelay() {
    const std::vector<Splat>& start = Window::splatStart;
    if (start.empty()) return;
    MorphDirector& d = Window::director;
    int seg = std::max(g_activeSplatSeg, 0);
    if (d.Count() != start.size() || g_directorBoundToPreview || g_splatBoundSeg != seg) {
        std::vector<glm::vec3> pos(start.size());
        for (size_t i = 0; i < start.size(); ++i) pos[i] = start[i].mean;
        d.Bind(pos, g_splatWaveCell, seg);
        g_splatBoundSeg = seg;
        g_directorBoundToPreview = false;
        SetPickSurface(pos, {});
        g_splatDelayVersion = -1;
    }
    d.UpdateDelay(Window::timeline.segs[std::min(seg, (int)Window::timeline.segs.size() - 1)].style.origin);
    if (d.DelayVersion() == g_splatDelayVersion && Window::splatDelay.size() == start.size()) return;
    g_splatDelayVersion = d.DelayVersion();
    Window::splatDelay = d.Delay();
    if (Window::gpuAvailable && Window::renderMode == RenderMode::Splats)
        Window::splatRenderer->UploadKeyframes(start, Window::splatEnd, Window::splatSmoothDisp,
                                               Window::splatStretch, Window::splatDelay);
}

// What the preview worker hands back for a capture.
struct CapturePreview {
    std::vector<Splat> splats;   // what to show, unscaled (Splat Size is applied later)
    std::string countKey;        // CaptureKey of the capture
    size_t cleaned = 0;          // splats it kept after cleaning; 0 = the load failed
};

static const int kCpuPreviewMax = 50000;   // the CPU path sorts every frame, so show a subsample

// Runs on a worker. Loads through the bake's cache, so the bake won't parse
// the file again, and keeps at most maxCount splats.
static CapturePreview LoadCapturePreview(std::string path, PlyLoadOptions ply, int maxCount) {
    CapturePreview out;
    out.countKey = CaptureKey(path, ply);
    out.splats = LoadSplatPreview(path, ply, maxCount, out.cleaned);
    return out;
}

// Source A is a capture. A big .ply takes seconds to parse, so it loads on a
// worker and the window keeps running; nothing is shown until it lands. Once
// it's on screen, the Splat Size slider only rescales it: the GPU path applies
// it at draw time, the CPU path rescales its kept subsample.
// resume: we're coming back from another preview, so splatCurrent is stale.
static void UpdateCapturePreview(const std::string& path, bool gpu, bool resume) {
    static std::future<CapturePreview> pending;
    static std::string pendingKey, shownKey, failedKey;   // capture being loaded / on screen / unreadable
    static std::vector<Splat> cpuBase;                     // CPU path: the unscaled subsample
    static float shownSize = -1.0f;

    std::string key = CaptureKey(path, Window::plyOptions) + (gpu ? "|gpu|" : "|cpu|") +
                      std::to_string(splatPreviewGen);
    if (resume) shownSize = -1.0f;

    // a finished load: show it if it's still the one wanted
    if (pending.valid() && pending.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        CapturePreview p = pending.get();
        if (p.cleaned > 0) RecordCleanedCount(p.countKey, p.cleaned);
        if (pendingKey == key) {
            if (p.cleaned == 0) {
                failedKey = key;   // don't retry every frame
            } else {
                shownKey  = key;
                shownSize = -1.0f;
                if (gpu) g_fullSplats[0]->UploadKeyframes(p.splats, p.splats, {});
                else     cpuBase = std::move(p.splats);
            }
        }
        pendingKey.clear();
    }

    if (shownKey != key) {
        g_previewOnGpu = false;
        Window::splatCurrent.clear();
        if (!pending.valid() && key != failedKey) {
            pendingKey = key;
            int maxCount = gpu ? kSplatMax : kCpuPreviewMax;
            pending = std::async(std::launch::async, LoadCapturePreview, path, Window::plyOptions, maxCount);
        }
        return;
    }

    if (gpu) {
        g_previewOnGpu = true;
    } else if (shownSize != Window::splatSizeMul) {
        shownSize = Window::splatSizeMul;
        Window::splatCurrent = cpuBase;
        for (Splat& s : Window::splatCurrent) s.scale *= shownSize;
    }
}

// Show source A (mesh, capture or the default blob) as static splats until a
// morph is baked. Regenerates only when the inputs change.
void Window::UpdateSplatPreview() {
    static int   lastIndex = -1, lastCount = -1, lastGen = -1;
    static float lastSize  = -1.0f, lastCurvature = -1.0f;
    static bool  lastWasCapture = false;

    bool hasShape = meshIndexA > 0 && meshIndexA <= (int)meshPaths.size();
    if (hasShape && IsCapture(meshPaths[meshIndexA - 1])) {
        UpdateCapturePreview(meshPaths[meshIndexA - 1], useGpu && gpuAvailable, !lastWasCapture);
        lastWasCapture = true;
        lastIndex = -1;   // the mesh / blob preview must rebuild when we come back
        return;
    }
    lastWasCapture = false;
    g_previewOnGpu = false;

    if (lastIndex == meshIndexA && lastCount == splatCount && lastSize == splatSizeMul && lastCurvature == curvatureSampling &&
        lastGen == splatPreviewGen)
        return;
    lastIndex = meshIndexA; lastCount = splatCount; lastSize = splatSizeMul;
    lastCurvature = curvatureSampling;
    lastGen = splatPreviewGen;

    if (hasShape) {
        const MeshData* mesh = PreviewMesh(meshPaths[meshIndexA - 1]);
        if (!mesh) return;
        splatCurrent = SplatGenerator::FromMesh(*mesh, splatCount, splatSizeMul,
                                                SplatShapeSeed(meshPaths[meshIndexA - 1]), curvatureSampling);
    } else {
        // Blob: round splats sampled from the default isotropic Gaussian
        Gaussian blob;
        SetBlob(blob);
        auto pts = blob.Sample(splatCount);
        splatCurrent.assign(pts.size(), Splat());
        for (size_t i = 0; i < pts.size(); ++i) {
            splatCurrent[i].mean    = pts[i];
            splatCurrent[i].scale   = glm::vec3(0.04f * splatSizeMul);
            splatCurrent[i].color   = SplatGenerator::baseColor;
            splatCurrent[i].opacity = 0.5f;
        }
    }
}

void Window::ComputeOTAndSpawnParticles() {
    // meshIndex 0 = blob; 1..N = meshPaths[index-1]
    bool hasMeshA = (meshIndexA > 0 && meshIndexA <= (int)meshPaths.size());
    bool hasMeshB = (meshIndexB > 0 && meshIndexB <= (int)meshPaths.size());
    const std::string& pathA = hasMeshA ? meshPaths[meshIndexA - 1] : "";
    const std::string& pathB = hasMeshB ? meshPaths[meshIndexB - 1] : "";

    if (UsesSplats()) {
        BakeSplatTimeline();
        return;
    }
    splatMorphActive = false;
    trueMorphActive  = false;

    if (renderMode == RenderMode::TriangleMorph) {
        BakeTimeline();
        return;
    }

    // === Particles ===
    // Any shape to any shape (blob, mesh or capture) with any transport.
    ParticleTransport transport = particleTransport;
    if (transport == ParticleTransport::Auto)
        transport = (hasMeshA && hasMeshB) ? ParticleTransport::Greedy : ParticleTransport::Gaussian;

    std::vector<glm::vec3> ptsA = ParticleSamples(meshIndexA, particleCount, 42u);
    if (ptsA.empty()) return;

    if (transport == ParticleTransport::Greedy) {
        // Particles start exactly on A and end exactly on B; the matching IS the transport.
        std::vector<glm::vec3> ptsB = ParticleSamples(meshIndexB, particleCount, 43u);
        if (ptsB.empty()) return;
        auto endPts = GreedyDiscreteOT(ptsA, ptsB);
        ptsA.resize(endPts.size());
        particleSystem->SpawnAt(ptsA);
        animator->InitializeWithEndPoints(ptsA, endPts);
    } else {
        // Gaussian fits use more samples than there are particles, so the
        // map doesn't depend on the particle count. The blob keeps its exact
        // N(0, I) instead of a fit to samples.
        auto fit = [&](int index, unsigned int seed, Gaussian* g, std::vector<glm::vec3>& pts) {
            pts = ParticleSamples(index, sampleCount, seed);
            if (index <= 0) SetBlob(*g);
            else if (!pts.empty()) g->FitFromPoints(pts, false);
            return !pts.empty();
        };
        std::vector<glm::vec3> fitA, fitB;
        if (!fit(meshIndexA, 44u, gaussianA, fitA) || !fit(meshIndexB, 45u, gaussianB, fitB)) return;

        if (transport == ParticleTransport::Gaussian) {
            delete otMap;
            otMap = new OTMap(OptimalTransport::Compute(*gaussianA, *gaussianB));
            particleSystem->SpawnAt(ptsA);
            animator->Initialize(ptsA, *otMap);
        } else {
            // Mixture: K parts on each side, a Sinkhorn plan between the parts
            // (Bures cost), and every particle carried by its parts' maps.
            GaussianMixture mixA, mixB;
            if (meshIndexA <= 0) mixA.FromSingle(*gaussianA); else mixA.Fit(fitA, particleMixtureK);
            if (meshIndexB <= 0) mixB.FromSingle(*gaussianB); else mixB.Fit(fitB, particleMixtureK);
            MixtureOTMap map = OptimalTransport::ComputeMixture(mixA, mixB, sinkhornEps, posteriorTemp);
            std::vector<glm::vec3> endPts(ptsA.size());
            ParallelFor((int)ptsA.size(), [&](int i) {
                Eigen::Matrix3d J;
                OptimalTransport::ApplyMixture(map, ptsA[i], endPts[i], J);
            });
            particleSystem->SpawnAt(ptsA);
            animator->InitializeWithEndPoints(ptsA, endPts);
        }
    }
    particleSystem->useOTPositions = true;
    animator->StartTransport();
    particleMorphActive = true;
}

// ---- True morph: one surface going from A to B ----
//
// Shared topology: use the original vertex pairs when welded triangle order
// matches. Otherwise Gaussian OT aligns a template for surface fitting.
//
// SDF: for every other pair, blend OT-aligned signed distance fields and
// re-mesh each frame. Holes and parts can appear and disappear.
//
// Either way the real meshes are shown exactly at t = 0 and t = 1.

// The baked Piecewise morph (main thread)
static PiecewiseMorph g_piecewise;
static RigidInterp    g_rigid;        // rigid in-betweens of the active shared step (built on first use)
bool Window::rigidInBetweens = true;
bool Window::sphereMatch = true;
bool Window::groundBase = false;
bool Window::matchOrder = TrueMorphSettings{}.matchOrder;
static bool g_morphPiecewise = false;
static int  g_pieceShown = -1;   // segment the mesh renderer holds

// The slow part of a topology bake. Runs on a background thread, so it only
// touches its own data (no GL, no Window state).
static std::string PinKey(const std::vector<MorphPin>& pins) {
    std::string k;
    char buf[160];
    for (const MorphPin& p : pins) {
        snprintf(buf, sizeof(buf), "|pin%.4f,%.4f,%.4f:%.4f,%.4f,%.4f",
                 p.onA.x, p.onA.y, p.onA.z, p.onB.x, p.onB.y, p.onB.z);
        k += buf;
    }
    return k;
}

// The timeline bake: one TrueMorphResult per segment (key k -> key k + 1).
// Segments whose settings didn't change since the last bake are kept.
static std::future<std::vector<TrueMorphResult>> g_morphFuture;
static std::vector<int>         g_launchBakeIdx;   // segments the running bake computes
static std::vector<std::string> g_launchSegKeys;   // every segment's key at launch
static std::vector<TrueMorphResult> g_segResults;  // baked segments (CPU data)
static std::vector<std::string>     g_segKeys;
static int g_activeSeg = -1;                       // segment whose data is in the g_morph* globals

static std::string MorphBakeKey(const TrueMorphSettings& st) {
    return st.pathA + "|" + st.pathB + "|" + std::to_string((int)st.method) + "|" +
           std::to_string(st.sdfResolution) + "|" + std::to_string(st.sampleCount) + "|" + std::to_string(st.seed) + "|" +
           std::to_string(st.spectralWeight)+"|"+std::to_string(st.fitStiffness) + "|" + std::to_string((int)st.fitCotan) + "|" +
           std::to_string(st.mixtureK) + "|" + std::to_string(st.sinkhornEps) + "|" +
           std::to_string(st.posteriorTemp) + "|" +
           std::to_string(st.fallbackColor.x) + "," + std::to_string(st.fallbackColor.y) + "," +
           std::to_string(st.fallbackColor.z) + PinKey(st.pins) + (st.sphereMatch ? "|sphere" : "") +
           (st.matchOrder ? "|order" : "") + (st.groundBase ? "|floor:" + st.groundReference : "");
}

// Puts segment k's baked data into the g_morph* globals the playback uses,
// and does its GL uploads (main thread only). Switching segments while the
// timeline plays costs one upload, at the key between them.
static void ActivateSegment(int k) {
    if (k < 0 || k >= (int)g_segResults.size() || k == g_activeSeg) return;
    const TrueMorphResult& res = g_segResults[k];
    g_activeSeg     = k;
    g_morphA        = res.a;
    g_morphB        = res.b;
    g_morphShared   = res.shared;
    g_sharedIndices = res.sharedIndices;
    g_sharedStart   = res.sharedStart;
    g_sharedEnd     = res.sharedEnd;
    g_groundShift   = res.groundShift;
    g_sharedCurrent = g_sharedStart;
    g_colorsA            = res.colorsA;
    g_colorsB            = res.colorsB;
    g_sharedColorStart   = res.sharedColorStart;
    g_sharedColorEnd     = res.sharedColorEnd;
    g_sharedColorCurrent = g_sharedColorStart;
    g_dataA              = res.dataA;
    g_dataB              = res.dataB;
    g_restTextured       = false;
    g_morphTextures.Clear();   // the old meshes' images (g_restMesh re-initializes on demand)
    // the textured in-between surface
    g_morphTexturedOn = res.shared && !res.sharedCorners.empty();
    if (g_morphTexturedOn) {
        if (!g_morphTextured) g_morphTextured = new MorphTexturedRenderer();
        g_morphTextured->Initialize(g_sharedStart, g_sharedEnd, g_sharedIndices,
                                    g_sharedColorStart, g_sharedColorEnd, res.sharedCorners, g_dataA, g_dataB,
                                    g_morphTextures);
        g_morphTexturedOn = g_morphTextured->IsInitialized();
    }
    g_rigid.Clear();
    g_morphPiecewise = res.piecewise;
    g_piecewise      = res.pieces;
    g_pieceShown     = -1;
    if (!res.shared) {
        g_sdfMorph = res.sdf;
        if (Window::gpuAvailable) g_gpuSdf->Upload(g_sdfMorph, res.sdfVertCap, res.sdfIndexCap);
    }
    *Window::gaussianA = res.gA;
    *Window::gaussianB = res.gB;
    delete Window::otMap;
    Window::otMap = res.matchedByOrder ? nullptr : new OTMap(res.map);

    // The director drives the shared template's vertices, one time each
    if (res.shared) {
        Window::director.Bind(g_sharedStart, 0.0f, k);
        Window::director.SetSurface(g_sharedIndices);
        g_directorBoundToPreview = false;
    }
    g_morphShown = MorphShown::None;
    g_lastSdfT   = -1.0f;
    g_sdfOnGpu   = false;
}

// Starts the baked timeline from its first key (after a bake, or Bake again unchanged)
static void PlayTrueMorph() {
    // The animator only provides the clock: progress 0..1 over the whole
    // timeline (each segment eases itself with its style's curves)
    Window::animator->InitializeWithEndPoints({}, {});
    Window::animator->transportDuration = Window::timeline.Total();
    Window::animator->StartTransport();
    g_activeSeg                 = -1;
    ActivateSegment(0);
    Window::trueMorphActive     = true;
    Window::particleMorphActive = false;
    Window::UpdateTrueMorph();
}

// One segment's settings: key k -> key k + 1, with that segment's pins
static TrueMorphSettings SegmentSettings(int k) {
    TrueMorphSettings st;
    const MorphTimeline& tl = Window::timeline;
    st.pathA         = Window::meshPaths[tl.keys[k] - 1];
    st.pathB         = Window::meshPaths[tl.keys[k + 1] - 1];
    st.method        = Window::morphMethod;
    st.sdfResolution = Window::sdfResolution;
    st.sampleCount   = Window::sampleCount;
    st.seed          = g_projectSeed;
    st.fitStiffness  = Window::fitStiffness;
    st.fitCotan      = Window::fitCotan;st.spectralWeight=spectralWeight;
    st.mixtureK      = Window::morphMixtureK;
    st.sinkhornEps   = Window::sinkhornEps;
    st.posteriorTemp = Window::posteriorTemp;
    st.fallbackColor = glm::sqrt(Window::meshRenderer->diffuseColor);   // shader.frag's grey, as a display value
    st.pins          = tl.segs[k].pins;
    st.sphereMatch   = Window::sphereMatch;
    st.matchOrder    = Window::matchOrder;
    st.groundBase    = Window::groundBase;
    if (st.groundBase) st.groundReference = Window::meshPaths[tl.keys.front() - 1];
    return st;
}

// True if every key of the timeline is a mesh (not the blob or a capture).
static bool TimelineBakeable() {
    for (int key : Window::timeline.keys) {
        if (key <= 0 || key > (int)Window::meshPaths.size()) return false;
        if (IsCapture(Window::meshPaths[key - 1])) return false;
    }
    return Window::timeline.keys.size() >= 2;
}

// Starts the timeline bake on a background thread (every segment that
// changed); PollTrueMorphBake picks up the result, so the UI keeps running.
void Window::BakeTimeline() {
    if (splatBaking || morphBaking || !TimelineBakeable()) return;
    timeline.SyncSegments();

    int n = (int)timeline.segs.size();
    std::vector<TrueMorphSettings> todo;
    g_launchSegKeys.clear();
    g_launchBakeIdx.clear();
    for (int k = 0; k < n; ++k) {
        TrueMorphSettings st = SegmentSettings(k);
        std::string key = MorphBakeKey(st);
        g_launchSegKeys.push_back(key);
        bool have = k < (int)g_segKeys.size() && g_segKeys[k] == key;
        // an unchanged segment may sit at another place in the timeline now
        for (size_t j = 0; !have && j < g_segKeys.size(); ++j) have = g_segKeys[j] == key;
        if (!have) {
            g_launchBakeIdx.push_back(k);
            todo.push_back(st);
        }
    }
    if (todo.empty()) {   // already baked: reorder what we have and play it again
        std::vector<TrueMorphResult> results;
        for (int k = 0; k < n; ++k)
            for (size_t j = 0; j < g_segKeys.size(); ++j)
                if (g_segKeys[j] == g_launchSegKeys[k]) { results.push_back(g_segResults[j]); break; }
        g_segResults = std::move(results);
        g_segKeys    = g_launchSegKeys;
        PlayTrueMorph();
        return;
    }

    g_stageNames = kMorphStageNames;
    g_stageCount = 6;
    g_bakeStartMs = NowMs();
    SetBakeStage(0, 1);
    g_segBaking = 0;
    g_segTotal  = (int)todo.size();
    morphBaking       = true;
    trueMorphActive   = false;
    g_bakeLaunchEpoch = g_bakeEpoch;
    g_morphFuture = std::async(std::launch::async, [todo]() {
        std::vector<TrueMorphResult> out;
        for (size_t i = 0; i < todo.size(); ++i) {
            g_segBaking = (int)i;
            out.push_back(RunTrueMorphBake(todo[i], [](int stage, int done, int total) {
                if (g_bakeStage.load() != stage) SetBakeStage(stage, total);
                g_bakeTotal = total; g_bakeDone = done;
            }));
        }
        return out;
    });
}

// Called every frame: when the timeline bake has finished, take its results
// and start the animation (main thread only, since it makes GL calls).
void Window::PollTrueMorphBake() {
    if (!morphBaking || !g_morphFuture.valid()) return;
    if (g_morphFuture.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;

    morphBaking = false;
    std::vector<TrueMorphResult> baked;
    try {
        baked = g_morphFuture.get();
    } catch (const std::exception& ex) {
        morphStatus = std::string("Bake failed: ") + ex.what();
        std::cerr << "[Morph] " << morphStatus << "\n";
        return;
    }
    for (const TrueMorphResult& r : baked) {
        if (!r.ok) {
            morphStatus = "Bake failed: " + r.status;
            return;
        }
    }
    // user pressed Clear or left Topology mode while the bake was running
    if (g_bakeLaunchEpoch != g_bakeEpoch || renderMode != RenderMode::TriangleMorph) return;

    // the new timeline: fresh bakes where needed, earlier ones elsewhere
    std::vector<TrueMorphResult> results(g_launchSegKeys.size());
    for (size_t k = 0; k < g_launchSegKeys.size(); ++k) {
        auto it = std::find(g_launchBakeIdx.begin(), g_launchBakeIdx.end(), (int)k);
        if (it != g_launchBakeIdx.end()) {
            results[k] = std::move(baked[it - g_launchBakeIdx.begin()]);
        } else {
            for (size_t j = 0; j < g_segKeys.size(); ++j)
                if (g_segKeys[j] == g_launchSegKeys[k]) { results[k] = g_segResults[j]; break; }
        }
    }
    g_segResults    = std::move(results);
    g_segKeys       = g_launchSegKeys;
    g_bakedMorphKey = g_launchSegKeys.empty() ? "" : g_launchSegKeys[0];

    morphStatus.clear();
    for (size_t k = 0; k < g_segResults.size(); ++k) {
        if (g_segResults.size() > 1) morphStatus += "[" + std::to_string(k + 1) + "] ";
        morphStatus += g_segResults[k].status;
        if (k + 1 < g_segResults.size()) morphStatus += "\n";
    }
    PlayTrueMorph();
}

// Gets this frame's surface ready to draw: the real A or B mesh at the ends
// of the timeline, the in-between surface everywhere else.
//   Shared topology, GPU: both shapes are uploaded once, the vertex shader
//     blends them (morph.vert); per frame only morphT changes.
//   SDF, GPU: GpuSDFMorph re-meshes in compute shaders, drawn indirectly.
//   CPU paths (useGpu off or no GL 4.3): the original lerp / surface nets.
void Window::UpdateTrueMorph(float dt) {
    if (g_segResults.empty()) return;
    bool gpu = useGpu && gpuAvailable;

    // Where the timeline is: which segment, how far through it, in what style.
    // While the clock is held (Seek / scrubbing) the springs rest on their
    // targets, so a scrubbed frame always looks the same.
    float progress = animator->GetProgress();
    MorphTimeline::Place place = timeline.Locate(progress);
    ActivateSegment(place.seg);
    const MorphStyle& style = timeline.segs[place.seg].style;
    float local = place.local;
    bool held = animator->IsHeld();
    float springDt = held ? 0.0f : dt;

    // counts from a few frames ago; re-mesh if the GPU buffers had to grow
    if (!g_morphShared && g_gpuSdf->IsReady() && g_gpuSdf->PollStats())
        g_lastSdfT = -1.0f;

    // Shared topology: one time per template vertex (wave, curves, springs)
    const std::vector<float>* u = nullptr;
    if (g_morphShared && director.Count() == g_sharedStart.size()) {
        if(director.surfaceAware!=style.surfaceAware){director.surfaceAware=style.surfaceAware;director.InvalidateDelay();}
        director.UpdateDelay(style.origin);
        u = &director.Evaluate(local, springDt, style);
    }
    bool settled = !u || director.Settled();

    MorphShown want = MorphShown::Blend;
    if (progress <= 0.0f && !animator->IsTransporting() && settled)
        want = MorphShown::A;
    else if (progress >= 1.0f && !animator->IsTransporting() && settled)
        want = MorphShown::B;

    if (want != MorphShown::Blend) {
        if (g_morphShown != want) {
            const IndexedMesh& m = (want == MorphShown::A) ? g_morphA : g_morphB;
            meshRenderer->Initialize(m.verts, m.indices, (want == MorphShown::A) ? g_colorsA : g_colorsB);
            // a coloured original is shown as itself, textures and all
            const MeshData& data = (want == MorphShown::A) ? g_dataA : g_dataB;
            g_restTextured = data.HasAppearance();
            if (g_restTextured) {
                if (!g_restMesh) g_restMesh = new TexturedMeshRenderer();
                g_restMesh->Initialize(data, g_morphTextures);
            }
            g_morphShown = want;
            SetPickSurface(m.verts, m.indices);
        }
        return;
    }
    g_restTextured = false;

    if (g_morphShared) {
        float t = u ? 0.0f : style.early.Eval(local);   // no director: one time for all
        bool tools = director.tool != MorphDirector::Tool::Navigate;

        // Rigid in-betweens: every triangle turns and stretches on its own
        // way from start to end, and the vertices are solved to fit them
        // (RigidInterp), so turning parts keep their size instead of
        // collapsing on the straight lines. CPU positions, real normals.
        if (rigidInBetweens && !g_rigid.Ready())
            g_rigid.Build(g_sharedStart, g_sharedEnd, g_sharedIndices);
        const auto floorY = g_segResults[place.seg].floorY;
        if ((rigidInBetweens && g_rigid.Ready()) || style.volume>0 || style.flow!=0 || floorY) {
            static std::vector<float> uniform;
            if (!u) uniform.assign(g_sharedStart.size(), t);
            const std::vector<float>& times = u ? *u : uniform;
            EvaluateSharedMorph(g_sharedStart, g_sharedEnd, times, style.sag, rigidInBetweens?&g_rigid:nullptr, g_sharedCurrent);
            try { ApplyGeometryStyle(g_sharedStart,g_sharedEnd,g_sharedIndices,local,style,g_sharedCurrent); }
            catch(const std::exception& e) { static std::string last; if(last!=e.what()){last=e.what();std::cerr<<"[Geometry] "<<last<<"\n";} }
            if (floorY) PlaceOnFloor(g_sharedCurrent, *floorY);
            if (tools) SetPickSurface(g_sharedCurrent, g_sharedIndices);
            if (g_morphTexturedOn) {   // positions from the solve, textures still blend by time
                g_morphTextured->SetPositions(g_sharedCurrent, g_sharedIndices);
                g_morphTextured->SetVertexTimes(times);
                g_morphTextured->sag = 0.0f;   // already in the positions
                g_morphTexT  = t;
                g_morphShown = MorphShown::Blend;
                return;
            }
            for (size_t i = 0; i < g_sharedColorCurrent.size(); ++i)
                g_sharedColorCurrent[i] = glm::mix(g_sharedColorStart[i], g_sharedColorEnd[i],
                                                   glm::clamp(times[i], 0.0f, 1.0f));
            if (g_morphShown != MorphShown::Blend || meshRenderer->IsMorphTarget()) {
                meshRenderer->Initialize(g_sharedCurrent, g_sharedIndices, g_sharedColorCurrent);
                g_morphShown = MorphShown::Blend;
            } else {
                meshRenderer->UpdatePositions(g_sharedCurrent, g_sharedColorCurrent);
            }
            return;
        }
        if (g_morphTexturedOn) g_morphTextured->ClearPositions();

        // the CPU positions: for the CPU path, and for the tools to pick from
        if (!gpu || tools) {
            std::vector<float> uniform;
            if (!u) uniform.assign(g_sharedStart.size(), t);
            EvaluateSharedMorph(g_sharedStart, g_sharedEnd, u ? *u : uniform, style.sag, nullptr, g_sharedCurrent);
            if (tools) SetPickSurface(g_sharedCurrent, g_sharedIndices);
        }
        // textured: the vertex shader blends the shapes, the fragment shader
        // the two textures (needs only GL 3.3, so on the CPU path too)
        if (g_morphTexturedOn) {
            if (u) g_morphTextured->SetVertexTimes(*u);
            else   g_morphTextured->ClearVertexTimes();
            g_morphTextured->sag = style.sag;
            g_morphTexT  = t;
            g_morphShown = MorphShown::Blend;
            return;
        }
        if (gpu) {
            if (g_morphShown != MorphShown::Blend || !meshRenderer->IsMorphTarget()) {
                meshRenderer->InitializeMorph(g_sharedStart, g_sharedEnd, g_sharedIndices,
                                              g_sharedColorStart, g_sharedColorEnd);
                g_morphShown = MorphShown::Blend;
            }
            if (u) meshRenderer->SetVertexTimes(*u);
            else   meshRenderer->ClearVertexTimes();
            meshRenderer->sag    = style.sag;
            meshRenderer->morphT = t;
            return;
        }
        for (size_t i = 0; i < g_sharedColorCurrent.size(); ++i) {
            float ui = u ? (*u)[i] : t;
            g_sharedColorCurrent[i] = glm::mix(g_sharedColorStart[i], g_sharedColorEnd[i], glm::clamp(ui, 0.0f, 1.0f));
        }
        if (g_morphShown != MorphShown::Blend || meshRenderer->IsMorphTarget()) {
            meshRenderer->Initialize(g_sharedCurrent, g_sharedIndices, g_sharedColorCurrent);
            g_morphShown = MorphShown::Blend;
        } else {
            meshRenderer->UpdatePositions(g_sharedCurrent, g_sharedColorCurrent);
        }
        return;
    }

    // Piecewise and SDF re-mesh the whole surface at one time, so they take
    // the style's curve for that time (no per-point wave). Re-mesh only when t
    // moved (an overshooting curve is clamped: there's no surface past A or B).
    float t = glm::clamp(style.early.Eval(local), 0.0f, 1.0f);

    // Piecewise: the segment's mesh, between its fitted keyframes (CPU; the
    // meshes are small, and switching segments swaps the connectivity)
    if (g_morphPiecewise && !g_piecewise.segments.empty()) {
        if (g_morphShown == MorphShown::Blend && t == g_lastSdfT) return;
        int seg = g_piecewise.SegmentAt(t);
        static std::vector<glm::vec3> pos, col;
        g_piecewise.Evaluate(seg, t, pos, col);
        if (g_morphShown != MorphShown::Blend || seg != g_pieceShown || meshRenderer->IsMorphTarget())
            meshRenderer->Initialize(pos, g_piecewise.segments[seg].indices, col);
        else
            meshRenderer->UpdatePositions(pos, col);
        SetPickSurface(pos, g_piecewise.segments[seg].indices);
        g_pieceShown = seg;
        g_sdfOnGpu   = false;
        g_morphShown = MorphShown::Blend;
        g_lastSdfT   = t;
        return;
    }
    bool onGpu = gpu && g_gpuSdf->IsReady();
    if (g_morphShown == MorphShown::Blend && t == g_lastSdfT && onGpu == g_sdfOnGpu) return;
    if (onGpu) {
        g_morphTimer->Begin();
        g_gpuSdf->Extract(t);
        g_morphTimer->End();
        // the surface lives on the GPU: pick from the nearer end's real mesh
        const IndexedMesh& m = (t < 0.5f) ? g_morphA : g_morphB;
        SetPickSurface(m.verts, m.indices);
    } else {
        std::vector<glm::vec3> verts, colors;
        std::vector<unsigned int> indices;
        g_sdfMorph.Extract(t, verts, indices, &colors);
        if (!indices.empty()) {
            meshRenderer->Initialize(verts, indices, colors);
            SetPickSurface(verts, indices);
        }
    }
    g_sdfOnGpu   = onGpu;
    g_morphShown = MorphShown::Blend;
    g_lastSdfT   = t;
}

// Checks the GPU path against the CPU one at the current state (reads GPU
// results back, so it stalls; only for the Verify button).
static void VerifyGpuAgainstCpu() {
    char buf[256];
    if (Window::renderMode == RenderMode::TriangleMorph && Window::trueMorphActive) {
        if (g_morphPiecewise) {
            g_verifyText = "Piecewise: keyframe meshes are interpolated on the CPU, nothing to compare.";
            return;
        }
        if (g_morphShared) {
            g_verifyText = "Shared topology: both paths compute start + t (end - start) per vertex "
                           "(GPU in morph.vert), nothing to read back.";
            return;
        }
        if (!g_gpuSdf->IsReady()) { g_verifyText = "GPU SDF not uploaded."; return; }
        float t = (g_lastSdfT >= 0.0f) ? g_lastSdfT : 0.5f;
        g_gpuSdf->Extract(t);
        int gv, gt;
        bool overflow;
        g_gpuSdf->ReadCountsNow(gv, gt, overflow);
        std::vector<glm::vec3> verts;
        std::vector<unsigned int> indices;
        g_sdfMorph.Extract(t, verts, indices);
        int cv = (int)verts.size(), ct = (int)indices.size() / 3;
        snprintf(buf, sizeof(buf), "SDF t=%.3f: GPU %d verts / %d tris, CPU %d / %d (%+.2f%% tris)%s",
                 t, gv, gt, cv, ct, ct ? 100.0 * (gt - ct) / ct : 0.0,
                 overflow ? ", GPU overflowed" : "");
        g_lastSdfT = -1.0f;   // re-extract normally next frame
    } else if (Window::renderMode == RenderMode::Splats && Window::splatMorphActive && SplatsOnGpu()) {
        std::vector<uint32_t> keys;
        bool ok = Window::splatRenderer->CheckGpuSortOrder(&keys);
        size_t culled = std::count(keys.begin(), keys.end(), 0xFFFFFFFFu);
        snprintf(buf, sizeof(buf), "GPU sort %s: %zu splats, back to front, each once (%zu culled)",
                 ok ? "OK" : "FAILED", keys.size(), culled);
    } else {
        snprintf(buf, sizeof(buf), "Bake a Topology (SDF) or Splats morph with GPU playback on first.");
    }
    g_verifyText = buf;
    std::cout << "[Verify] " << g_verifyText << "\n";
}

// Stop every morph and drop any bake still running, so the display goes back
// to the static preview of the current source. Used by Clear, mode switches
// and source changes.
static void StopAllMorphs() {
    Window::animator->Reset();
    Window::particleSystem->useOTPositions = false;
    Window::trueMorphActive     = false;
    Window::particleMorphActive = false;
    g_bakeEpoch++;   // a bake still running is discarded
    if (Window::splatMorphActive) {
        Window::splatMorphActive = false;
        splatPreviewGen++;
    }
    g_previewIndexOverride = -1;
    Window::director.pinWaitingForB = false;
    g_previewGen++;
}

static std::string g_modelError;

// Return the original index on cancel or failure so the bake and pins stay intact.
static int BrowseModel(int current) {
    namespace fs = std::filesystem;
    static std::string lastFolder = "meshes/";
    g_modelError.clear();
    try {
        // When replacing a bundled model, start where the previous model was picked.
        auto initial = lastFolder;
        if (current > 0 && fs::u8path(Window::meshPaths[current - 1]).is_absolute())
            initial = Window::meshPaths[current - 1];
        auto path = PickFile(glfwGetCurrentContext(), FilePick::LoadModel, initial);
        if (!path) return current;
        const auto file = fs::u8path(*path);
        if (!ModelFile::IsSupported(*path) || !fs::is_regular_file(file))
            throw std::runtime_error("Choose an OBJ, GLB, glTF or PLY file.");
        // Check only the header of a capture. Large splat clouds load on a worker.
        if (IsCapture(*path) ? !PlyLoader::CountSplats(*path) : !PreviewMesh(*path))
            throw std::runtime_error("Could not read model " + file.filename().u8string());
        lastFolder = (file.parent_path() / "").u8string();
        return RegisterModel(*path);
    } catch (const std::exception& e) {
        g_modelError = e.what();
        return current;
    }
}

// Browse is an action, separate from the blob (0) and the one-based model list.
static bool DrawShapeCombo(const char* label, int& meshIndex) {
    const auto& names = Window::meshNames;
    const char* preview = meshIndex > 0 ? names[meshIndex - 1].c_str() : "Gaussian blob";
    if (!ImGui::BeginCombo(label, preview)) return false;
    const bool browse = ImGui::Selectable("Browse...");
    ImGui::SetItemDefaultFocus();  // keep Browse visible even for a long model list
    ImGui::SetItemTooltip("Open an OBJ, GLB, glTF or PLY file");
    ImGui::Separator();
    int next = meshIndex;
    for (int i = 0; i <= int(names.size()); ++i) {
        ImGui::PushID(i);  // different folders can contain the same filename
        if (ImGui::Selectable(i ? names[i - 1].c_str() : "Gaussian blob", meshIndex == i)) next = i;
        if (i) ImGui::SetItemTooltip("%s", Window::meshPaths[i - 1].c_str());
        ImGui::PopID();
    }
    ImGui::EndCombo();
    if (browse) next = BrowseModel(meshIndex);
    if (next == meshIndex) return false;
    g_modelError.clear();
    meshIndex = next;
    return true;
}

static void HintText(const char* text) {
    ImGui::TextDisabled("%s", text);
}

double Window::RigidSolveMs() { return g_rigid.Ready() ? g_rigid.lastMs : -1.0; }

// One line per baked step: how it was built and how good it is (--bench).
void Window::BenchReport(const std::string& label) {
    for (size_t k = 0; k < g_segResults.size(); ++k) {
        const TrueMorphResult& r = g_segResults[k];
        const char* kind = r.shared ? "shared" : r.piecewise ? "piecewise" : "sdf";
        // How far the SDF surface at t = 0 / 1 lies from the real meshes ("softness")
        float sdfMean[2] = { -1.0f, -1.0f }, sdfMax[2] = { -1.0f, -1.0f };
        if (!r.shared) {
            for (int end = 0; end < 2; ++end) {
                std::vector<glm::vec3> v;
                std::vector<unsigned int> idx;
                r.sdf.Extract((float)end, v, idx);
                SurfaceBVH bvh;
                bvh.Build(MeshTopology::ToTriangles(end == 0 ? r.a : r.b));
                double sum = 0.0;
                float mx = 0.0f;
                for (const glm::vec3& p : v) {
                    float d = std::sqrt(bvh.Closest(p).dist2);
                    sum += d;
                    mx = std::max(mx, d);
                }
                if (!v.empty()) { sdfMean[end] = (float)(sum / v.size()); sdfMax[end] = mx; }
            }
        }
        printf("[Bench] %s step %zu: %s folds=%d inverted=%d fitErr=%.5f sdfErr(t0)=%.5f/%.5f sdfErr(t1)=%.5f/%.5f fitMs=%.0f bakeMs=%.0f\n",
               label.c_str(), k + 1, kind, r.folds, r.inverted, r.fitError, sdfMean[0], sdfMax[0], sdfMean[1], sdfMax[1],
               r.fitMs, r.bakeMs);
    }
    fflush(stdout);
}

// ---- Bake progress ----

// How far the running bake is, 0..1, over all the steps it bakes. Within a
// topology step the stages are weighted by how long they usually take
// (the Piecewise mesh fits dominate).
static float BakeFraction() {
    int stage = g_bakeStage.load();
    float f = glm::clamp((float)g_bakeDone.load() / (float)std::max(1, g_bakeTotal.load()), 0.0f, 1.0f);
    if (g_stageNames != kMorphStageNames) {   // splats: equal stages, per step
        int steps = std::max(1, g_segTotal.load());
        float step = glm::clamp((stage + f) / (float)g_stageCount, 0.0f, 1.0f);
        return glm::clamp((g_segBaking.load() + step) / (float)steps, 0.0f, 1.0f);
    }
    static const float base[7]   = { 0.00f, 0.05f, 0.10f, 0.10f, 0.25f, 0.35f, 1.0f };
    static const float weight[7] = { 0.05f, 0.05f, 0.90f, 0.15f, 0.10f, 0.65f, 0.0f };
    float step = base[std::clamp(stage, 0, 6)] + weight[std::clamp(stage, 0, 6)] * f;
    int steps = std::max(1, g_segTotal.load());
    return glm::clamp((g_segBaking.load() + step) / (float)steps, 0.0f, 1.0f);
}

static std::string Clock(double seconds) {
    int s = (int)std::max(0.0, seconds);
    char buf[16];
    snprintf(buf, sizeof(buf), "%d:%02d", s / 60, s % 60);
    return buf;
}

// The bake's progress bar. Full: "Step 2/3 · Fitting meshes 7/19 · 0:42,
// ~1:10 left" with a tooltip; compact (the Animation window): the step and
// count only. width < 0: the rest of the row.
static void DrawBakeProgress(bool compact, float width = -1.0f) {
    int stage = std::clamp(g_bakeStage.load(), 0, g_stageCount);
    int done = g_bakeDone.load(), total = std::max(1, g_bakeTotal.load());
    double elapsed = (NowMs() - g_bakeStartMs.load()) / 1000.0;
    double inStage = (NowMs() - g_stageStartMs.load()) / 1000.0;
    bool morph = g_stageNames == kMorphStageNames;
    bool counted = total > 1;   // a stage with a count worth showing (fits, probes, splats)
    // the step's own number on the timeline (only changed steps are baked)
    std::string step;
    int steps = (int)Window::timeline.segs.size();
    if (steps > 1) {
        const std::vector<int>& idx = morph ? g_launchBakeIdx : g_splatLaunchIdx;
        int i = g_segBaking.load();
        int k = (i >= 0 && i < (int)idx.size()) ? idx[i] : i;
        step = "Step " + std::to_string(k + 1) + "/" + std::to_string(steps);
    }
    std::string what = g_stageNames[stage];
    if (counted) what += " " + std::to_string(done) + "/" + std::to_string(total);
    // time left in this stage, from its own pace (once it has some)
    std::string left;
    if (counted && done > 0 && done < total && inStage > 2.0)
        left = "~" + Clock(inStage * (total - done) / done) + " left";

    std::string label = compact
        ? (step.empty() ? "" : step + "  ") + (counted ? std::to_string(done) + "/" + std::to_string(total) : what)
        : what;
    ImGui::ProgressBar(BakeFraction(), ImVec2(width, 0.0f), label.c_str());
    std::string tip = (step.empty() ? std::string() : step + ": ") + what + "\nElapsed " + Clock(elapsed);
    if (!left.empty()) tip += "\n" + left + " in this stage";
    if (morph && stage == 5)
        tip += "\n\nThe topology changes here, so a mesh is fitted to the in-between\n"
               "surface at each keyframe. Big meshes (100k+ triangles) take longest.";
    ImGui::SetItemTooltip("%s", tip.c_str());
    if (!compact) {   // the second line: which step, how long so far, how long to go
        std::string line = step.empty() ? Clock(elapsed) : step + "   " + Clock(elapsed);
        if (!left.empty()) line += "   " + left;
        ImGui::TextDisabled("%s", line.c_str());
    }
}

// ---- Animation window ----

bool Window::loopPlayback = false;

// True if Bake It! could start now.
static bool CanBakeNow() {
    if (Window::splatBaking || Window::morphBaking) return false;
    if (Window::renderMode == RenderMode::TriangleMorph) return TimelineBakeable();
    if (UsesSplats()) return SplatTimelineBakeable();
    return true;
}

// Topology: the shapes, pins or bake settings changed since the last bake.
static bool TimelineStale() {
    const MorphTimeline& tl = Window::timeline;
    if (UsesSplats()) {
        if (!Window::splatMorphActive || !SplatTimelineBakeable()) return false;
        if (g_splatSegKeys.size() != tl.segs.size()) return true;
        int count = TimelineSplatCount();
        for (int k = 0; k < (int)tl.segs.size(); ++k)
            if (g_splatSegKeys[k] != SplatBakeKey(SplatSettings(k, count))) return true;
        return false;
    }
    if (Window::renderMode != RenderMode::TriangleMorph || !Window::trueMorphActive || !TimelineBakeable())
        return false;
    if (g_segKeys.size() != tl.segs.size()) return true;
    for (int k = 0; k < (int)tl.segs.size(); ++k)
        if (g_segKeys[k] != MorphBakeKey(SegmentSettings(k))) return true;
    return false;
}

void Window::TogglePlay() {
    bool baked = trueMorphActive || splatMorphActive;
    if (!baked || TimelineStale()) {   // bake (only what changed), then it plays
        if (CanBakeNow()) ComputeOTAndSpawnParticles();
        return;
    }
    if (animator->IsPlaying()) animator->Pause();
    else                       animator->Play();
}

void Window::SelectTool(MorphDirector::Tool t) {
    bool wasPin = director.tool == MorphDirector::Tool::Pin;
    director.tool = t;
    director.pinWaitingForB = false;
    director.hasHover = false;
    if (t == MorphDirector::Tool::Pin) ShowPinStage(false);
    else if (wasPin && g_previewIndexOverride >= 0) { g_previewIndexOverride = -1; g_previewGen++; }
}

// Pin tool: two numbered dots, start shape -> end shape; the next click's one lit.
static void PinSteps(bool waitingForB) {
    float h = ImGui::GetFrameHeight();
    ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const char* labels[2] = { "1", "2" };
    float r = 0.46f * h, gap = 2.2f * r;
    for (int i = 0; i < 2; ++i) {
        ImVec2 c(p.x + r + i * (gap + r), p.y + 0.5f * h);
        bool on = (i == 1) == waitingForB;
        dl->AddCircleFilled(c, r, on ? AccentColor() : ImGui::GetColorU32(ImGuiCol_FrameBg));
        ImVec2 ts = ImGui::CalcTextSize(labels[i]);
        dl->AddText(ImVec2(c.x - 0.5f * ts.x, c.y - 0.5f * ts.y),
                    on ? IM_COL32(20, 20, 24, 255) : ImGui::GetColorU32(ImGuiCol_TextDisabled), labels[i]);
        if (i == 0) {   // arrow to the second dot
            float x0 = c.x + r + 3.0f, x1 = c.x + gap + r - r - 3.0f;
            dl->AddLine(ImVec2(x0, c.y), ImVec2(x1, c.y), ImGui::GetColorU32(ImGuiCol_TextDisabled), 1.5f);
            dl->AddTriangleFilled(ImVec2(x1 + 3.0f, c.y), ImVec2(x1 - 3.0f, c.y - 3.5f), ImVec2(x1 - 3.0f, c.y + 3.5f),
                                  ImGui::GetColorU32(ImGuiCol_TextDisabled));
        }
    }
    ImGui::Dummy(ImVec2(2.0f * r + gap + r + r, h));
    ImGui::SetItemTooltip(waitingForB ? "2: now click where that point should land on the END shape"
                                      : "1: click a point on the START shape\n2: then where it should land on the end shape");
}

// A property row: a dim label in a fixed column, then the control.
static void PropLabel(const char* label, const char* tooltip) {
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%s", label);
    if (tooltip) ImGui::SetItemTooltip("%s", tooltip);
    const char* longest = Window::renderMode == RenderMode::Hybrid ? "Fog strength" : "Spread from";
    ImGui::SameLine(ImGui::CalcTextSize(longest).x + 2.0f * ImGui::GetStyle().ItemSpacing.x);
    ImGui::SetNextItemWidth(-1.0f);
}

// Stack the two tool windows on first use and when the viewport changes.
// Each remains independently movable, resizable and scrollable afterwards.
static void PlaceToolWindow(bool project) {
    const ImVec2 display = ImGui::GetIO().DisplaySize;
    static ImVec2 lastDisplay[2] = {ImVec2(-1, -1), ImVec2(-1, -1)};
    static bool lastSplats[2] = {false,false};
    const bool splats=UsesSplats();
    bool& previousSplats=lastSplats[project?1:0];
    ImVec2& last = lastDisplay[project ? 1 : 0];
    const ImGuiCond cond = display.x != last.x || display.y != last.y || previousSplats!=splats
        ? ImGuiCond_Always : ImGuiCond_FirstUseEver;
    last = display;
    previousSplats=splats;
    const float margin = 10.0f;
    const float available = std::max(1.0f, display.y - 3.0f * margin);
    const float width = std::min(400.0f, display.x * 0.4f);
    const float exportHeight = std::min((splats?9.0f:7.0f) * ImGui::GetFrameHeightWithSpacing() +
        2.0f * ImGui::GetStyle().WindowPadding.y, available * 0.5f);
    const float animationHeight = available - exportHeight;
    ImGui::SetNextWindowPos(ImVec2(display.x - margin,
        project ? animationHeight + 2.0f * margin : margin), cond, ImVec2(1.0f, 0.0f));
    ImGui::SetNextWindowSize(ImVec2(width, project ? exportHeight : animationHeight), cond);
}

static void HybridControls(MorphSegmentSpec& step, int segment, float now, bool canScrub) {
    auto& h = step.hybrid;
    // Both sliders span the same time axis. Clamp crossings, including typed values.
    auto gate = [&](const char* label, const char* tip, float& value, float lo, float hi) {
        PropLabel(label, tip);
        float percent = 100.f * value;
        char format[48];
        if (ImGui::CalcItemWidth() > ImGui::CalcTextSize("100.0%  99.99s").x)
            snprintf(format, sizeof(format), "%%.1f%%%%  %.2fs", value * step.duration);
        else
            snprintf(format, sizeof(format), "%%.1f%%%%");
        ImGui::PushID(label);
        if (ImGui::SliderFloat("##time", &percent, 0, 100, format, ImGuiSliderFlags_AlwaysClamp))
            value = std::clamp(percent * 0.01f, lo, hi);
        ImGui::PopID();
        UiDebug::Record(std::string("hybrid:") + label, ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
        ImGui::SetItemTooltip("%s (%.3f s)", tip, value * step.duration);
    };
    gate("Detach", "Leave the source mesh at this point in the step", h.detach, 0.f,
         std::max(0.f, h.reattach - 0.001f));
    gate("Reattach", "Finish free flight and follow the target mesh", h.reattach,
         std::min(1.f, h.detach + 0.001f), 1.f);

    ImVec2 start = ImGui::GetCursorScreenPos();
    float width = std::max(1.f, ImGui::GetContentRegionAvail().x);
    float height = ImGui::GetFrameHeight();
    ImDrawList* draw = ImGui::GetWindowDrawList();
    auto band = [&](float left, float right, const char* label, ImU32 color) {
        if (right <= left) return;
        float x = start.x + left * width, w = (right - left) * width;
        draw->AddRectFilled({x, start.y}, {x+w, start.y+height}, color);
        ImVec2 size = ImGui::CalcTextSize(label);
        if (w > size.x + 6)
            draw->AddText({x + (w-size.x)/2, start.y + (height-size.y)/2}, IM_COL32_WHITE, label);
    };
    band(0, h.detach, "Source", IM_COL32(40, 98, 135, 255));
    band(h.detach, h.reattach, "Free", IM_COL32(143, 53, 95, 255));
    band(h.reattach, 1, "Target", IM_COL32(38, 108, 85, 255));
    if (now >= 0) {
        float x = start.x + now * width;
        draw->AddTriangleFilled({x-5, start.y-2}, {x+5, start.y-2}, {x, start.y+5}, IM_COL32_WHITE);
        draw->AddTriangleFilled({x-5, start.y+height+2}, {x+5, start.y+height+2}, {x, start.y+height-5}, IM_COL32_WHITE);
    }
    ImGui::InvisibleButton("##hybridPhases", {width, height});
    UiDebug::Record("hybrid:phases", ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
    if (canScrub && ImGui::IsItemActive()) {
        float u = std::clamp((ImGui::GetIO().MousePos.x - start.x) / width, 0.f, 1.f);
        auto& timeline = Window::timeline;
        Window::animator->Seek(glm::mix(timeline.SegmentStart(segment), timeline.SegmentEnd(segment), u));
    }
    ImGui::SetItemTooltip("Source attached, free flight, target attached. Drag to scrub the baked step.\nSpread and easing play inside free flight.");
    const float buttonWidth = std::max(1.f, (width - 2.f * ImGui::GetStyle().ItemSpacing.x) / 3.f);
    auto flight = [&](HybridFlight option, const char* label, const char* tip) {
        bool selected = h.flight == option;
        if (selected) ImGui::PushStyleColor(ImGuiCol_Button, IM_COL32(163, 55, 108, 255));
        if (ImGui::Button(label, {buttonWidth, 0})) h.flight = option;
        if (selected) ImGui::PopStyleColor();
        UiDebug::Record(std::string("hybrid:") + label, ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
        ImGui::SetItemTooltip("%s", tip);
    };
    flight(HybridFlight::Direct, "Direct", "Move straight to each matched splat and blend its size and orientation.");
    ImGui::SameLine();
    flight(HybridFlight::Fog, "Fog", "Follow the same straight paths with soft, translucent splats in flight.");
    ImGui::SameLine();
    flight(HybridFlight::Scatter, "Scatter", "Let splats drift apart as grains, then settle onto the target.");
    if (h.flight == HybridFlight::Fog) {
        PropLabel("Fog strength", "Widen and fade splats during flight. Zero looks the same as Direct.");
        ImGui::SliderFloat("##fog", &h.fogStrength, 0, 1, "%.2f", ImGuiSliderFlags_AlwaysClamp);
        ImGui::SetItemTooltip("Higher values give a wider, more translucent haze. Zero matches Direct.");
        UiDebug::Record("hybrid:strength", ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
    } else if (h.flight == HybridFlight::Scatter) {
        PropLabel("Scatter", "How far splats drift and round into grains during free flight. Zero keeps their disk shape.");
        ImGui::SliderFloat("##scatter", &h.scatter, 0, 1, "%.2f", ImGuiSliderFlags_AlwaysClamp);
    }
    PropLabel("Mesh motion", "How much each mesh deforms while attached. Zero holds both endpoints still.");
    ImGui::SliderFloat("##motion", &h.surfaceMotion, 0, 1, "%.2f", ImGuiSliderFlags_AlwaysClamp);
}

// The Animation window, above Project & Export.
// Visual first: a transport bar and a dope-sheet track, style tiles, an
// easing curve, an icon toolbar. Explanations live in the tooltips.
void Window::DrawDirectorGUI() {
    if (renderMode == RenderMode::Particles) return;
    MorphTimeline& tl = timeline;
    tl.SyncSegments();
    const bool topo = renderMode == RenderMode::TriangleMorph;

    ImGuiIO& io = ImGui::GetIO();
    PlaceToolWindow(false);
    if (!ImGui::Begin("Animation")) {
        ImGui::End();
        return;
    }

    const bool baked = trueMorphActive || splatMorphActive;
    const bool stale = TimelineStale();
    const float icon = ImGui::GetFrameHeight() * 1.15f;
    // Topology and Splats both play the whole timeline of shapes
    const MorphTimeline& shown = tl;

    // ---- transport ----
    float rowY = ImGui::GetCursorPosY();
    ImGui::BeginDisabled(!baked);
    if (IconButton("##tostart", Icon::ToStart, false, "Go to start  (Home)", icon)) animator->Seek(0.0f);
    ImGui::EndDisabled();
    ImGui::SameLine(0.0f, 2.0f);
    bool playing = baked && !stale && animator->IsPlaying();
    ImGui::BeginDisabled(!(baked && !stale) && !CanBakeNow());
    if (IconButton("##play", playing ? Icon::Pause : Icon::Play, playing,
                   playing ? "Pause  (Space)" : (baked && !stale) ? "Play  (Space)" : "Bake and play  (Space)", icon))
        TogglePlay();
    ImGui::EndDisabled();
    ImGui::SameLine(0.0f, 2.0f);
    ImGui::BeginDisabled(!baked);
    if (IconButton("##toend", Icon::ToEnd, false, "Go to end  (End)", icon)) animator->Seek(1.0f);
    ImGui::EndDisabled();
    ImGui::SameLine(0.0f, 2.0f);
    if (IconButton("##loop", Icon::Loop, loopPlayback, loopPlayback ? "Loop: on" : "Loop: off", icon))
        loopPlayback = !loopPlayback;
    ImGui::SameLine();
    float total = tl.Total();
    ImGui::SetCursorPosY(rowY + 0.5f * (icon - ImGui::GetTextLineHeight()));
    ImGui::Text("%.1f", (baked ? animator->GetProgress() : 0.0f) * total);
    ImGui::SameLine(0.0f, 2.0f);
    ImGui::SetCursorPosY(rowY + 0.5f * (icon - ImGui::GetTextLineHeight()));
    ImGui::TextDisabled("/ %.1f s", total);
    if (morphBaking || splatBaking) {
        ImGui::SameLine();
        ImGui::SetCursorPosY(rowY + 0.5f * (icon - ImGui::GetFrameHeight()));
        DrawBakeProgress(true);
    } else if (stale) {
        ImGui::SameLine();
        ImGui::SetCursorPosY(rowY + 0.5f * (icon - ImGui::GetFrameHeight()));
        Badge("changed", IM_COL32(255, 196, 80, 255),
              "Shapes, pins or settings changed since the last bake.\nPlay bakes the changed steps again.");
    }
    ImGui::SetCursorPosY(rowY + icon + ImGui::GetStyle().ItemSpacing.y);

    // ---- the track ----
    TrackResult r;
    TimelineTrack("##track", shown, baked ? animator->GetProgress() : 0.0f, true, baked, meshNames, meshPaths, r);
    bool keysChanged = false;
    if (r.seek && baked) animator->Seek(r.progress);
    if (r.selectSeg >= 0) { tl.selected = r.selectSeg; tl.selectedKey = -1; }
    if (r.selectKey >= 0) {
        tl.selectedKey = r.selectKey;
        tl.selected = std::min(r.selectKey, (int)tl.segs.size() - 1);
    }
    if (r.retimeKey >= 0) tl.Retime(r.retimeKey, r.retimeTime);
    if (r.addKey)         { tl.AddKey(tl.keys.back()); keysChanged = true; }
    if (r.deleteKey >= 0) { tl.RemoveKey(r.deleteKey); keysChanged = true; }
    if (r.shapeKey >= 0) {
        const int current = tl.keys[r.shapeKey];
        const int next = r.shapeMesh < 0 ? BrowseModel(current) : r.shapeMesh;
        if (next != current) {
            g_modelError.clear();
            tl.SetKey(r.shapeKey, next);
            keysChanged = true;
        }
    }
    if (r.styleSeg >= 0) {
        int s = r.styleSeg;
        tl.ApplyPreset(s, r.styleIndex);
        tl.selected = s;
    }

    // ---- the selected step ----
    // Take references after track edits, which may reallocate the step array.
    const int sel = std::clamp(tl.selected, 0, (int)tl.segs.size() - 1);
    MorphSegmentSpec& seg = tl.segs[sel];
    MorphStyle& style = seg.style;
    ImGui::Spacing();
    {
        char head[32];
        snprintf(head, sizeof(head), "Step %d", sel + 1);
        ImGui::SeparatorText(head);
        // its two shapes and its length on one row
        float arrowW = ImGui::CalcTextSize("->").x + 2.0f * ImGui::GetStyle().ItemSpacing.x;
        float durW = ImGui::GetFontSize() * 4.5f;
        float comboW = 0.5f * (ImGui::GetContentRegionAvail().x - arrowW - durW - ImGui::GetStyle().ItemSpacing.x);
        ImGui::SetNextItemWidth(comboW);
        int from = tl.keys[sel], to = tl.keys[sel + 1];
        if (DrawShapeCombo("##from", from)) { tl.SetKey(sel, from); keysChanged = true; }
        ImGui::SetItemTooltip("Start shape\n%s\nChoose Browse... to open a model file.", from > 0 ? meshPaths[from - 1].c_str() : "Gaussian blob");
        ImGui::SameLine();
        ImGui::TextDisabled("->");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(comboW);
        if (DrawShapeCombo("##to", to)) { tl.SetKey(sel + 1, to); keysChanged = true; }
        ImGui::SetItemTooltip("End shape\n%s\nChoose Browse... to open a model file.", to > 0 ? meshPaths[to - 1].c_str() : "Gaussian blob");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(durW);
    }
    ImGui::DragFloat("##dur", &seg.duration, 0.05f, MorphTimeline::kMinStep, 20.0f, "%.1f s");
    ImGui::SetItemTooltip("How long this step takes (drag, or double-click to type)");
    if (!g_modelError.empty()) ImGui::TextWrapped("%s", g_modelError.c_str());
    if (renderMode == RenderMode::Hybrid) {
        auto place = tl.Locate(animator->GetProgress());
        HybridControls(seg, sel, baked && !stale && place.seg == sel ? place.local : -1.f, baked && !stale && !keysChanged);
    }
    if (topo && trueMorphActive && sel < (int)g_segResults.size() && !g_segResults[sel].shared) {
        Badge("whole surface", IM_COL32(170, 170, 185, 255),
              "This step changes the shape's topology, so it is rebuilt as one surface\n"
              "each frame: it follows the Lead curve, and spread, brush, bounce and\n"
              "pins don't apply (they need both shapes to share one mesh).");
    }

    // Leave room for the live attachment controls on smaller or scaled displays.
    if (renderMode == RenderMode::Hybrid) {
        PropLabel("Preset", "Apply a motion preset inside free flight. The handoff times stay the same.");
        if (ImGui::BeginCombo("##flightStyle", style.name.c_str())) {
            const auto& styles = BuiltinStyles();
            for (int i = 0; i < int(styles.size()); ++i) {
                if (ImGui::Selectable(styles[i].name.c_str(), seg.preset == i)) tl.ApplyPreset(sel, i);
                ImGui::SetItemTooltip("%s", styles[i].hint.c_str());
            }
            ImGui::EndCombo();
        }
    } else {
        const auto& styles = BuiltinStyles();
        float avail = ImGui::GetContentRegionAvail().x, sp = ImGui::GetStyle().ItemSpacing.x;
        int perRow = (int)styles.size();
        float tile = std::min(60.0f, (avail - sp * (perRow - 1)) / perRow);
        if (tile < 44.0f) { perRow = 3; tile = std::min(60.0f, (avail - sp * 2) / 3); }
        for (int i = 0; i < (int)styles.size(); ++i) {
            if (i % perRow) ImGui::SameLine();
            ImGui::PushID(i);
            if (StyleTile("##style", styles[i], seg.preset == i, tile)) tl.ApplyPreset(sel, i);
            ImGui::PopID();
        }
        if (seg.preset < 0) ImGui::TextDisabled("Custom style");
    }

    // motion
    bool edited = false;
    int from = (int)style.origin;
    PropLabel("Spread from", "Where the change begins");
    if (IconSegmented("##origin", from, { { Icon::SpreadAll,   "Everywhere at once" },
                                          { Icon::SpreadUp,    "From the bottom up" },
                                          { Icon::SpreadDown,  "From the top down" },
                                          { Icon::SpreadPoint, "From a point you click\n(Start point tool, O)" } },
                      ImGui::GetFrameHeight())) {
        style.origin = (OriginMode)from;
        edited = true;
        if (style.origin == OriginMode::Clicked && !director.hasOrigin) SelectTool(MorphDirector::Tool::StartPoint);
        if (style.origin != OriginMode::None && style.wave <= 0.0f) style.wave = 0.5f;
    }
    PropLabel("Spread", "0: every part changes together\nhigher: parts change one after another,\n"
                        "rolling over the surface from where it begins");
    edited |= ImGui::SliderFloat("##spread", &style.wave, 0.0f, 0.8f, style.wave <= 0.0f ? "all together" : "%.2f");
    if (topo) {
        if(ImGui::Checkbox("Follow mesh surface", &style.surfaceAware)){edited=true;director.surfaceAware=style.surfaceAware;director.InvalidateDelay();}
        edited |= ImGui::SliderFloat("Maintain volume", &style.volume,0,1);
        ImGui::SetItemTooltip("Closed consistently wound meshes only. Baked exports preserve this correction; endpoints stay exact.");
        edited |= ImGui::SliderFloat("Tangent flow", &style.flow,-1,1);
        edited |= ImGui::SliderFloat3("Flow direction", &style.flowDirection.x,-1,1);
        PropLabel("Bounce", "Parts overshoot and wobble when they arrive, then settle");
        edited |= ImGui::SliderFloat("##bounce", &style.jiggle, 0.0f, 1.0f, style.jiggle <= 0.0f ? "off" : "%.2f");
        PropLabel("Droop", "The surface sags mid-change, like melting (none at either end)");
        edited |= ImGui::SliderFloat("##droop", &style.sag, 0.0f, 0.6f, style.sag <= 0.0f ? "off" : "%.2f");
    } else if (renderMode == RenderMode::Splats || seg.hybrid.flight == HybridFlight::Scatter) {
        PropLabel("Clump", "0: every splat flies alone\n1: neighbours travel together as chunks");
        edited |= ImGui::SliderFloat("##clump", &style.cohesion, 0.0f, 1.0f, "%.2f");
        PropLabel("Puff", "How much splats swell while travelling (exact size at both ends)");
        edited |= ImGui::SliderFloat("##puff", &style.midGrow, 0.0f, 1.0f, "%.2f");
    }
    PropLabel("Easing", renderMode == RenderMode::Hybrid && seg.hybrid.flight != HybridFlight::Scatter ?
                        "Controls travel speed. Direct and Fog stop at the endpoints if a curve overshoots." :
                        "Time (left to right) against how far each part has got.\n"
                        "Drag the handles; below the dashed 0 line it pulls back first,\n"
                        "above the 1 line it overshoots.");
    {
        float now = -1.0f;   // the playback, as a dot riding the curve
        if (baked && !stale) {
            MorphTimeline::Place place = tl.Locate(animator->GetProgress());
            if (place.seg == sel) {
                now = place.local;
                if (renderMode == RenderMode::Hybrid)
                    now = glm::smoothstep(seg.hybrid.detach, seg.hybrid.reattach, now);
            }
        }
        const auto& base = BuiltinStyles()[std::clamp(seg.basePreset, 0, (int)BuiltinStyles().size() - 1)];
        edited |= EasingEditor("##easing", style.early, style.late, seg.easingLinked, seg.easingEdit,
                               now, &base.early, &base.late);
    }
    if (edited) {
        seg.preset = -1;
        style.name = "Custom";
    }

    // ---- tools ----
    ImGui::SeparatorText("Tools");
    using Tool = MorphDirector::Tool;
    float tb = ImGui::GetFrameHeight() * 1.25f;
    auto toolButton = [&](const char* id, Icon ic, Tool t, const char* tip) {
        if (IconButton(id, ic, director.tool == t, tip, tb)) SelectTool(t);
        ImGui::SameLine(0.0f, 2.0f);
    };
    toolButton("##nav", Icon::Navigate, Tool::Navigate, "Navigate  (V)\nDrag to turn the camera, right-drag to zoom");
    toolButton("##start", Icon::StartPoint, Tool::StartPoint, "Start point  (O)\nClick the shape where the change begins");
    toolButton("##brush", Icon::Brush, Tool::TimingBrush,
               "Timing brush  (B)\nPaint parts of the shape to change sooner or later");
    if (topo)
        toolButton("##pin", Icon::Pin, Tool::Pin,
                   "Pin  (P)\nMake a point of the start shape land on a point you choose\n"
                   "on the end shape (e.g. nose -> spout). Bake again to apply.");
    if(topo) toolButton("##flow",Icon::Brush,Tool::Flow,"Flow brush: click the start surface to assign Flow direction locally");
    ImGui::NewLine();

    // the active tool's options, one row
    float small = ImGui::GetFrameHeight();
    switch (director.tool) {
        case Tool::Navigate:
            break;
        case Tool::StartPoint:
            Badge(director.hasOrigin ? "point set" : "click the shape",
                  director.hasOrigin ? IM_COL32(120, 220, 150, 255) : IM_COL32(170, 170, 185, 255),
                  "Alt + drag turns the camera while a tool is on");
            if (director.hasOrigin) {
                ImGui::SameLine();
                if (IconButton("##clrorigin", Icon::Clear, false, "Clear the start point", small)) director.hasOrigin = false;
            }
            break;
        case Tool::Flow:
            ImGui::TextWrapped("Set Flow direction, then click the start surface. Alt-drag orbits. %zu constraints.",style.flowPins.size());
            if(ImGui::Button("Clear flow constraints")) style.flowPins.clear();
            break;
        case Tool::TimingBrush: {
            int dir = director.brushLater ? 1 : 0;
            if (IconSegmented("##dir", dir, { { Icon::Sooner, "Sooner: painted parts change earlier" },
                                              { Icon::Later,  "Later: painted parts change later\n(hold Ctrl to paint the other way)" } },
                              small))
                director.brushLater = dir == 1;
            ImGui::SameLine();
            float w = 0.5f * (ImGui::GetContentRegionAvail().x - small - 2.0f * ImGui::GetStyle().ItemSpacing.x);
            ImGui::SetNextItemWidth(w);
            ImGui::SliderFloat("##size", &director.brushRadius, 0.03f, 0.6f, "size %.2f");
            ImGui::SetItemTooltip("Brush size");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(w);
            ImGui::SliderFloat("##strength", &director.brushStrength, 0.02f, 0.5f, "strength %.2f");
            ImGui::SetItemTooltip("How much each stroke shifts the timing");
            ImGui::SameLine();
            ImGui::BeginDisabled(!director.HasPaint());
            if (IconButton("##clrpaint", Icon::Clear, false, "Clear the brush strokes", small)) director.ClearPaint();
            ImGui::EndDisabled();
            break;
        }
        case Tool::Pin: {
            PinSteps(director.pinWaitingForB);
            ImGui::SameLine();
            char count[24];
            snprintf(count, sizeof(count), "%d pin%s", (int)seg.pins.size(), seg.pins.size() == 1 ? "" : "s");
            Badge(count, seg.pins.empty() ? IM_COL32(170, 170, 185, 255) : IM_COL32(120, 220, 150, 255),
                  "Pins on this step (green dots on the shape)");
            ImGui::SameLine();
            ImGui::BeginDisabled(seg.pins.empty());
            if (IconButton("##clrpins", Icon::Clear, false, "Remove this step's pins", small)) seg.pins.clear();
            ImGui::EndDisabled();
            break;
        }
    }
    if (director.tool != Tool::Navigate) {
        if (!topo && !splatMorphActive)
            Badge("bake first", IM_COL32(255, 196, 80, 255), "In Splats mode the tools work on the baked splats");
        else if (topo && OverlayActive())
            GradientLegend("first", "last");
    }

    // the brush cursor: a circle the brush's size, where it would paint
    if (director.tool == Tool::TimingBrush && director.hasHover && !io.WantCaptureMouse) {
        glm::mat4 vp = Cam->GetViewProjectMtx();
        glm::vec3 right = glm::vec3(glm::inverse(Cam->GetViewMtx())[0]);
        auto toScreen = [&](glm::vec3 w) {
            glm::vec4 c = vp * glm::vec4(w, 1.0f);
            return ImVec2((c.x / c.w * 0.5f + 0.5f) * io.DisplaySize.x, (0.5f - 0.5f * c.y / c.w) * io.DisplaySize.y);
        };
        ImVec2 c = toScreen(director.hoverPoint);
        ImVec2 e = toScreen(director.hoverPoint + right * director.brushRadius);
        float rad = std::max(4.0f, std::fabs(e.x - c.x));
        bool later = director.brushLater != io.KeyCtrl;
        ImU32 col = later ? IM_COL32(80, 140, 255, 230) : IM_COL32(255, 130, 50, 230);
        ImDrawList* fg = ImGui::GetForegroundDrawList();
        fg->AddCircle(io.MousePos, rad, col, 48, 2.0f);
        fg->AddCircle(io.MousePos, rad * 0.5f, (col & 0x00FFFFFF) | 0x60000000, 32, 1.0f);
    }

    if (keysChanged) {
        SyncTimelineKeys();
        StopAllMorphs();   // show the newly chosen shapes right away
    }
    ImGui::End();
}


// UI adapters over the headless project/export library.
static MorphProject CaptureProject() {
    bool splats=UsesSplats();
    if ((!splats && Window::renderMode!=RenderMode::TriangleMorph) || Window::timeline.keys.size()<2)
        throw std::runtime_error("Choose Topology, Splats or Hybrid and select the source shapes first.");
    for (int key:Window::timeline.keys)
        if (key<=0 || key>int(Window::meshPaths.size())) throw std::runtime_error("Select a source file for every timeline key.");
    if (Window::renderMode!=RenderMode::Splats && !TimelineBakeable())
        throw std::runtime_error("Topology and Hybrid projects require triangle meshes.");
    MorphProject p;
    p.mode=Window::renderMode==RenderMode::Hybrid ? MorphProject::Mode::Hybrid :
           splats ? MorphProject::Mode::Splats : MorphProject::Mode::Topology;
    if(splats) p.splats=SplatSettings(0,TimelineSplatCount());
    else p.bake=SegmentSettings(0);
    p.splatAreaPreserve=Window::splatAreaPreserve; p.splatDcOnly=g_exportDcOnly;
    p.splatShDegree=SplatRenderer::shDegree;
    p.sampling=g_exportSampling;
    p.sampling.rigid=Window::rigidInBetweens; p.exportScale=g_exportScale;
    p.origin=Window::director.origin; p.hasOrigin=Window::director.hasOrigin;
    p.loop=Window::loopPlayback; p.selected=Window::timeline.selected;
    std::unordered_map<int,std::string> ids;
    for (int key:Window::timeline.keys) {
        if (!ids.count(key)) {
            std::string id="shape-"+std::to_string(ids.size()+1); ids[key]=id;
            p.assets.push_back({id,std::filesystem::absolute(std::filesystem::u8path(Window::meshPaths[key-1])).u8string()});
        }
        p.keys.push_back(ids.at(key));
    }
    for (size_t i=0;i<Window::timeline.segs.size();++i)
        p.segments.push_back({Window::timeline.segs[i],Window::director.CapturePaint(int(i))});
    return p;
}

bool Window::SaveMorphProject(const std::string& path,std::string& error) {
    try {
        if (std::filesystem::u8path(path).extension()!=".gcproject") throw std::runtime_error("Project filename must end in .gcproject");
        auto p=CaptureProject(); auto parent=std::filesystem::u8path(path).parent_path();
        if (!parent.empty()) std::filesystem::create_directories(parent);
        return ::SaveProject(path,p,error);
    } catch (const std::exception& e) {error=e.what();return false;}
}

bool Window::LoadMorphProject(const std::string& path,std::string& error) {
    if (morphBaking||splatBaking) {error="Wait for the current bake to finish.";return false;}
    MorphProject p;
    if (!::LoadProject(path,p,error)) return false;
    g_modelError.clear();
    StopAllMorphs();
    renderMode=p.mode==MorphProject::Mode::Hybrid ? RenderMode::Hybrid :
               p.mode==MorphProject::Mode::Splats ? RenderMode::Splats : RenderMode::TriangleMorph;
    std::unordered_map<std::string,int> ids;
    for (const auto& asset:p.assets) ids[asset.id]=RegisterModel(asset.path);
    timeline.keys.clear();timeline.segs.clear();
    for (const auto& key:p.keys) timeline.keys.push_back(ids.at(key));
    director=MorphDirector();
    for (size_t i=0;i<p.segments.size();++i) {
        timeline.segs.push_back(p.segments[i].spec);director.RestorePaint(int(i),p.segments[i].paint);
    }
    timeline.selected=p.selected;timeline.selectedKey=-1;
    director.origin=p.origin;director.hasOrigin=p.hasOrigin;
    morphMethod=p.bake.method;sdfResolution=p.bake.sdfResolution;sampleCount=p.bake.sampleCount;
    spectralWeight=p.bake.spectralWeight;curvatureSampling=p.splats.curvatureSampling;
    fitStiffness=p.bake.fitStiffness;fitCotan=p.bake.fitCotan;morphMixtureK=p.bake.mixtureK;
    sinkhornEps=p.bake.sinkhornEps;posteriorTemp=p.bake.posteriorTemp;sphereMatch=p.bake.sphereMatch;
    groundBase=p.bake.groundBase; matchOrder=p.bake.matchOrder;
    meshRenderer->diffuseColor=p.bake.fallbackColor*p.bake.fallbackColor;
    g_projectSeed=p.bake.seed;g_exportSampling=p.sampling;g_exportScale=p.exportScale;
    rigidInBetweens=p.sampling.rigid;loopPlayback=p.loop;
    if(UsesSplats()) {
        splatCount=p.splats.splatCount; sampleCount=p.splats.sampleCount; mixtureK=p.splats.mixtureK;
        splatSizeMul=p.splats.sizeMul; sinkhornEps=p.splats.sinkhornEps; posteriorTemp=p.splats.posteriorTemp;
        colorMatch=p.splats.colorMatch; plyOptions=p.splats.ply;
    }
    splatAreaPreserve=p.splatAreaPreserve;g_exportDcOnly=p.splatDcOnly;
    SplatRenderer::shDegree=p.splatShDegree;
    g_splatSegs.clear();g_splatSegKeys.clear();g_activeSplatSeg=-1;g_splatBoundSeg=-1;g_bakedSplatKey.clear();
    autoQuality=false; // A loaded project owns its resolved bake settings.
    meshIndexA=timeline.keys.front();meshIndexB=timeline.keys[1];
    g_segResults.clear();g_segKeys.clear();g_activeSeg=-1;g_bakedMorphKey.clear();g_directorBoundToPreview=false;
    error.clear();return true;
}

void Window::DrawProjectGUI() {
    static std::string projectPath="out/morph.gcproject",glbPath="out/morph.glb",splatPath="out/morph.gcsplat";
    const bool splats=UsesSplats();
    auto& exportPath=splats?splatPath:glbPath;
    struct Notice { std::string text, details; };
    static Notice status;
    static std::future<Notice> pending;
    bool busy=pending.valid();
    if (busy&&pending.wait_for(std::chrono::seconds(0))==std::future_status::ready) {status=pending.get();busy=false;}
    g_projectExportBusy = busy;
    PlaceToolWindow(true);
    if (!ImGui::Begin("Project & Export")) {
        ImGui::End();
        return;
    }
    if (ImGui::Button("Form state machine...", ImVec2(-1.0f, 0.0f))) FormPreview::Open();
    ImGui::SetItemTooltip("Prepare named forms once, preview direct transitions, and export a reusable library.");
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("Project");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(-1.0f);
    ImGui::InputText("##projectfile",projectPath.data(),projectPath.size()+1,ImGuiInputTextFlags_ReadOnly);
    ImGui::SetItemTooltip("%s\nChoose a file with Save or Load.", projectPath.c_str());
    ImGui::BeginDisabled(Window::morphBaking||Window::splatBaking);
    float buttonWidth = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f;
    if (ImGui::Button("Save...", ImVec2(buttonWidth, 0))) {
        try {
            if (auto path=PickFile(glfwGetCurrentContext(),FilePick::SaveProject,projectPath)) {
                std::string error;
                if (Window::SaveMorphProject(*path,error)) {
                    projectPath=*path;
                    status={"Saved",projectPath};
                } else status={"Save failed",error};
            }
        } catch(const std::exception& e) {status={"Save failed",e.what()};}
    }
    ImGui::SetItemTooltip("Choose where to save the project");
    ImGui::SameLine();
    if (ImGui::Button("Load...", ImVec2(buttonWidth, 0))) {
        try {
            if (auto path=PickFile(glfwGetCurrentContext(),FilePick::LoadProject,projectPath)) {
                std::string error;
                if (Window::LoadMorphProject(*path,error)) {
                    projectPath=*path;
                    status={"Loaded",projectPath};
                } else status={"Load failed",error};
            }
        } catch(const std::exception& e) {status={"Load failed",e.what()};}
    }
    ImGui::SetItemTooltip("Open a .gcproject file");
    ImGui::EndDisabled();

    ImGui::Separator();

    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled(splats?"Splats":"GLB");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(-1.0f);
    ImGui::InputText("##glbfile",exportPath.data(),exportPath.size()+1,ImGuiInputTextFlags_ReadOnly);
    ImGui::SetItemTooltip("%s\nChoose a destination with Export.", exportPath.c_str());
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const float half = (ImGui::GetContentRegionAvail().x - gap) * 0.5f;
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("FPS");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(half - ImGui::CalcTextSize("FPS").x - gap);
    ImGui::SliderInt("##exportfps",&g_exportSampling.fps,1,120);
    ImGui::SetItemTooltip("Frames sampled per second");
    ImGui::SameLine();
    ImGui::TextDisabled("Scale");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(-1.0f);
    ImGui::InputFloat("##exportscale",&g_exportScale,0,0,"%.3g");
    ImGui::SetItemTooltip("Uniform size multiplier in the exported scene");
    if(splats) {
        if (renderMode == RenderMode::Splats) {
            ImGui::Checkbox("Base color only (discard SH)",&g_exportDcOnly);
            ImGui::SetItemTooltip("Required for captures with view-dependent color. Mesh-generated splats do not need this.");
        }
        if(!Window::timeline.segs.empty()) {
            double frames=std::ceil(Window::timeline.segs[Window::timeline.selected].duration*g_exportSampling.fps)+1;
            if (renderMode == RenderMode::Hybrid) frames += 3; // upper estimate including handoffs
            ImGui::TextDisabled("%.1f MiB / 512 MiB limit",(64+frames*(4+56.0*TimelineSplatCount()))/(1024*1024));
            ImGui::SetItemTooltip("Estimated size for the selected step. Lower Advanced > Splats, FPS, or duration to reduce it.\nStart with 5,000 splats for the Godot example (50,000 maximum).");
        }
    }
    ImGui::BeginDisabled(busy||Window::morphBaking||Window::splatBaking);
    if (ImGui::Button(busy ? "Exporting...###export" : splats ? "Export splats...###export" : "Export GLB...###export", ImVec2(-1.0f, 0.0f))) {
        try {
            auto p=CaptureProject();
            if (auto selected=PickFile(glfwGetCurrentContext(),splats?FilePick::ExportSplats:FilePick::ExportGlb,exportPath)) {
                exportPath=*selected;
                pending=std::async(std::launch::async,[p,path=*selected] {
                    try {
                        if(p.mode!=MorphProject::Mode::Topology) {
                            auto r=ExportProjectSplats(p,p.selected,path);
                            std::string details=path+"\n"+std::to_string(r.splats)+" splats, "+std::to_string(r.frames)+" frames, "+std::to_string(r.bytes/1024)+" KiB";
                            for(const auto& warning:r.warnings) details+="\n"+warning;
                            return Notice{"Exported",details};
                        }
                        auto r=ExportProjectGLB(p,p.selected,path);
                        return Notice{"Exported", path + "\n" + std::to_string(r.targets) +
                            " targets, " + std::to_string(r.bytes/1024) + " KiB"};
                    } catch(const std::exception& e) {return Notice{"Export failed", e.what()};}
                });
                g_projectExportBusy = true;
                status={};
            }
        } catch(const std::exception& e){status={"Export failed",e.what()};}
    }
    ImGui::EndDisabled();
    if(splats) ImGui::SetItemTooltip("Export step %d as .gcsplat for the Godot splat example.",Window::timeline.selected+1);
    else ImGui::SetItemTooltip("Export step %d as GLB.\nShared topology, fitted endpoints, start appearance.\nBounce includes settling time.", Window::timeline.selected + 1);
    if(!status.text.empty()) {
        ImGui::TextUnformatted(status.text.c_str());
        ImGui::SetItemTooltip("%s",status.details.c_str());
    }
    ImGui::End();
}

void Window::DrawMainGUI() {
    ImGui::Begin("Gaussian Cake");
    ImGui::PushItemWidth(ImGui::GetFontSize() * -9.0f);   // room for labels on the right

    // ---- 1. Type ----
    ImGui::SeparatorText("Mode");
    int modeInt = (int)renderMode;
    bool modeChanged = false;
    modeChanged |= ImGui::RadioButton("Topology##mode", &modeInt, (int)RenderMode::TriangleMorph);
    ImGui::SetItemTooltip("One solid surface reshaped from A into B (timeline, styles and tools on the right)");
    ImGui::SameLine();
    modeChanged |= ImGui::RadioButton("Splats##mode", &modeInt, (int)RenderMode::Splats);
    ImGui::SetItemTooltip("Gaussian splats, each matched from A to a spot on B (styles and tools on the right)");
    ImGui::SameLine();
    modeChanged |= ImGui::RadioButton("Hybrid##mode", &modeInt, (int)RenderMode::Hybrid);
    ImGui::SetItemTooltip("Follow the source mesh, fly freely, then follow the target mesh. Set the timing under Animation.");
    UiDebug::Record("mode:hybrid", ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
    if (ImGui::GetItemRectMax().x + ImGui::CalcTextSize("Particles").x + 2 * ImGui::GetFrameHeight()
        <= ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x)
        ImGui::SameLine();
    modeChanged |= ImGui::RadioButton("Particles##mode", &modeInt, (int)RenderMode::Particles);
    ImGui::SetItemTooltip("A point cloud carried from A to B by optimal transport");
    if (modeChanged && modeInt != (int)renderMode) {
        renderMode = (RenderMode)modeInt;
        // Switching modes stops any active morph and shows the new mode's
        // preview of the source; user re-clicks Bake.
        StopAllMorphs();
        director.tool = MorphDirector::Tool::Navigate;
    }

    // ---- 2. Shapes ----
    ImGui::SeparatorText("Shapes");
    if (renderMode != RenderMode::Particles) {
        // The timeline owns the shapes: a summary here, edited on the right
        std::string chain;
        for (size_t k = 0; k < timeline.keys.size(); ++k) {
            int key = timeline.keys[k];
            std::string name = key > 0 && key <= (int)meshNames.size() ? meshNames[key - 1] : "(pick a shape)";
            size_t dot = name.rfind('.');
            if (dot != std::string::npos && key > 0) name = name.substr(0, dot);
            chain += (k ? "  >  " : "") + name;
        }
        ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
        ImGui::TextWrapped("%s", chain.c_str());
        ImGui::PopStyleColor();
        ImGui::SetItemTooltip("The shapes of the timeline, in order.\nEdit them on the timeline in the Animation window\n"
                              "(right-click a key, or the boxes under Step).");
    } else {
        if (DrawShapeCombo("Source (A)", meshIndexA))
            StopAllMorphs();   // show the newly selected source right away
        DrawShapeCombo("Target (B)", meshIndexB);
        if (!g_modelError.empty()) ImGui::TextWrapped("%s", g_modelError.c_str());
    }

    bool hasA = meshIndexA > 0, hasB = meshIndexB > 0;
    bool needsMeshes = renderMode != RenderMode::Particles;
    bool captureOutsideSplats = false;
    for (int key : (renderMode == RenderMode::TriangleMorph || renderMode == RenderMode::Hybrid) ? timeline.keys : std::vector<int>())
        if (key > 0 && key <= (int)meshPaths.size() && IsCapture(meshPaths[key - 1])) captureOutsideSplats = true;
    bool allKeys = true;
    for (int key : timeline.keys) allKeys &= key > 0;
    bool baking  = splatBaking || morphBaking;
    bool canBake = !baking && !captureOutsideSplats &&
                   (!needsMeshes || allKeys);

    // ---- 3. Transport ----
    if (renderMode == RenderMode::Particles) {
        ImGui::SeparatorText("Transport");
        ImGui::SliderFloat("Duration (s)", &animator->transportDuration, 0.5f, 10.0f, "%.1f");
        const char* modes[] = {"Linear", "Ease In/Out", "Bounce"};
        int easing = (int)animator->easingMode;
        if (ImGui::Combo("Easing", &easing, modes, 3)) animator->easingMode = (TransportAnimator::EasingMode)easing;
    } else {
        ImGui::Spacing();
    }

    // Bake | Revert | Clear on one row
    ImGui::Spacing();
    float spacing = ImGui::GetStyle().ItemSpacing.x;
    const bool particles = renderMode == RenderMode::Particles;
    float smallW  = ImGui::CalcTextSize("Reverse").x + ImGui::GetStyle().FramePadding.x * 4.0f;
    float bakeW   = ImGui::GetContentRegionAvail().x - (particles ? 2.0f : 1.0f) * (smallW + spacing);

    ImGui::PushStyleColor(ImGuiCol_Button,        ImVec4(1.0f, 0.4f, 0.7f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(1.0f, 0.6f, 0.8f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive,  ImVec4(0.8f, 0.2f, 0.5f, 1.0f));
    ImGui::BeginDisabled(!canBake);
    if (ImGui::Button(baking ? "Baking..." : "Bake", ImVec2(bakeW, 0)))
        ComputeOTAndSpawnParticles();
    ImGui::EndDisabled();
    ImGui::PopStyleColor(3);

    ImGui::SetItemTooltip(particles ? "Work out how every point moves, then play it"
                                    : "Work out how every part moves, then play it\n(Play in the Animation window does the same)");
    if (particles) {   // the other modes play, scrub and loop in the Animation window
        ImGui::SameLine();
        ImGui::BeginDisabled(animator->state != AnimationState::GAUSSIAN_B);
        if (ImGui::Button("Reverse", ImVec2(smallW, 0)))
            animator->ReverseTransport();
        ImGui::EndDisabled();
        ImGui::SetItemTooltip("Play the morph back from B to A");
    }
    ImGui::SameLine();
    if (ImGui::Button("Reset", ImVec2(smallW, 0)))
        StopAllMorphs();
    ImGui::SetItemTooltip("Stop the morph and show the starting shape again");

    if (needsMeshes && !allKeys)
        ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.4f, 1.0f), "Pick a shape for every key to bake.");
    if (captureOutsideSplats)
        ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.4f, 1.0f), ".ply captures work in Splats and Particles modes.");

    // Status: bake progress while baking, then the timeline position
    if (baking) {
        DrawBakeProgress(false);
    } else if (particles) {
        ImGui::ProgressBar(animator->GetProgress(), ImVec2(-1, 0));   // (the other modes: the Animation window's transport)
    }
    if (UsesSplats() && lastBakeMs >= 0.0f && !splatBaking)
        HintText(("Last bake: " + std::to_string((int)lastBakeMs) + " ms").c_str());
    if (renderMode == RenderMode::TriangleMorph && !morphStatus.empty() && !morphBaking && !g_segResults.empty()) {
        // how each step was built, one chip each; the full report on hover
        for (size_t k = 0; k < g_segResults.size(); ++k) {
            const TrueMorphResult& r = g_segResults[k];
            const char* kind = r.matchedByOrder ? "Direct" : r.shared ? "OT fit" : r.piecewise ? "piecewise" : "SDF";
            ImU32 col = r.shared ? IM_COL32(120, 220, 150, 255) : r.piecewise ? IM_COL32(120, 180, 255, 255)
                                                                              : IM_COL32(170, 170, 185, 255);
            char label[32];
            snprintf(label, sizeof(label), "%zu %s", k + 1, kind);
            std::string tip = std::string(r.shared ? "One mesh reshaped (wave, brush, bounce and pins all apply).\n"
                                          : r.piecewise ? "The topology changes: real meshes that switch where a hole opens or parts merge.\n"
                                                        : "The topology changes: a surface rebuilt every frame.\n") +
                              "\n" + r.status;
            if (k) ImGui::SameLine(0.0f, 4.0f);
            ImGui::PushID((int)k);
            Badge(label, col, tip.c_str());
            ImGui::PopID();
        }
    }

    // ---- 4. Settings for the selected type ----
    ImGui::Spacing();
    if (ImGui::CollapsingHeader("Settings", ImGuiTreeNodeFlags_DefaultOpen)) {
        // Quality: one bar for every costly setting. The bar moves freely while
        // dragging; the settings follow on release (a new count rebuilds the preview).
        int ceiling = SplatCeiling();
        QualitySettings atBar = SettingsFor(quality, ceiling);
        bool custom = !MatchesQuality(atBar);
        const char* tier = quality < 0.25f ? "Low" : quality < 0.5f ? "Medium" :
                           quality < 0.75f ? "High" : "Ultra";
        char barText[64];
        if (renderMode == RenderMode::Hybrid)
            snprintf(barText, sizeof(barText), "%d splats", custom ? splatCount : atBar.splatCount);
        else if (custom)
            snprintf(barText, sizeof(barText), "Custom");
        else if (renderMode == RenderMode::Splats)
            snprintf(barText, sizeof(barText), "%s - %dk splats", tier, (atBar.splatCount + 500) / 1000);
        else if (renderMode == RenderMode::TriangleMorph)
            snprintf(barText, sizeof(barText), "%s - SDF %d", tier, atBar.sdfResolution);
        else
            snprintf(barText, sizeof(barText), "%s - %d particles", tier, atBar.particleCount);

        const float qualityWidth = renderMode == RenderMode::Hybrid ?
            ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize("Quality").x -
                ImGui::GetStyle().ItemSpacing.x - ImGui::GetStyle().ItemInnerSpacing.x :
            ImGui::CalcItemWidth();
        ImGui::SetNextItemWidth(qualityWidth - ImGui::GetFrameHeight() -
                                ImGui::GetStyle().ItemInnerSpacing.x - ImGui::CalcTextSize("Auto").x);
        ImGui::SliderFloat("##quality", &quality, 0.0f, 1.0f, barText, ImGuiSliderFlags_NoInput);
        if (ImGui::IsItemActivated()) autoQuality = false;
        if (ImGui::IsItemDeactivatedAfterEdit()) ApplySettings(SettingsFor(quality, ceiling));
        ImGui::SetItemTooltip("Left = fast, right = fine.\nMoves the splat count, mixture K, samples,\n"
                              "SDF resolution and particle count together.");
        ImGui::SameLine(0.0f, ImGui::GetStyle().ItemInnerSpacing.x);
        ImGui::Checkbox("Auto", &autoQuality);
        ImGui::SetItemTooltip("Pick the quality from the chosen shapes and how fast\n"
                              "this machine has baked and drawn so far");
        ImGui::SameLine(0.0f, ImGui::GetStyle().ItemInnerSpacing.x);
        ImGui::TextUnformatted("Quality");
        if (renderMode == RenderMode::Splats) {
            int n = custom ? splatCount : atBar.splatCount;
            char est[96];
            snprintf(est, sizeof(est), "~%.1f s bake, ~%.1f ms per frame (GPU)",
                     g_perf.PredictBakeMs(n) / 1000.0, g_perf.PredictFrameMs(n));
            HintText(est);
        }

        // Settings the bar doesn't touch
        if (renderMode == RenderMode::Hybrid) {
            ImGui::Checkbox("Rigid mesh motion", &rigidInBetweens);
            ImGui::SetItemTooltip("Rebake to rotate and stretch attached faces. Multi-part meshes and meshes above 40k faces use linear vertex motion.");
            if (splatMorphActive) {
                const auto& h = *g_splatSegs[ActiveSplatSeg()].hybrid;
                ImGui::TextDisabled("Mesh motion   %s  ->  %s", h.source.rigid.Ready() ? "rigid" : "linear",
                                    h.target.rigid.Ready() ? "rigid" : "linear");
            }
            ImGui::TextDisabled("Edit timing in Animation");
        }
        if (renderMode == RenderMode::TriangleMorph) {
            ImGui::Checkbox("Surface match", &sphereMatch);
            ImGui::SetItemTooltip("During OT fitting, match closed shapes without holes through a\n"
                                  "sphere, so the in-between shape can't fold over itself.\n"
                                  "Off: pull one shape onto the other (can fold where they differ).");
            ImGui::SameLine();
            if (ImGui::Checkbox("Rigid motion", &rigidInBetweens)) g_morphShown = MorphShown::None;
            ImGui::SetItemTooltip("Turning parts keep their size mid-morph instead of collapsing\n"
                                  "(each triangle rotates and stretches; solved on the CPU).\n"
                                  "Off: straight lines per vertex.");
            ImGui::BeginDisabled(morphMethod == MorphMethod::SDF || morphMethod == MorphMethod::Piecewise);
            ImGui::Checkbox("Keep base planted", &groundBase);
            ImGui::SetItemTooltip("Press a shape down or let it rise. Shared steps keep their lowest\n"
                                  "point at the first key's base height (Y) throughout playback and GLB export.\n"
                                  "Bake again after changing this setting.");
            ImGui::Checkbox("Auto-detect vertex matches", &matchOrder);
            ImGui::SetItemTooltip("Use the original vertices when the welded triangles match in order.\n"
                                  "Otherwise use OT fitting. Pins and spectral matching also use fitting.\n"
                                  "Turn off to always fit shared meshes, then bake again.");
            ImGui::EndDisabled();
        }
        if (renderMode == RenderMode::Splats) {
            ImGui::SeparatorText("Captures (.ply)");
            // Changing the crop reloads the capture, so apply it on release, not while dragging
            static float crop = plyOptions.cropRadius;
            ImGui::SliderFloat("Crop Radius", &crop, 1.0f, 4.0f);
            if (ImGui::IsItemDeactivatedAfterEdit()) plyOptions.cropRadius = crop;
            ImGui::SetItemTooltip("Keep splats within this many times the capture's typical radius");
            const char* upAxes[] = { "As is", "Flip Y (COLMAP)", "Rotate X +90", "Rotate X -90" };
            int up = (int)plyOptions.up;
            if (ImGui::Combo("Up Axis", &up, upAxes, 4)) plyOptions.up = (PlyLoadOptions::Up)up;
            ImGui::SliderInt("Colour detail", &SplatRenderer::shDegree, 0, 3);
            ImGui::SetItemTooltip("Spherical-harmonic degree of a capture's view-dependent colour:\n"
                                  "0 = one flat colour per splat, 3 = full 3DGS shading\n"
                                  "(highlights and reflections change as you orbit)");
        }

        // Advanced: every setting by hand. Editing a costly one turns Auto off,
        // so a model change doesn't overwrite it.
        if (ImGui::TreeNode("Advanced")) {
            if (renderMode == RenderMode::Particles) {
                const char* transports[] = { "Auto", "Greedy (discrete)", "Gaussian", "Gaussian Mixture" };
                int tr = (int)particleTransport;
                if (ImGui::Combo("Transport", &tr, transports, 4)) particleTransport = (ParticleTransport)tr;
                ImGui::SetItemTooltip("%s", particleTransport == ParticleTransport::Auto ? "Greedy between two shapes, Gaussian with the blob" :
                         particleTransport == ParticleTransport::Greedy ? "Match surface samples one-to-one" :
                         particleTransport == ParticleTransport::Gaussian ? "One closed-form map T(x) = muB + A(x - muA)" :
                                                                            "K parts matched by Sinkhorn, one map per pair");
                if (particleTransport == ParticleTransport::Mixture)
                    ImGui::SliderInt("Mixture K", &particleMixtureK, 1, 32);
                if (ImGui::SliderInt("Particles", &particleCount, 100, 10000)) autoQuality = false;
                ImGui::SliderFloat("Particle Radius", &particleSystem->particleRadius, 0.01f, 1.0f);
            } else if (renderMode == RenderMode::TriangleMorph) {
                const char* methods[] = { "Auto", "Shared Topology", "SDF", "Piecewise" };
                int m = (int)morphMethod;
                if (ImGui::Combo("Method", &m, methods, 4)) morphMethod = (MorphMethod)m;
                ImGui::SetItemTooltip("%s", morphMethod == MorphMethod::Auto ? "Shared topology if both meshes match, else Piecewise" :
                         morphMethod == MorphMethod::SharedTopology ? "Use a direct vertex match when enabled and available, otherwise fit with OT" :
                         morphMethod == MorphMethod::SDF ? "Distance-field blend: any genus / parts" :
                                                           "A's mesh, then B's, along the SDF path;\n"
                                                           "they switch where a hole opens or parts merge");
                ImGui::SliderFloat("Fit Stiffness", &fitStiffness, 0.1f, 10.0f, "%.2f", ImGuiSliderFlags_Logarithmic);
                ImGui::SetItemTooltip("Shared topology: how stiffly the template keeps its shape while fitting");
                ImGui::SliderInt("Align Parts (K)", &morphMixtureK, 1, 24);
                ImGui::SetItemTooltip("SDF: how finely A and B are lined up for the blend.\n"
                                      "1 = one affine Gaussian OT map for the whole shape,\n"
                                      "K = a Gaussian mixture on each shape, matched part to part\n"
                                      "by Sinkhorn (in-between shapes stay closer to A and B).\n"
                                      "Used only as strongly as it can be without folding.");
                ImGui::Checkbox("Cotan Laplacian", &fitCotan);
                ImGui::SliderFloat("Spectral matching", &spectralWeight,0,10);
                ImGui::SetItemTooltip("Intrinsic heat signatures for related meshes; maximum 2048 vertices per mesh. Bypasses spherical matching.");
                ImGui::SetItemTooltip("Shared topology: weight the shape-keeping term by triangle angles\n"
                                      "(cotan Laplacian) instead of treating every neighbour the same");
                if (ImGui::SliderInt("SDF Resolution", &sdfResolution, 32, 160)) autoQuality = false;
                ImGui::SetItemTooltip("SDF: grid points per axis (higher = finer, slower)");
            } else {
                if (ImGui::SliderInt("Splats", &splatCount, 1000, 500000, "%d", ImGuiSliderFlags_Logarithmic))
                    autoQuality = false;
                ImGui::SliderFloat("Splat Size", &splatSizeMul, 0.3f, 3.0f);
                ImGui::SliderFloat("Curvature sampling", &curvatureSampling,0,10);
                ImGui::SetItemTooltip("Mesh sources only: concentrate samples at bends and adjust footprint coverage. Re-bake to apply.");
                ImGui::Checkbox("Area-preserving splats", &splatAreaPreserve);
                ImGui::SetItemTooltip(renderMode == RenderMode::Hybrid ?
                                      "Size attached splats to follow their triangles. Scatter also follows surface stretch in flight." :
                                      "Mid-flight, grow or shrink each splat by how much the OT map\n"
                                      "stretches its patch of surface (exact size at both ends)");
                if (ImGui::SliderInt("Mixture K", &mixtureK, 1, 128)) autoQuality = false;
                ImGui::SetItemTooltip("Gaussians fitted per shape for the OT map\n1 = original single-Gaussian map");
                ImGui::SliderFloat("Sinkhorn eps", &sinkhornEps, 0.005f, 0.5f, "%.3f", ImGuiSliderFlags_Logarithmic);
                ImGui::SetItemTooltip("Softness of the cluster-to-cluster transport plan");
                ImGui::SliderFloat("Blend Temp", &posteriorTemp, 0.25f, 8.0f, "%.2f", ImGuiSliderFlags_Logarithmic);
                ImGui::SetItemTooltip("How smoothly each splat blends between nearby clusters");
                ImGui::SliderFloat("Color Match", &colorMatch, 0.0f, 2.0f, "%.2f");
                ImGui::SetItemTooltip("0 = splats pair up by position only\nHigher = similar colours pair up\n(red parts travel to red parts)");
            }
            if (ImGui::SliderInt("Mesh Samples", &sampleCount, 500, 20000)) autoQuality = false;
            ImGui::SetItemTooltip("Surface points used to fit the Gaussians for the OT map");
            ImGui::TreePop();
        }
    }

    // ---- 5. Performance ----
    if (ImGui::CollapsingHeader("Performance")) {
        if (renderMode == RenderMode::Hybrid) {
            ImGui::TextDisabled("CPU motion / OpenGL rendering");
        } else {
            ImGui::BeginDisabled(!gpuAvailable);
            if (ImGui::Checkbox("GPU playback", &useGpu)) {
                g_morphShown = MorphShown::None;   // rebuild the current frame on the other path
                g_lastSdfT   = -1.0f;
            }
            ImGui::EndDisabled();
            ImGui::SetItemTooltip(gpuAvailable
                ? "On: per-frame morph work runs on the GPU (vertex/compute shaders).\nOff: the CPU path, for comparison."
                : "Needs OpenGL 4.3 (compute shaders)");
        }

        auto ms = [](double v) {
            static char buf[4][32];
            static int k = 0;
            k = (k + 1) % 4;
            if (v < 0.0) snprintf(buf[k], sizeof(buf[k]), "-");
            else         snprintf(buf[k], sizeof(buf[k]), "%.3f ms", v);
            return buf[k];
        };
        ImGui::Text("Frame        %.2f ms (%.0f FPS)", 1000.0f / ImGui::GetIO().Framerate,
                    ImGui::GetIO().Framerate);
        ImGui::TextDisabled("Auto quality budget: bake <= %.0f s, GPU frame <= %.0f ms",
                            kBakeBudgetMs / 1000.0, kFrameBudgetMs);
        ImGui::Text("CPU update   %s", ms(g_cpuUpdateMs));
        ImGui::Text("CPU draw     %s", ms(g_cpuDrawMs));
        bool gpuSplats = renderMode == RenderMode::Splats && splatMorphActive && SplatsOnGpu();
        if (gpuSplats) {
            ImGui::Text("GPU prep+sort %s", ms(splatRenderer->PrepSortMs()));
            ImGui::Text("GPU draw     %s", ms(splatRenderer->DrawMs()));
        } else {
            if (renderMode == RenderMode::TriangleMorph && trueMorphActive && !g_morphShared)
                ImGui::Text("GPU re-mesh  %s", g_sdfOnGpu ? ms(g_morphTimer->Ms()) : "- (CPU)");
            ImGui::Text("GPU draw     %s", ms(g_drawTimer->Ms()));
        }
        if (renderMode == RenderMode::TriangleMorph && trueMorphActive && g_morphShared &&
            rigidInBetweens && g_rigid.Ready())
            ImGui::Text("Rigid solve  %.3f ms (CPU)", g_rigid.lastMs);
        if (renderMode == RenderMode::TriangleMorph && trueMorphActive) {
            bool gpuMesh = g_sdfOnGpu && g_morphShown == MorphShown::Blend;
            ImGui::Text("Surface      %d verts, %d tris",
                        gpuMesh ? g_gpuSdf->LastVertexCount() : meshRenderer->VertexCount(),
                        gpuMesh ? g_gpuSdf->LastTriangleCount() : meshRenderer->TriangleCount());
        } else if (UsesSplats()) {
            ImGui::Text("Splats       %d", gpuSplats ? (int)splatStart.size() : (int)splatCurrent.size());
        }

        if (ImGui::Button("Verify GPU vs CPU")) VerifyGpuAgainstCpu();
        ImGui::SetItemTooltip("Topology (SDF): compare GPU and CPU mesh sizes at this t\n"
                              "Splats: check the GPU depth sort");
        if (!g_verifyText.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
            ImGui::TextWrapped("%s", g_verifyText.c_str());
            ImGui::PopStyleColor();
        }
    }

    ImGui::Spacing();
    ImGui::TextDisabled("%.0f FPS", ImGui::GetIO().Framerate);

    ImGui::PopItemWidth();
    ImGui::End();
}

// helper to reset the camera
void Window::resetCamera() {
    Cam->Reset();
    Cam->SetAspect(float(Window::width) / float(Window::height));
}

//key callbacks - for Interaction
void Window::keyCallback(GLFWwindow* window, int key, int scancode, int action, int mods) {
    if (action == GLFW_PRESS || action == GLFW_REPEAT ) {
        switch (key) {
            case GLFW_KEY_ESCAPE:
                glfwSetWindowShouldClose(window, GL_TRUE);
                break;
            case GLFW_KEY_R:
                resetCamera();
                break;
            default:
                break;
        }
    }
    // Animation shortcuts (not while typing in a field)
    if (action != GLFW_PRESS || ImGui::GetIO().WantTextInput || renderMode == RenderMode::Particles) return;
    switch (key) {
        case GLFW_KEY_SPACE: TogglePlay(); break;
        case GLFW_KEY_HOME:  animator->Seek(0.0f); break;
        case GLFW_KEY_END:   animator->Seek(1.0f); break;
        case GLFW_KEY_V:     SelectTool(MorphDirector::Tool::Navigate); break;
        case GLFW_KEY_O:     SelectTool(MorphDirector::Tool::StartPoint); break;
        case GLFW_KEY_B:     SelectTool(MorphDirector::Tool::TimingBrush); break;
        case GLFW_KEY_P:     if (renderMode == RenderMode::TriangleMorph) SelectTool(MorphDirector::Tool::Pin); break;
        default: break;
    }
}

// Pin tool: show the start (A) or the end (B) shape of the selected step,
// so the two clicks of a pin land on the right shapes.
static void ShowPinStage(bool endShape) {
    const MorphTimeline& tl = Window::timeline;
    int seg = std::clamp(tl.selected, 0, (int)tl.segs.size() - 1);
    if (Window::trueMorphActive) {
        Window::animator->Seek(endShape ? tl.SegmentEnd(seg) - 1e-4f : tl.SegmentStart(seg));
        return;
    }
    int want = endShape ? tl.keys[seg + 1] : (seg > 0 ? tl.keys[seg] : -1);
    if (want != g_previewIndexOverride) {
        g_previewIndexOverride = want;
        g_previewGen++;
    }
}

// A click (press) or drag with the current Director tool at window pixel (x, y).
static void ApplyTool(double x, double y, bool press) {
    MorphDirector& d = Window::director;
    if (g_pickPoints.empty()) return;
    Ray ray = ScreenRay((float)x, (float)y, (float)Window::width, (float)Window::height,
                        Cam->GetViewMtx(), Cam->GetProjectMtx());
    int hit = PickPoint(g_pickPoints, ray, 0.04f);
    if (hit < 0) return;
    glm::vec3 p = g_pickPoints[hit];
    MorphTimeline& tl = Window::timeline;
    int seg = UsesSplats() && Window::splatMorphActive ? std::clamp(ActiveSplatSeg(), 0, int(tl.segs.size()) - 1) : tl.selected;
    MorphStyle& style = tl.segs[seg].style;

    switch (d.tool) {
        case MorphDirector::Tool::StartPoint:
            if (!press) return;
            d.origin = p;
            d.hasOrigin = true;
            // a clicked origin means "spread from here": make sure it does
            if (style.origin != OriginMode::Clicked) {
                style.origin = OriginMode::Clicked;
                if (style.wave <= 0.0f) style.wave = 0.5f;
                tl.segs[seg].preset = -1;
                style.name = "Custom";
            }
            break;
        case MorphDirector::Tool::Flow:
            if(press && style.flowPins.size()<4096 && !g_sharedStart.empty()) {
                unsigned nearest=0;for(unsigned i=1;i<g_sharedStart.size();++i)if(Dist2(g_sharedStart[i],p)<Dist2(g_sharedStart[nearest],p))nearest=i;
                style.flowPins.push_back({g_sharedStart[nearest],style.flowDirection});
                if(style.flow==0)style.flow=.3f;
                tl.segs[seg].preset=-1;style.name="Custom";
            }
            break;
        case MorphDirector::Tool::TimingBrush: {
            // Sooner / Later; holding Ctrl paints the other way (as in Blender)
            bool later = d.brushLater != ImGui::GetIO().KeyCtrl;
            d.Paint(p, later ? 1.0f : -1.0f);
            break;
        }
        case MorphDirector::Tool::Pin:
            if (!press || Window::renderMode != RenderMode::TriangleMorph) return;
            // Pins are fitted before floor alignment, including on a rebake.
            if (Window::trueMorphActive) p.y -= d.pinWaitingForB ? g_groundShift.y : g_groundShift.x;
            if (!d.pinWaitingForB) {
                d.pendingA = p;
                d.pinWaitingForB = true;
                ShowPinStage(true);
            } else {
                tl.segs[seg].pins.push_back({ d.pendingA, p });
                d.pinWaitingForB = false;
                ShowPinStage(false);
            }
            break;
        default:
            break;
    }
}

void Window::ToolClick(double x, double y) {
    ApplyTool(x, y, true);
}

void Window::mouse_callback(GLFWwindow* window, int button, int action, int mods) {
    // Only start a drag outside the GUI, but always end it, even when the
    // button is released over a GUI window.
    bool down = (action == GLFW_PRESS) && !ImGui::GetIO().WantCaptureMouse;
    // A Director tool takes the left button; Alt + drag still orbits
    bool tool = director.tool != MorphDirector::Tool::Navigate && !(mods & GLFW_MOD_ALT) &&
                renderMode != RenderMode::Particles;
    if (button == GLFW_MOUSE_BUTTON_LEFT) {
        if (down && tool) {
            double x, y;
            glfwGetCursorPos(window, &x, &y);
            g_toolDragging = true;
            LeftDown = false;
            ApplyTool(x, y, true);
        } else {
            LeftDown = down;
        }
        if (action == GLFW_RELEASE) g_toolDragging = false;
    }
    if (button == GLFW_MOUSE_BUTTON_RIGHT) RightDown = down;
}

void Window::cursor_callback(GLFWwindow* window, double currX, double currY) {
    // the brush cursor follows the shape under the mouse
    director.hasHover = false;
    if (director.tool == MorphDirector::Tool::TimingBrush && !ImGui::GetIO().WantCaptureMouse &&
        !g_pickPoints.empty()) {
        Ray ray = ScreenRay((float)currX, (float)currY, (float)width, (float)height,
                            Cam->GetViewMtx(), Cam->GetProjectMtx());
        int hit = PickPoint(g_pickPoints, ray, 0.04f);
        if (hit >= 0) {
            director.hasHover = true;
            director.hoverPoint = g_pickPoints[hit];
        }
    }

    if(ImGui::GetIO().WantCaptureMouse){
        MouseX = (int)currX;
        MouseY = (int)currY;
        return;
    }

    int maxDelta = 100;
    int dx = glm::clamp((int)currX - MouseX, -maxDelta, maxDelta);
    int dy = glm::clamp(-((int)currY - MouseY), -maxDelta, maxDelta);

    MouseX = (int)currX;
    MouseY = (int)currY;

    // paint strokes follow the mouse
    if (g_toolDragging && director.tool == MorphDirector::Tool::TimingBrush)
        ApplyTool(currX, currY, false);

    if (LeftDown) {
        const float rate = 1.0f;
        Cam->SetAzimuth(Cam->GetAzimuth() + dx * rate);
        Cam->SetIncline(glm::clamp(Cam->GetIncline() - dy * rate, -90.0f, 90.0f));
    }
    if (RightDown) {
        const float rate = 0.005f;
        float dist = glm::clamp(Cam->GetDistance() * (1.0f - dx * rate), 0.01f, 1000.0f);
        Cam->SetDistance(dist);
    }
}
