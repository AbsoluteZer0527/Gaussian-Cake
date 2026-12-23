#include "Window.h"
#include "FormLibraryPreview.h"
#include "DirectorWidgets.h"
#include "core.h"
#include <cstdio>
#include <string>
#include <vector>

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"

#ifdef _WIN32
#include <filesystem>
#include <shlobj.h>

// On laptops with two GPUs, ask the NVIDIA / AMD driver to run this program on
// the discrete GPU instead of the integrated one (the same exports games use).
extern "C" {
    __declspec(dllexport) unsigned long NvOptimusEnablement = 1;
    __declspec(dllexport) int AmdPowerXpressRequestHighPerformance = 1;
}
#endif

extern Camera* Cam;   // Window.cpp

void error_callback(int error, const char* description) {
    // Print error.
    std::cerr << description << std::endl;
}

void setup_callbacks(GLFWwindow* window) {
    // Set the error callback.
    glfwSetErrorCallback(error_callback);
    // Set the window resize callback.
    glfwSetWindowSizeCallback(window, Window::resizeCallback);

    // Set the key callback.
    glfwSetKeyCallback(window, Window::keyCallback);

    // Set the mouse and cursor callbacks
    glfwSetMouseButtonCallback(window, Window::mouse_callback);
    glfwSetCursorPosCallback(window, Window::cursor_callback);
}

void setup_opengl_settings() {
    // Enable depth buffering.
    glEnable(GL_DEPTH_TEST);
    // Related to shaders and z value comparisons for the depth buffer.
    glDepthFunc(GL_LEQUAL);
    // Set polygon drawing mode to fill front and back of each polygon.
    glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    // Set clear color to white.
    glClearColor(1.0f, 1.0f, 1.0f, 1.0f);
}

void print_versions() {
    // Get info of GPU and supported OpenGL version.
    std::cout << "Renderer: " << glGetString(GL_RENDERER) << std::endl;
    std::cout << "OpenGL version supported: " << glGetString(GL_VERSION)
              << std::endl;

    // If the shading language symbol is defined.
#ifdef GL_SHADING_LANGUAGE_VERSION
    std::cout << "Supported GLSL version is: " << glGetString(GL_SHADING_LANGUAGE_VERSION) << std::endl;
#endif
}

// ---- Scripted runs (for testing without clicking) ----
//   menv --shot out/prefix --mode topology|particles|splats|hybrid --a teapot.obj --b bunny.obj
//        Hybrid: [--detach 0.25] [--reattach 0.75] [--surface-motion 0.75]
//        [--flight direct|fog|scatter] [--fog-strength 0.6] [--scatter 0.12]
//        [--method auto|shared|sdf|piecewise] [--transport greedy|gaussian|mixture]
//        [--k 8] [--times 0,0.5,1] [--size 1280x800] [--nogui 1]
//        [--sh 0..3] [--azimuth deg] [--distance d] [--up asis|flipy] [--gpu 0] [--temp x]
//        Morph Director: [--keys a.obj,b.obj,c.obj] [--style classic|bake|ripple|melt|pop|dissolve]
//        [--origin x,y,z] [--pin ax,ay,az:bx,by,bz] (repeatable) [--jiggle 0..1] [--wave 0..0.8]
//        [--sag x] [--tool start|brush|pin] (show the tool overlay) [--select k] (inspect step k)
//        [--rigid 0|1] (shared topology: rigid in-betweens, default on)
//        [--sphere 0|1] (shared topology: fold-free matching through the sphere, default on)
//        [--ground-base 0|1] [--match-order 0|1] (shared topology: planted base off, automatic matching on)
//        [--bench a.obj:b.obj,c.obj:d.obj] (bake each pair in Topology mode, print quality numbers)
//        [--bakeshot 5,30] (screenshots that many seconds into the bake: the progress bar)
//        [--uitest 1] (drive the Animation window with a synthetic mouse, check each control)
//        [--click x,y] (repeatable: a click of the tool at that pixel, after the bake, at time 0)
// Bakes A -> B, then saves <prefix>_t<time>.ppm for every time and exits.
struct ScriptArgs {
    std::string formProject, formTarget;
    bool formRefine = false;
    std::string shot, mode, a, b, method, transport;
    std::vector<std::string> keys;          // Morph Director timeline (overrides a / b)
    std::string style, tool;
    HybridSettings hybrid;
    std::vector<glm::vec3> origin;          // 0 or 1 entries
    std::vector<MorphPin> pins;
    float jiggle = -1.0f, wave = -1.0f, sag = -1.0f;
    int select = -1;                        // the step the Animation window shows
    std::vector<glm::vec2> clicks;
    std::vector<std::pair<std::string, std::string>> bench;   // --bench a:b,c:d
    bool uitest = false;
    std::vector<float> bakeshots;   // --bakeshot 5,30: screenshots this many seconds into the bake          // tool clicks (window pixels) before the shots
    std::vector<float> times = { 0.0f, 0.5f, 1.0f };
    int width = 800, height = 600, k = -1;
    int gpu = -1;               // 0 = force the CPU paths
    float azimuth = -1000.0f;   // camera azimuth in degrees (unset: the default view)
    float distance = -1.0f;     // camera distance (unset: the default view)
};

static bool ParseArgs(int argc, char** argv, ScriptArgs& args) {
    bool hasFlight = false, hasFog = false, hasScatter = false;
    for (int i = 1; i + 1 < argc; i += 2) {
        std::string key = argv[i], val = argv[i + 1];
        if      (key == "--shot")      args.shot = val;
        else if (key == "--form-project") args.formProject = val;
        else if (key == "--form-target") args.formTarget = val;
        else if (key == "--form-refine") args.formRefine = val == "1";
        else if (key == "--mode")      args.mode = val;
        else if (key == "--a")         args.a = val;
        else if (key == "--b")         args.b = val;
        else if (key == "--method")    args.method = val;
        else if (key == "--transport") args.transport = val;
        else if (key == "--k")         args.k = std::stoi(val);
        else if (key == "--nogui")     Window::hideGui = (val == "1");
        else if (key == "--sh")        SplatRenderer::shDegree = std::stoi(val);
        else if (key == "--gpu")       args.gpu = std::stoi(val);
        else if (key == "--temp")      Window::posteriorTemp = std::stof(val);
        else if (key == "--distance")  args.distance = std::stof(val);
        else if (key == "--azimuth")   args.azimuth = std::stof(val);
        else if (key == "--up")        Window::plyOptions.up = val == "asis" ? PlyLoadOptions::Up::AsIs
                                                                             : PlyLoadOptions::Up::FlipY;
        else if (key == "--size")      sscanf(val.c_str(), "%dx%d", &args.width, &args.height);
        else if (key == "--style")     args.style = val;
        else if (key == "--detach")    args.hybrid.detach = std::stof(val);
        else if (key == "--reattach")  args.hybrid.reattach = std::stof(val);
        else if (key == "--surface-motion") args.hybrid.surfaceMotion = std::stof(val);
        else if (key == "--flight")    { args.hybrid.flight = ParseHybridFlight(val); hasFlight = true; }
        else if (key == "--fog-strength") { args.hybrid.fogStrength = std::stof(val); hasFog = true; }
        else if (key == "--scatter")   { args.hybrid.scatter = std::stof(val); hasScatter = true; }
        else if (key == "--tool")      args.tool = val;
        else if (key == "--jiggle")    args.jiggle = std::stof(val);
        else if (key == "--wave")      args.wave = std::stof(val);
        else if (key == "--sag" || key == "--droop")    args.sag = std::stof(val);
        else if (key == "--bounce")    args.jiggle = std::stof(val);
        else if (key == "--rigid")     Window::rigidInBetweens = (val != "0");
        else if (key == "--sphere")    Window::sphereMatch = (val != "0");
        else if (key == "--ground-base") Window::groundBase = (val == "1");
        else if (key == "--match-order") Window::matchOrder = (val == "1");
        else if (key == "--select")    args.select = std::stoi(val);
        else if (key == "--uitest")    args.uitest = (val != "0");
        else if (key == "--bakeshot") {
            size_t pos = 0;
            while (pos < val.size()) {
                size_t comma = val.find(',', pos);
                if (comma == std::string::npos) comma = val.size();
                args.bakeshots.push_back(std::stof(val.substr(pos, comma - pos)));
                pos = comma + 1;
            }
        }
        else if (key == "--bench") {
            size_t pos = 0;
            while (pos < val.size()) {
                size_t comma = val.find(',', pos);
                if (comma == std::string::npos) comma = val.size();
                std::string pair = val.substr(pos, comma - pos);
                size_t colon = pair.find(':');
                if (colon == std::string::npos) { std::cerr << "--bench a.obj:b.obj,...\n"; return false; }
                args.bench.push_back({ pair.substr(0, colon), pair.substr(colon + 1) });
                pos = comma + 1;
            }
        } else if (key == "--click") {
            glm::vec2 c;
            if (sscanf(val.c_str(), "%f,%f", &c.x, &c.y) != 2) { std::cerr << "--click x,y\n"; return false; }
            args.clicks.push_back(c);
        } else if (key == "--origin") {
            glm::vec3 o;
            if (sscanf(val.c_str(), "%f,%f,%f", &o.x, &o.y, &o.z) != 3) { std::cerr << "--origin x,y,z\n"; return false; }
            args.origin = { o };
        } else if (key == "--pin") {
            MorphPin p;
            if (sscanf(val.c_str(), "%f,%f,%f:%f,%f,%f", &p.onA.x, &p.onA.y, &p.onA.z,
                       &p.onB.x, &p.onB.y, &p.onB.z) != 6) { std::cerr << "--pin ax,ay,az:bx,by,bz\n"; return false; }
            args.pins.push_back(p);
        } else if (key == "--keys") {
            size_t pos = 0;
            while (pos < val.size()) {
                size_t comma = val.find(',', pos);
                if (comma == std::string::npos) comma = val.size();
                args.keys.push_back(val.substr(pos, comma - pos));
                pos = comma + 1;
            }
        }
        else if (key == "--times") {
            args.times.clear();
            size_t pos = 0;
            while (pos < val.size()) {
                size_t comma = val.find(',', pos);
                if (comma == std::string::npos) comma = val.size();
                args.times.push_back(std::stof(val.substr(pos, comma - pos)));
                pos = comma + 1;
            }
        } else {
            std::cerr << "Unknown option " << key << "\n";
            return false;
        }
    }
    if ((hasFlight || hasFog || hasScatter) && args.mode != "hybrid") {
        std::cerr << "Flight controls require --mode hybrid\n";
        return false;
    }
    if (!hasFlight && hasFog) args.hybrid.flight = HybridFlight::Fog;
    else if (!hasFlight && hasScatter) args.hybrid.flight = HybridFlight::Scatter;
    return true;
}

static int MeshIndexByName(const std::string& name) {
    if (name.empty() || name == "blob") return 0;
    for (size_t i = 0; i < Window::meshNames.size(); ++i)
        if (Window::meshNames[i] == name) return (int)i + 1;   // index 0 is the blob
    std::cerr << "[Script] no mesh named " << name << "\n";
    return -1;
}

static void Frame(GLFWwindow* window) {
    Window::idleCallback();
    Window::displayCallback(window);
}

// --uitest: drive the Animation window with a (synthetic) mouse and check
// that each control does what it should. Prints PASS / FAIL per case.
static int RunUiTest(GLFWwindow* window) {
    ImGuiIO& io = ImGui::GetIO();
    auto moveTo = [&](ImVec2 p) {
        glfwSetCursorPos(window, p.x, p.y);
        io.AddMousePosEvent(p.x, p.y);
        Frame(window);
    };
    auto button = [&](bool down) {
        io.AddMouseButtonEvent(0, down);
        Frame(window);
    };
    auto click = [&](ImVec2 p) { moveTo(p); button(true); button(false); };
    auto drag = [&](ImVec2 a, ImVec2 b) {
        moveTo(a);
        button(true);
        for (int k = 1; k <= 6; ++k) moveTo(ImVec2(a.x + (b.x - a.x) * k / 6.0f, a.y + (b.y - a.y) * k / 6.0f));
        button(false);
    };
    auto center = [](ImVec2 a, ImVec2 b) { return ImVec2(0.5f * (a.x + b.x), 0.5f * (a.y + b.y)); };
    int failed = 0;
    auto report = [&](const char* name, bool ok, const std::string& detail) {
        std::cout << "[UiTest] " << (ok ? "PASS " : "FAIL ") << name << "  " << detail << "\n";
        if (!ok) ++failed;
    };

    // a 3-shape timeline, baked
    Window::renderMode = RenderMode::TriangleMorph;
    MorphTimeline& tl = Window::timeline;
    int a = MeshIndexByName("bunny.obj"), b = MeshIndexByName("MaleHead.obj"), c = MeshIndexByName("heart_crystal.obj");
    if (a < 0 || b < 0 || c < 0) return EXIT_FAILURE;
    tl.keys = { a, b, c };
    tl.SyncSegments();
    tl.selected = 0;
    for (int i = 0; i < 5; ++i) Frame(window);
    Window::ComputeOTAndSpawnParticles();
    while (Window::morphBaking) Frame(window);
    for (int i = 0; i < 5; ++i) Frame(window);
    ImVec2 lo, hi;

    // 1. easing: drag the Lead curve's second handle down
    {
        MorphCurve before = tl.segs[tl.selected].style.early;
        bool found = UiDebug::Get("easing:h2", lo, hi);
        if (found) drag(center(lo, hi), ImVec2(center(lo, hi).x, center(lo, hi).y + 40.0f));
        MorphCurve after = tl.segs[tl.selected].style.early;
        char d[128];
        snprintf(d, sizeof(d), "p2.y %.3f -> %.3f, preset %d", before.p2.y, after.p2.y, tl.segs[tl.selected].preset);
        report("easing handle drag", found && after.p2.y < before.p2.y - 0.05f && tl.segs[tl.selected].preset == -1, d);
    }
    // 2. easing: a click on empty canvas moves the nearest handle there
    {
        MorphCurve before = tl.segs[tl.selected].style.early;
        bool found = UiDebug::Get("easing:canvas", lo, hi);
        if (found) click(ImVec2(lo.x + 0.2f * (hi.x - lo.x), lo.y + 0.3f * (hi.y - lo.y)));
        MorphCurve after = tl.segs[tl.selected].style.early;
        char d[160];
        snprintf(d, sizeof(d), "p1 (%.2f, %.2f) -> (%.2f, %.2f)", before.p1.x, before.p1.y, after.p1.x, after.p1.y);
        report("easing click-to-nearest", found && after.p1 != before.p1, d);
    }
    // 2b. easing: a double-click puts the curve back to its preset
    {
        bool found = UiDebug::Get("easing:canvas", lo, hi);
        ImVec2 p = ImVec2(lo.x + 0.5f * (hi.x - lo.x), lo.y + 0.5f * (hi.y - lo.y));
        if (found) { click(p); click(p); }
        const MorphCurve& want = BuiltinStyles()[tl.segs[tl.selected].basePreset].early;
        report("easing double-click reset", found && tl.segs[tl.selected].style.early == want, "");
    }
    // 3. track: click at 75% of the ruler
    {
        bool found = UiDebug::Get("track", lo, hi);
        if (found) click(ImVec2(lo.x + 0.75f * (hi.x - lo.x), lo.y + 5.0f));
        float p = Window::animator->GetProgress();
        report("track scrub", found && std::abs(p - 0.75f) < 0.03f, "progress " + std::to_string(p));
    }
    // 4. style tile: Pop
    {
        bool found = UiDebug::Get("tile:Pop", lo, hi);
        if (found) click(center(lo, hi));
        report("style tile", found && tl.segs[tl.selected].preset == FindStyle("pop"),
               "preset " + std::to_string(tl.segs[tl.selected].preset));
    }
    // 5. key retime: drag the middle key right
    {
        float d0 = tl.segs[0].duration, d1 = tl.segs[1].duration, total = tl.Total();
        bool found = UiDebug::Get("track:key1", lo, hi);
        if (found) drag(center(lo, hi), ImVec2(center(lo, hi).x + 50.0f, center(lo, hi).y));
        char d[128];
        snprintf(d, sizeof(d), "%.2f + %.2f -> %.2f + %.2f (total %.2f -> %.2f)", d0, d1, tl.segs[0].duration,
                 tl.segs[1].duration, total, tl.Total());
        report("key retime", found && tl.segs[0].duration > d0 + 0.1f && std::abs(tl.Total() - total) < 1e-3f, d);
    }
    // 6. tool button: the brush
    {
        bool found = UiDebug::Get("icon:##brush", lo, hi);
        if (found) click(center(lo, hi));
        report("tool button", found && Window::director.tool == MorphDirector::Tool::TimingBrush,
               "tool " + std::to_string((int)Window::director.tool));
    }
    // Project adapters preserve authored data and leave the scene intact on failure.
    {
        Window::director.Bind({glm::vec3(0), glm::vec3(0.1f,0,0)}, 0.1f, 0);
        Window::director.Paint(glm::vec3(0), -1);
        Window::director.hasOrigin = true;
        Window::director.origin = glm::vec3(0.2f, 0.3f, 0.4f);
        float duration = tl.segs[0].duration;
        Window::autoQuality = false;
        Window::sampleCount = 1234;
        auto curve = tl.segs[0].style.early;
        auto paint = Window::director.CapturePaint(0);
        std::string error;
        bool saved = Window::SaveMorphProject("ui_test.gcproject", error);
        report("save project", saved, error);
        if (saved) {
            tl.segs[0].duration = 99;
            Window::director.origin = glm::vec3(0);
            bool loaded = Window::LoadMorphProject("ui_test.gcproject", error);
            bool paintRestored = Window::director.CapturePaint(0).values == paint.values;
            Frame(window); // Automatic quality must not replace the restored settings.
            report("load project", loaded && tl.segs[0].duration == duration && tl.segs[0].style.early == curve &&
                Window::sampleCount == 1234 && !Window::autoQuality &&
                Window::director.origin == glm::vec3(0.2f,0.3f,0.4f) &&
                paintRestored, error);
            bool rejected = !Window::LoadMorphProject("missing_project.gcproject", error);
            report("failed load preserves project", rejected && tl.segs[0].duration == duration, error);
        }
    }
    // Splats use the same project workflow, including resolved quality and capture settings.
    {
        Window::renderMode=RenderMode::Splats;
        Window::autoQuality=false;
        Window::splatCount=512;Window::sampleCount=321;Window::mixtureK=3;
        Window::splatSizeMul=0.75f;Window::colorMatch=0.6f;Window::splatAreaPreserve=false;
        Window::plyOptions.up=PlyLoadOptions::Up::AsIs;Window::plyOptions.cropRadius=2.0f;
        std::string error;
        bool saved=Window::SaveMorphProject("ui_splats.gcproject",error);
        report("save splat project",saved,error);
        Window::renderMode=RenderMode::TriangleMorph;
        Window::splatCount=999;Window::splatSizeMul=2;Window::splatAreaPreserve=true;
        bool loaded=Window::LoadMorphProject("ui_splats.gcproject",error);
        Frame(window);
        report("load splat project",loaded&&Window::renderMode==RenderMode::Splats&&
            Window::splatCount==512&&Window::sampleCount==321&&Window::mixtureK==3&&
            Window::splatSizeMul==0.75f&&Window::colorMatch==0.6f&&!Window::splatAreaPreserve&&
            Window::plyOptions.up==PlyLoadOptions::Up::AsIs&&Window::plyOptions.cropRadius==2.0f&&!Window::autoQuality,error);
    }
    {
        bool found = UiDebug::Get("mode:hybrid", lo, hi);
        if (found) click(center(lo, hi));
        Frame(window);
        report("select Hybrid", found && Window::renderMode == RenderMode::Hybrid, "");
        tl.selected = 0;
        Frame(window);
        auto setTime = [&](const char* name, float fraction) {
            if (!UiDebug::Get(name, lo, hi)) return false;
            click(ImVec2(lo.x + fraction * (hi.x - lo.x), (lo.y + hi.y) * 0.5f));
            return true;
        };
        bool edited = setTime("hybrid:Detach", 0.36f) && setTime("hybrid:Reattach", 0.64f);
        bool fog = tl.segs.front().hybrid.flight == HybridFlight::Direct &&
                   setTime("hybrid:Fog", 0.5f) && setTime("hybrid:strength", 0.5f);
        const auto settings = tl.segs.front().hybrid;
        report("Hybrid fog controls", fog && settings.flight == HybridFlight::Fog &&
               std::abs(settings.fogStrength - 0.5f) < 0.04f && tl.segs.back().hybrid.flight == HybridFlight::Direct,
               std::to_string(settings.fogStrength));
        report("Hybrid timing sliders", edited && std::abs(settings.detach - 0.36f) < 0.04f &&
               std::abs(settings.reattach - 0.64f) < 0.04f && tl.segs.back().hybrid.detach == 0.25f,
               std::to_string(settings.detach) + " -> " + std::to_string(settings.reattach));
        std::string error;
        bool saved = Window::SaveMorphProject("ui_hybrid.gcproject", error);
        tl.segs.front().hybrid = {};
        bool loaded = saved && Window::LoadMorphProject("ui_hybrid.gcproject", error);
        report("Hybrid project", loaded && Window::renderMode == RenderMode::Hybrid &&
               tl.segs.front().hybrid.flight == settings.flight &&
               tl.segs.front().hybrid.fogStrength == settings.fogStrength &&
               tl.segs.front().hybrid.detach == settings.detach &&
               tl.segs.front().hybrid.reattach == settings.reattach, error);
        if (loaded) {
            Window::ComputeOTAndSpawnParticles();
            while (Window::splatBaking) Frame(window);
            Frame(window);
            bool scrubbed = setTime("hybrid:phases", 0.5f);
            auto place = tl.Locate(Window::animator->GetProgress());
            report("Hybrid phase scrub", scrubbed && Window::splatMorphActive && place.seg == 0 &&
                   std::abs(place.local - 0.5f) < 0.02f, std::to_string(place.local));
            bool switched = setTime("hybrid:Scatter", 0.5f) && tl.segs.front().hybrid.flight == HybridFlight::Scatter &&
                            setTime("hybrid:Direct", 0.5f) && tl.segs.front().hybrid.flight == HybridFlight::Direct;
            report("Hybrid live flight changes", switched && Window::splatMorphActive && !Window::splatBaking, "");
            bool live = setTime("hybrid:Detach", 0.95f);
            const auto& timing = tl.segs.front().hybrid;
            report("Hybrid live edit clamps before landing", live && Window::splatMorphActive &&
                   !Window::splatBaking && timing.Valid() && timing.reattach - timing.detach < 0.01f, "");
        }
    }
    std::cout << "[UiTest] " << (failed ? std::to_string(failed) + " failed" : "all passed") << "\n";
    return failed ? EXIT_FAILURE : EXIT_SUCCESS;
}

// --bench: bake each pair in Topology mode and print its quality numbers.
static int RunBench(GLFWwindow* window, const ScriptArgs& args) {
    Window::renderMode = RenderMode::TriangleMorph;
    for (int i = 0; i < 3; ++i) Frame(window);
    for (const auto& pair : args.bench) {
        int a = MeshIndexByName(pair.first), b = MeshIndexByName(pair.second);
        if (a < 0 || b < 0) return EXIT_FAILURE;
        Window::timeline.keys = { a, b };
        Window::timeline.SyncSegments();
        Frame(window);
        Window::ComputeOTAndSpawnParticles();
        double start = glfwGetTime();
        while (Window::morphBaking) {
            Frame(window);
            if (glfwGetTime() - start > 900.0) { std::cerr << "[Bench] timed out\n"; return EXIT_FAILURE; }
        }
        Frame(window);
        Window::BenchReport(pair.first + "->" + pair.second);
    }
    return EXIT_SUCCESS;
}

static int RunScript(GLFWwindow* window, const ScriptArgs& args) {
    if (args.uitest) return RunUiTest(window);
    if (!args.bench.empty()) return RunBench(window, args);
    if (args.mode == "topology")       Window::renderMode = RenderMode::TriangleMorph;
    else if (args.mode == "particles") Window::renderMode = RenderMode::Particles;
    else if (args.mode == "splats")    Window::renderMode = RenderMode::Splats;
    else if (args.mode == "hybrid") {
        if (!args.hybrid.Valid()) {
            std::cerr << "[Script] Hybrid needs 0 <= detach < reattach <= 1, surface motion, fog strength and scatter in [0,1]\n";
            return EXIT_FAILURE;
        }
        Window::renderMode = RenderMode::Hybrid;
    }
    if (args.method == "auto")      Window::morphMethod = MorphMethod::Auto;
    if (args.method == "shared")    Window::morphMethod = MorphMethod::SharedTopology;
    if (args.method == "sdf")       Window::morphMethod = MorphMethod::SDF;
    if (args.method == "piecewise") Window::morphMethod = MorphMethod::Piecewise;
    if (args.transport == "greedy")   Window::particleTransport = ParticleTransport::Greedy;
    if (args.transport == "gaussian") Window::particleTransport = ParticleTransport::Gaussian;
    if (args.transport == "mixture")  Window::particleTransport = ParticleTransport::Mixture;
    if (args.k > 0) Window::mixtureK = Window::particleMixtureK = Window::morphMixtureK = args.k;

    int a = MeshIndexByName(args.a), b = MeshIndexByName(args.b);
    if (a < 0 || b < 0) return EXIT_FAILURE;
    Window::meshIndexA = a;
    Window::meshIndexB = b;

    // Morph Director: the shape timeline and the first step's style
    MorphTimeline& tl = Window::timeline;
    tl.keys = { a, b };
    if (!args.keys.empty()) {
        tl.keys.clear();
        for (const std::string& k : args.keys) {
            int idx = MeshIndexByName(k);
            if (idx < 0) return EXIT_FAILURE;
            tl.keys.push_back(idx);
        }
        Window::meshIndexA = tl.keys[0];
        Window::meshIndexB = tl.keys[1];
    }
    tl.SyncSegments();
    for (size_t k = 0; k < tl.segs.size(); ++k) {
        tl.segs[k].hybrid = args.hybrid;
        if (!args.style.empty()) {
            int st = FindStyle(args.style);
            if (st < 0) { std::cerr << "[Script] no style named " << args.style << "\n"; return EXIT_FAILURE; }
            tl.ApplyPreset((int)k, st);
        }
        MorphStyle& style = tl.segs[k].style;
        if (args.jiggle >= 0.0f) style.jiggle = args.jiggle;
        if (args.wave >= 0.0f)   style.wave = args.wave;
        if (args.sag >= 0.0f)    style.sag = args.sag;
    }
    tl.segs[0].pins = args.pins;
    if (args.select >= 0) tl.selected = std::min(args.select, (int)tl.segs.size() - 1);
    if (!args.origin.empty()) {
        Window::director.origin = args.origin[0];
        Window::director.hasOrigin = true;
        for (auto& seg : tl.segs) seg.style.origin = OriginMode::Clicked;
    }
    if (args.tool == "origin" || args.tool == "start") Window::director.tool = MorphDirector::Tool::StartPoint;
    if (args.tool == "paint"  || args.tool == "brush") Window::director.tool = MorphDirector::Tool::TimingBrush;
    if (args.tool == "pin")    Window::director.tool = MorphDirector::Tool::Pin;

    if (args.azimuth > -999.0f) Cam->SetAzimuth(args.azimuth);
    if (args.gpu == 0) Window::useGpu = false;
    if (args.distance > 0.0f) Cam->SetDistance(args.distance);
    for (int i = 0; i < 5; ++i) Frame(window);
    Window::ComputeOTAndSpawnParticles();

    double start = glfwGetTime();
    size_t nextBakeShot = 0;
    for (;;) {
        if (nextBakeShot < args.bakeshots.size() && glfwGetTime() - start >= args.bakeshots[nextBakeShot]) {
            char name[64];
            snprintf(name, sizeof(name), "_baking%.0fs.ppm", args.bakeshots[nextBakeShot]);
            Window::screenshotPath = args.shot + name;
            ++nextBakeShot;
        }
        Frame(window);
        bool busy = Window::morphBaking || Window::splatBaking;
        bool ready = Window::trueMorphActive || Window::splatMorphActive || Window::particleMorphActive;
        if (!busy && ready) break;
        if (!busy && glfwGetTime() - start > 2.0) {
            std::cerr << "[Script] bake produced nothing\n";
            return EXIT_FAILURE;
        }
        if (glfwGetTime() - start > 900.0) {
            std::cerr << "[Script] bake timed out\n";
            return EXIT_FAILURE;
        }
    }
    std::cout << "[Script] bake finished in " << glfwGetTime() - start << " s\n";

    if (!args.clicks.empty()) {
        Window::animator->Seek(0.0f);
        for (int i = 0; i < 3; ++i) Frame(window);
        for (const glm::vec2& c : args.clicks) {
            Window::ToolClick(c.x, c.y);
            Frame(window);
        }
        std::cout << "[Script] origin " << (Window::director.hasOrigin ? "set" : "not set") << " at "
                  << Window::director.origin.x << ", " << Window::director.origin.y << ", "
                  << Window::director.origin.z << "; " << Window::timeline.segs[0].pins.size() << " pins\n";
    }

    for (float t : args.times) {
        Window::animator->Seek(t);
        for (int i = 0; i < 4; ++i) Frame(window);
        char name[64];
        snprintf(name, sizeof(name), "_t%.2f.ppm", t);
        Window::screenshotPath = args.shot + name;
        Frame(window);
    }
    if (Window::RigidSolveMs() >= 0.0) std::cout << "[Script] rigid solve " << Window::RigidSolveMs() << " ms\n";
    return EXIT_SUCCESS;
}

int main(int argc, char** argv) {
    ScriptArgs script;
    try {
        if (!ParseArgs(argc, argv, script)) return EXIT_FAILURE;
    } catch (const std::exception& e) {
        std::cerr << "[Script] " << e.what() << '\n';
        return EXIT_FAILURE;
    }

    // Create the GLFW window.
    GLFWwindow* window = Window::createWindow(script.width, script.height);
    if (!window) exit(EXIT_FAILURE);

    // Print OpenGL and GLSL versions.
    print_versions();
    // Setup callbacks.
    setup_callbacks(window);
    // Setup OpenGL settings.
    setup_opengl_settings();

    // Setup Dear ImGui context
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO(); (void)io;
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;     // Enable Keyboard Controls
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableGamepad;      // Enable Gamepad Controls

    // Setup scaling
    float main_scale = ImGui_ImplGlfw_GetContentScaleForMonitor(glfwGetPrimaryMonitor());
    ImGuiStyle& style = ImGui::GetStyle();
    style.ScaleAllSizes(main_scale);        // Bake a fixed style scale. (until we have a solution for dynamic style scaling, changing this requires resetting Style + calling this again)
    style.FontScaleDpi = main_scale;        // Set initial font scale. (using io.ConfigDpiScaleFonts=true makes this unnecessary. We leave both here for documentation purpose)

#ifdef _WIN32
    // Keep the default UI metrics and fill missing glyphs in model names and paths.
    io.Fonts->AddFontDefault();
    wchar_t fontDir[MAX_PATH];
    if (SUCCEEDED(SHGetFolderPathW(nullptr, CSIDL_FONTS, nullptr, SHGFP_TYPE_CURRENT, fontDir))) {
        ImFontConfig fallback;
        fallback.MergeMode = true;
        fallback.Flags = ImFontFlags_NoLoadError;
        for (const auto* name : {L"msyh.ttc", L"YuGothM.ttc", L"malgun.ttf", L"segoeui.ttf"}) {
            const auto path = (std::filesystem::path(fontDir) / name).u8string();
            if (io.Fonts->AddFontFromFileTTF(path.c_str(), 13.0f, &fallback)) break;
        }
    }
#endif

    // Setup Platform/Renderer backends
    ImGui_ImplGlfw_InitForOpenGL(window, true);

    // GL 3.0 + GLSL 130
    // A core profile (macOS) needs GLSL 150 for ImGui's shaders
    GLint profile = 0;
    glGetIntegerv(GL_CONTEXT_PROFILE_MASK, &profile);
    const char* glsl_version = (profile & GL_CONTEXT_CORE_PROFILE_BIT) ? "#version 150" : "#version 130";
    ImGui_ImplOpenGL3_Init(glsl_version);


    // Initialize the shader program; exit if initialization fails.
    if (!Window::initializeProgram()) exit(EXIT_FAILURE);
    // Initialize objects/pointers for rendering; exit if initialization fails.
    if (!Window::initializeObjects()) exit(EXIT_FAILURE);

    if (!script.formProject.empty()) {
        try {
            FormPreview::Load(script.formProject);
            FormPreview::SetSplats(script.mode == "splats");
            FormPreview::SetRefined(script.formRefine);
            Cam->SetDistance(script.distance > 0 ? script.distance : 4.5f);
            if (script.azimuth > -999) Cam->SetAzimuth(script.azimuth);
            if (!script.formTarget.empty()) FormPreview::MorphTo(script.formTarget);
            if (!script.shot.empty()) {
                FormPreview::WaitForTransport();
                for (float t : script.times) {
                    FormPreview::Seek(t);
                    for (int i=0;i<3;++i) Frame(window);
                    char suffix[64]; snprintf(suffix,sizeof(suffix),"_t%.2f.ppm",t);
                    Window::screenshotPath=script.shot+suffix;
                    Frame(window);
                }
                std::cout << "[Forms] GPU preview capture complete\n";
                Window::cleanUp(); glfwDestroyWindow(window); glfwTerminate();
                return EXIT_SUCCESS;
            }
        } catch (const std::exception& e) {
            std::cerr << "[Forms] " << e.what() << '\n';
            Window::cleanUp(); glfwDestroyWindow(window); glfwTerminate();
            return EXIT_FAILURE;
        }
    }

    if (!script.shot.empty() || !script.bench.empty() || script.uitest) {
        int code = RunScript(window, script);
        Window::cleanUp();
        glfwDestroyWindow(window);
        glfwTerminate();
        exit(code);
    }

    // Loop while GLFW window should stay open.
    while (!glfwWindowShouldClose(window)) {
        // Main render display callback. Rendering of objects is done here.
        Window::displayCallback(window);

        // Idle callback. Updating objects, etc. can be done here.
        Window::idleCallback();
    }

    Window::cleanUp();
    // Destroy the window.
    glfwDestroyWindow(window);
    // Terminate GLFW.
    glfwTerminate();

    exit(EXIT_SUCCESS);
}
