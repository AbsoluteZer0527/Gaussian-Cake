#include "FormLibraryPreview.h"
#include "FormStateGraph.h"
#include "FormLibraryIO.h"
#include "FormTransportIO.h"
#include "AtomicFile.h"
#include "FilePicker.h"
#include "MeshRenderer.h"
#include "SplatRenderer.h"
#include "Shader.h"
#include "imgui.h"
#include <GLFW/glfw3.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <future>
#include <limits>
#include <memory>
#include <numeric>
#include <sstream>
#include <stdexcept>

namespace FormPreview {
namespace {
std::shared_ptr<FormLibraryBundle> library;
std::unique_ptr<MeshRenderer> mesh;
std::unique_ptr<SplatRenderer> splats;
GLuint meshProgram = 0;
SplatFormPlayer splatPlayer;
SplatFormLibrary transportPair;
struct PreparedPair {
    SplatFormLibrary library;
    std::vector<uint32_t> ids;
    FormTransportMap map;
    std::vector<glm::vec3> velocity;
    size_t target = 0;
};
std::future<PreparedPair> refining;
std::vector<uint32_t> targetIds;
size_t targetChoice = 0;
bool refineTransport = false;
bool momentum = false;
bool pausedBeforeRefinement = false;
TopologyFormPlayer topologyPlayer;
bool panel = false, visible = false, useSplats = false, paused = false, gpu = false;
float progress = 1.0f, duration = 1.5f, activeDuration = 1.5f;
int startChoice = 0;
std::string projectPath, pendingProjectPath, notice;
char exportDirectory[2048] = "out/form-library";
std::future<FormLibraryBundle> loading;
std::future<std::string> exporting;
std::vector<Splat> cpuSplats;
glm::vec3 previewCenter(0);
bool HasSplats() {
    return library && !library->splats.forms.empty();
}
bool HasTopology() {
    return library && !library->topology.forms.empty();
}
const std::vector<std::string>& Names() {
    return HasSplats() ? library->splats.names : library->topology.names;
}

template <typename T> bool IsReady(const std::future<T>& job) {
    return job.valid() && job.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}

float DisplayColor(float linear) {
    return linear <= .0031308f ? 12.92f * linear : 1.055f * std::pow(linear, 1.0f / 2.4f) - .055f;
}

PreparedPair CurrentPair(size_t target) {
    splatPlayer.Seek(progress);
    PreparedPair pair;
    pair.target = target;
    pair.library.names = {"current", "destination"};
    pair.library.duration = duration;
    pair.library.forms.push_back(splatPlayer.Current());
    pair.velocity=splatPlayer.Velocity();
    std::vector<Splat> destination;
    destination.reserve(targetIds.size());
    for (auto id : targetIds)
        destination.push_back(library->splats.forms[target][id]);
    pair.library.forms.push_back(std::move(destination));
    pair.ids = targetIds;
    return pair;
}

PreparedPair RefinePair(PreparedPair pair) {
    pair.map = PrepareFormTransport(pair.library, 0, 1);
    pair.library.forms[1] = ApplyFormTransport(pair.library.forms[1], pair.map);
    const auto previous = pair.ids;
    for (size_t i = 0; i < previous.size(); ++i)
        pair.ids[i] = previous[pair.map.permutation[i]];
    return pair;
}

void SaveDuration() {
    try {
        library->splats.duration = library->topology.duration = duration;
        SaveFormProjectSettings(projectPath, *library);
        notice = "Project saved.";
    } catch (const std::exception& e) {
        notice = e.what();
    }
}

void BeginExport() {
    // Capture the selected library and settings; the UI may load another project
    // while this immutable snapshot is being written on the export worker.
    auto source = std::make_shared<FormLibraryBundle>(*library);
    const std::string directory = exportDirectory;
    const std::string sourceProject = projectPath;
    const float selectedDuration = duration;
    const bool exportMap = refineTransport && size_t(startChoice) != targetChoice;
    const std::string from = Names()[startChoice], to = Names()[targetChoice];
    exporting = std::async(std::launch::async, [source, sourceProject, directory, selectedDuration, exportMap,
                                                from, to] {
        try {
            auto value = *source;
            value.splats.duration = value.topology.duration = selectedDuration;
            auto report = ExportFormProject(sourceProject, directory, value);
            if (exportMap)
                RefineExportedForms(
                    (std::filesystem::u8path(directory) / "library.json").u8string(), {{from, to}});
            return "Exported " + std::to_string(report.forms) + " forms to " + directory +
                   (exportMap ? " with refined " + from + " <-> " + to + " maps" : "");
        } catch (const std::exception& e) {
            return std::string("Export failed: ") + e.what();
        }
    });
}

void UploadPair() {
    if (HasTopology()) {
        topologyPlayer.Seek(0);
        auto a = topologyPlayer.Current();
        const auto& b = library->topology.forms[topologyPlayer.Target()];
        mesh->InitializeMorph(a.positions, b.positions, library->topology.indices, a.colors,
                              b.colors);
    }
    if (HasSplats() && gpu)
        splats->UploadKeyframes(splatPlayer.Start(), splatPlayer.End(), {});
}
void Bind(FormLibraryBundle value) {
    ValidateFormLibrary(value);
    library = std::make_shared<FormLibraryBundle>(std::move(value));
    glm::vec3 low(std::numeric_limits<float>::max()), high(-std::numeric_limits<float>::max());
    if (HasTopology())
        for (const auto& form : library->topology.forms)
            for (const auto& point : form.positions) {
                low = glm::min(low, point);
                high = glm::max(high, point);
            }
    else
        for (const auto& form : library->splats.forms)
            for (const auto& point : form) {
                low = glm::min(low, point.mean);
                high = glm::max(high, point.mean);
            }
    previewCenter = (low + high) * .5f;
    if (!mesh)
        mesh = std::make_unique<MeshRenderer>();
    if (!splats) {
        splats = std::make_unique<SplatRenderer>();
        if (!splats->Initialize())
            throw std::runtime_error("Cannot initialize form splat renderer");
        splats->linearColorInput = true;
        gpu = GpuComputeAvailable() && splats->InitializeGpu();
        splats->SetClock(0, 1, 0);
    }
    if (!meshProgram)
        meshProgram = LoadShaders("shaders/morph.vert", "shaders/forms.frag");
    if (!meshProgram)
        throw std::runtime_error("Cannot initialize form mesh shader");
    if (HasSplats()) {
        auto initial = library->stateMachine.enabled ? FindForm(Names(), library->stateMachine.initial) : 0;
        splatPlayer.Bind(library->splats, initial);
        targetIds.resize(library->splats.forms[0].size());
        std::iota(targetIds.begin(), targetIds.end(), 0u);
    }
    targetChoice = library->stateMachine.enabled ? FindForm(Names(), library->stateMachine.initial) : 0;
    refineTransport = false;
    if (HasTopology())
        topologyPlayer.Bind(library->topology, targetChoice);
    duration = HasSplats() ? library->splats.duration : library->topology.duration;
    if (!HasTopology())
        useSplats = true;
    if (!HasSplats())
        useSplats = false;
    progress = 1;
    startChoice = int(targetChoice);
    paused = false;
    UploadPair();
    visible = panel = true;
    notice = "Library ready.";
}
void StartAt(size_t index) {
    if (HasSplats()) {
        splatPlayer.Bind(library->splats, index);
        std::iota(targetIds.begin(), targetIds.end(), 0u);
    }
    if (HasTopology())
        topologyPlayer.Bind(library->topology, index);
    targetChoice = index;
    progress = 1;
    UploadPair();
}
void UsePair(PreparedPair prepared) {
    targetChoice = prepared.target;
    transportPair = std::move(prepared.library);
    targetIds = std::move(prepared.ids);
    splatPlayer.Bind(transportPair);
    splatPlayer.preserveMomentum=momentum;
    splatPlayer.MorphTo(1, activeDuration);
    if(momentum) splatPlayer.SetStartVelocity(prepared.velocity);
    progress = 0;
    paused = false;
    UploadPair();
}
void PollTransport() {
    if (!IsReady(refining))
        return;
    try {
        auto result = refining.get();
        std::ostringstream status;
        const auto& m = result.map;
        status << "Refined travel RMS " << m.before.rmsDistance << " -> " << m.after.rmsDistance
               << "; objective " << m.before.objective << " -> " << m.after.objective
               << "; prepared in " << m.milliseconds << " ms. Endpoint attributes preserved.";
        UsePair(std::move(result));
        notice = status.str();
    } catch (const std::exception& e) {
        paused = pausedBeforeRefinement;
        notice = std::string("Transport failed: ") + e.what();
    }
}
} // namespace

void Open() {
    panel = true;
}
bool Active() {
    return visible && library != nullptr;
}
bool Preparing() {
    return loading.valid() || refining.valid();
}
void Load(const std::string& path) {
    if (Preparing())
        throw std::runtime_error("Wait for the current preparation before loading another project");
    Bind(LoadFormProject(path));
    projectPath = path;
}
void SetSplats(bool enabled) {
    useSplats = HasSplats() && (enabled || !HasTopology());
}
void SetRefined(bool enabled) {
    refineTransport = enabled && HasSplats() && !HasTopology();
}
void WaitForTransport() {
    if (refining.valid())
        refining.wait();
    PollTransport();
}
void MorphTo(const std::string& name) {
    if (!library)
        throw std::runtime_error("Load a form library first");
    if (Preparing())
        return;
    auto index = FindForm(Names(), name);
    if (targetChoice == index)
        return;
    const float seconds = FormTransitionDuration(library->stateMachine, Names()[targetChoice], name, duration);
    if (seconds < 0) {
        notice = "No arrow from " + Names()[targetChoice] + " to " + name + ".";
        return;
    }
    activeDuration = seconds;
    if (HasSplats() && !HasTopology()) {
        auto pair = CurrentPair(index);
        if (refineTransport) {
            pausedBeforeRefinement = paused;
            paused = true;
            notice = "Refining current pose to destination on a worker...";
            refining = std::async(std::launch::async, RefinePair, std::move(pair));
        } else
            UsePair(std::move(pair));
        return;
    }
    splatPlayer.preserveMomentum=topologyPlayer.preserveMomentum=momentum;
    targetChoice = index;
    // Evaluate only on a retarget: normal GPU playback sends one clock value.
    if (HasSplats()) {
        splatPlayer.Seek(progress);
        splatPlayer.MorphTo(index, activeDuration);
    }
    if (HasTopology()) {
        topologyPlayer.Seek(progress);
        topologyPlayer.MorphTo(index, activeDuration);
    }
    progress = 0;
    paused = false;
    UploadPair();
}
void Seek(float value) {
    progress = std::clamp(value, 0.0f, 1.0f);
    paused = true;
}
void Tick(float seconds) {
    PollTransport();
    if (Active() && !paused)
        progress = std::min(1.0f, progress + seconds / activeDuration);
}
void Draw(const glm::mat4& view, const glm::mat4& projection) {
    if (!Active())
        return;
    const float t = FormEase(progress);
    glm::mat4 offset(1.0f);
    offset[3] = glm::vec4(-previewCenter, 1);
    const auto centeredView = view * offset;
    if (!useSplats) {
        if(momentum) { topologyPlayer.Seek(progress);auto pose=topologyPlayer.Current();
            if(mesh->IsMorphTarget()) mesh->Initialize(pose.positions,library->topology.indices,pose.colors);
            else mesh->UpdatePositions(pose.positions,pose.colors); }
        mesh->morphT = momentum?0.f:t;
        mesh->Draw(meshProgram, projection * centeredView);
    } else if (gpu && !momentum) {
        splats->DrawMorph(t, 1, 0, centeredView, projection);
    } else {
        splatPlayer.Seek(progress);cpuSplats=splatPlayer.Current();
        for (auto& s : cpuSplats)
            for (int k = 0; k < 3; ++k)
                s.color[k] = DisplayColor(s.color[k]);
        splats->Draw(cpuSplats, centeredView, projection);
    }
}
void GUI(bool canPrepare) {
    PollTransport();
    if (IsReady(loading)) {
        try {
            Bind(loading.get());
            projectPath = pendingProjectPath;
        } catch (const std::exception& e) {
            notice = e.what();
        }
        pendingProjectPath.clear();
    }
    if (IsReady(exporting))
        notice = exporting.get();
    if (!panel)
        return;
    const auto* viewport = ImGui::GetMainViewport();
    const ImVec2 maximum(std::max(320.f, viewport->WorkSize.x - 24),
                         std::max(240.f, viewport->WorkSize.y - 24));
    ImGui::SetNextWindowSizeConstraints(ImVec2(320, 240), maximum);
    ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + 12, viewport->WorkPos.y + 12), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(std::min(600.f, maximum.x), std::min(740.f, maximum.y)), ImGuiCond_FirstUseEver);
    auto background = ImGui::GetStyleColorVec4(ImGuiCol_WindowBg);
    background.w = 1;
    ImGui::PushStyleColor(ImGuiCol_WindowBg, background);
    const bool expanded = ImGui::Begin("Form state machine", &panel);
    ImGui::PopStyleColor();
    if (!expanded) {
        ImGui::End();
        return;
    }
    ImGui::BeginDisabled(loading.valid() || refining.valid() || !canPrepare);
    if (ImGui::Button(loading.valid() ? "Preparing..." : "Open...")) {
        try {
            if (auto path = PickFile(glfwGetCurrentContext(), FilePick::LoadForms, projectPath)) {
                pendingProjectPath = *path;
                loading = std::async(std::launch::async,
                                     [path = *path] { return LoadFormProject(path); });
            }
        } catch (const std::exception& e) {
            notice = e.what();
        }
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(!library || loading.valid());
    if (ImGui::Button("Save project")) SaveDuration();
    ImGui::EndDisabled();
    if (!projectPath.empty()) {
        ImGui::TextDisabled("%s",
                            std::filesystem::u8path(projectPath).filename().u8string().c_str());
        ImGui::SetItemTooltip("%s", projectPath.c_str());
    }
    if (library) {
        ImGui::Separator();
        ImGui::TextDisabled("%zu forms / %zu splats / %zu vertices", Names().size(),
                            HasSplats() ? library->splats.forms[0].size() : 0,
                            HasTopology() ? library->topology.forms[0].positions.size() : 0);
        ImGui::BeginDisabled(refining.valid() || loading.valid());
        ImGui::SliderFloat("Duration", &duration, .1f, 10.0f, "%.2f s");
        ImGui::SetItemTooltip("Default duration for transitions without an arrow override.");
        DrawFormStateGraph(library->stateMachine, Names(), targetChoice, duration,
                           [](size_t i) { MorphTo(Names()[i]); });
        if (ImGui::CollapsingHeader("Preview")) {
        ImGui::Checkbox("Show in viewport", &visible);
        ImGui::BeginDisabled(progress<1);
        if(ImGui::Checkbox("Preserve position velocity", &momentum)) UploadPair();
        ImGui::SetItemTooltip("Hermite paths on redirection; may overshoot. Refined mapping preparation still pauses playback. Uses CPU reference preview.");
        ImGui::EndDisabled();
        ImGui::BeginDisabled(!HasSplats() || !HasTopology());
        ImGui::Checkbox("Gaussian splats", &useSplats);
        ImGui::EndDisabled();
        if (HasSplats() && !HasTopology()) {
            ImGui::Checkbox("Refine splat transport", &refineTransport);
            ImGui::SetItemTooltip("Optimize the next transition on a worker. Equal-mass position + "
                                  "linear-color cost; approximate, not globally optimal.");
        }
        if (ImGui::BeginCombo("Start form", Names()[startChoice].c_str())) {
            for (size_t i = 0; i < Names().size(); ++i)
                if (ImGui::Selectable(Names()[i].c_str(), int(i) == startChoice))
                    startChoice = int(i);
            ImGui::EndCombo();
        }
        if (ImGui::Button("Set start"))
            StartAt(size_t(startChoice));
        if (ImGui::SliderFloat("Progress", &progress, 0, 1, "%.2f"))
            paused = true;
        if (ImGui::Button(paused ? "Resume" : "Pause"))
            paused = !paused;
        ImGui::SameLine();
        ImGui::TextDisabled("%s", useSplats && gpu ? "GPU interpolation + sorting"
                                                   : "Direct form interpolation");
        }
        ImGui::EndDisabled();
        ImGui::Separator();
        ImGui::BeginDisabled(loading.valid());
        ImGui::InputText("Export folder", exportDirectory, sizeof(exportDirectory));
        ImGui::BeginDisabled(exporting.valid() || refining.valid());
        if (ImGui::Button(exporting.valid() ? "Exporting..." : "Export form library"))
            BeginExport();
        ImGui::EndDisabled();
        if (refineTransport)
            ImGui::TextWrapped(
                "Export includes a canonical map between Start form and the selected destination, "
                "plus its inverse. Mid-morph snapshots are preview only.");
        ImGui::EndDisabled();
    }
    if (!notice.empty())
        ImGui::TextWrapped("%s", notice.c_str());
    ImGui::End();
}
void Shutdown() {
    if (loading.valid())
        loading.wait();
    if (exporting.valid())
        exporting.wait();
    if (refining.valid())
        refining.wait();
    mesh.reset();
    splats.reset();
    library.reset();
    visible = false;
    if (meshProgram)
        glDeleteProgram(meshProgram);
    meshProgram = 0;
}
} // namespace FormPreview
