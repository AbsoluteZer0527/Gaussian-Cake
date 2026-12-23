#pragma once
#include "Splat.h"
#include <string>
#include <vector>

// Prepared form libraries use a single object-local coordinate system and stable
// identities. All colors in this API are LINEAR RGB (unlike display Splat colors).
struct SplatFormLibrary {
    std::vector<std::string> names;
    std::vector<std::vector<Splat>> forms;
    float duration = 1.5f;
};
struct TopologyForm {
    std::vector<glm::vec3> positions, normals, colors;
};
struct TopologyFormLibrary {
    std::vector<std::string> names;
    std::vector<TopologyForm> forms;
    std::vector<unsigned> indices;
    float duration = 1.5f;
};
// Graph metadata references the same endpoints; an edge never duplicates geometry.
struct FormTransition {
    std::string from, to;
    float duration = 1.5f;
};
struct FormStateMachine {
    bool enabled = false, allowAny = true;
    std::string initial;
    std::vector<glm::vec2> positions; // optional layout, in form-name order
    std::vector<FormTransition> transitions; // directed duration overrides
};
struct FormLibraryBundle {
    SplatFormLibrary splats;
    TopologyFormLibrary topology;
    FormStateMachine stateMachine;
};

void ValidateFormStateMachine(const FormStateMachine& graph, const std::vector<std::string>& names);
// A negative result means this directed transition is not allowed.
float FormTransitionDuration(const FormStateMachine& graph, const std::string& from,
                             const std::string& to, float fallback);

// Invalid libraries fail before GPU allocation or writing an export.
void ValidateFormLibrary(const SplatFormLibrary& library);
void ValidateFormLibrary(const TopologyFormLibrary& library);
void ValidateFormLibrary(const FormLibraryBundle& library);
size_t FindForm(const std::vector<std::string>& names, const std::string& name);
float FormEase(float progress); // clamped smoothstep, common to tool and engines
Splat InterpolateFormSplat(const Splat& a, const Splat& b, float easedProgress);
void EvaluateFormSplats(const std::vector<Splat>& a, const std::vector<Splat>& b,
                        float easedProgress, std::vector<Splat>& output);
TopologyForm EvaluateFormTopology(const TopologyFormLibrary& library,
                                 const std::vector<float>& weights);

// The caller retains the immutable library while a player is bound. Retargeting
// snapshots the current pose, so an interruption never snaps to an old endpoint.
// Default profile preserves position. Opt-in preserveMomentum carries positional
// velocity across redirections with a cubic Hermite tangent; it can overshoot.
// Appearance and orientation retain the endpoint-v1 interpolation contract.
class SplatFormPlayer {
public:
    bool preserveMomentum = false;
    const std::vector<glm::vec3>& Velocity() const { return velocity; }
    void SetStartVelocity(const std::vector<glm::vec3>& value);
    void Bind(const SplatFormLibrary& library, size_t initial = 0);
    void MorphTo(size_t target, float duration = -1.0f);
    void Update(float seconds);
    void Seek(float progress);
    const std::vector<Splat>& Current() const { return current; }
    const std::vector<Splat>& Start() const { return start; }
    const std::vector<Splat>& End() const;
    float Progress() const { return progress; }
    float Duration() const { return duration; }
    size_t Target() const { return target; }
    bool Active() const { return progress < 1.0f; }
private:
    const SplatFormLibrary* library = nullptr;
    std::vector<Splat> start, current;
    std::vector<glm::vec3> startVelocity, velocity;
    size_t target = 0;
    float duration = 1.5f, progress = 1.0f;
};

class TopologyFormPlayer {
public:
    bool preserveMomentum = false;
    void Bind(const TopologyFormLibrary& library, size_t initial = 0);
    void MorphTo(size_t target, float duration = -1.0f);
    void Update(float seconds);
    void Seek(float progress);
    TopologyForm Current() const;
    const std::vector<float>& Weights() const { return weights; }
    const std::vector<float>& StartWeights() const { return startWeights; }
    float Progress() const { return progress; }
    float Duration() const { return duration; }
    size_t Target() const { return target; }
    bool Active() const { return progress < 1.0f; }
private:
    const TopologyFormLibrary* library = nullptr;
    std::vector<float> startWeights, weights, startVelocity, velocity;
    size_t target = 0;
    float duration = 1.5f, progress = 1.0f;
};
