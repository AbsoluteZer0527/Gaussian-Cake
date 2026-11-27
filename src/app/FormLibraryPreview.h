#pragma once
#include <glm/glm.hpp>
#include <string>

// Desktop adapter for the renderer-independent form library. GPU objects stay here.
namespace FormPreview {
void Open();
void Load(const std::string& project); // synchronous entry for scripted runs
bool Active();
bool Preparing();
void SetSplats(bool enabled);
void SetRefined(bool enabled);
void WaitForTransport(); // scripted capture only; interactive preparation stays asynchronous
void MorphTo(const std::string& name);
void Seek(float progress);
void Tick(float seconds);
void Draw(const glm::mat4& view, const glm::mat4& projection);
void GUI(bool canPrepare = true);
void Shutdown();
}
