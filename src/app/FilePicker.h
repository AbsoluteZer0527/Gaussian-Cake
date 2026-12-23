#pragma once
#include <optional>
#include <string>

struct GLFWwindow;

enum class FilePick { SaveProject, LoadProject, ExportGlb, ExportSplats, LoadForms, LoadModel };

// Runs on the UI thread. Cancellation returns nullopt; failures throw.
// Paths are absolute UTF-8. Save dialogs confirm replacement and supply the suffix.
std::optional<std::string> PickFile(GLFWwindow* owner, FilePick action,
                                    const std::string& currentPath);
