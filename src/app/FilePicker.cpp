#include "FilePicker.h"
#include <algorithm>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string_view>
#include <vector>

#ifdef _WIN32
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3native.h>
#include <shobjidl.h>
#else
#include <portable-file-dialogs/portable-file-dialogs.h>
#endif

namespace fs = std::filesystem;
namespace {
struct DialogSpec {
    bool save;
    const char* title;
    const char* description;
    const char* patterns;
    const char* extension;  // empty when opening multiple types
};

DialogSpec SpecFor(FilePick action) {
    switch (action) {
    case FilePick::LoadModel:
        return {false, "Open model", "3D models", "*.obj *.glb *.gltf *.ply", ""};
    case FilePick::LoadForms:
        return {false, "Open form project", "Gaussian Cake form project", "*.gcformproject", ".gcformproject"};
    case FilePick::ExportSplats:
        return {true, "Export splats", "Animated Gaussian splats", "*.gcsplat", ".gcsplat"};
    case FilePick::ExportGlb:
        return {true, "Export GLB", "GLB animation", "*.glb", ".glb"};
    case FilePick::LoadProject:
    case FilePick::SaveProject:
        const bool save = action == FilePick::SaveProject;
        return {save, save ? "Save project" : "Load project", "Gaussian Cake project", "*.gcproject", ".gcproject"};
    }
    throw std::invalid_argument("Unknown file dialog");
}

fs::path SuggestPath(const std::string& current, const char* extension) {
    auto path = fs::absolute(current.empty() ? fs::u8path(std::string("morph") + extension)
                                            : fs::u8path(current)).lexically_normal();
    auto folder = path.parent_path();
    // The default out/ folder may not exist yet. Start at its nearest existing parent.
    while (!folder.empty() && !fs::is_directory(folder)) {
        auto parent = folder.parent_path();
        if (parent == folder) break;
        folder = parent;
    }
    return folder / path.filename();
}

#ifdef _WIN32
void Check(HRESULT result) {
    if (FAILED(result))
        throw std::runtime_error("Could not open the file dialog (Windows error " +
                                 std::to_string(static_cast<unsigned long>(result)) + ")");
}

struct ComScope {
    ComScope() { Check(CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED | COINIT_DISABLE_OLE1DDE)); }
    ~ComScope() { CoUninitialize(); }
};
struct ReleaseCom {
    template<class T> void operator()(T* value) const { if (value) value->Release(); }
};
struct FreeComString {
    void operator()(wchar_t* value) const { CoTaskMemFree(value); }
};

std::optional<fs::path> NativePick(GLFWwindow* owner, const DialogSpec& spec,
                                  const fs::path& suggested) {
    ComScope com;
    const bool save = spec.save;
    IFileDialog* raw = nullptr;
    Check(CoCreateInstance(save ? CLSID_FileSaveDialog : CLSID_FileOpenDialog,
                           nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&raw)));
    std::unique_ptr<IFileDialog, ReleaseCom> dialog(raw);
    FILEOPENDIALOGOPTIONS options;
    Check(dialog->GetOptions(&options));
    Check(dialog->SetOptions(options | FOS_FORCEFILESYSTEM | FOS_PATHMUSTEXIST |
        FOS_NOCHANGEDIR | (save ? FOS_OVERWRITEPROMPT | FOS_STRICTFILETYPES : FOS_FILEMUSTEXIST)));
    // Dialog labels and wildcards are ASCII. The shell separates patterns with semicolons.
    auto wide = [](std::string_view s) { return std::wstring(s.begin(), s.end()); };
    auto patterns = wide(spec.patterns);
    std::replace(patterns.begin(), patterns.end(), L' ', L';');
    const auto description = wide(spec.description) + L" (" + patterns + L")";
    const COMDLG_FILTERSPEC filter{description.c_str(), patterns.c_str()};
    Check(dialog->SetFileTypes(1, &filter));
    Check(dialog->SetFileTypeIndex(1));
    if (*spec.extension) Check(dialog->SetDefaultExtension(wide(spec.extension + 1).c_str()));
    Check(dialog->SetTitle(wide(spec.title).c_str()));

    IShellItem* rawFolder = nullptr;
    Check(SHCreateItemFromParsingName(suggested.parent_path().c_str(), nullptr,
                                     IID_PPV_ARGS(&rawFolder)));
    std::unique_ptr<IShellItem, ReleaseCom> folder(rawFolder);
    Check(dialog->SetFolder(folder.get()));
    if (save || fs::is_regular_file(suggested))
        Check(dialog->SetFileName(suggested.filename().c_str()));

    const HRESULT result = dialog->Show(owner ? glfwGetWin32Window(owner) : nullptr);
    if (result == HRESULT_FROM_WIN32(ERROR_CANCELLED)) return std::nullopt;
    Check(result);
    IShellItem* rawFile = nullptr;
    Check(dialog->GetResult(&rawFile));
    std::unique_ptr<IShellItem, ReleaseCom> file(rawFile);
    PWSTR rawPath = nullptr;
    Check(file->GetDisplayName(SIGDN_FILESYSPATH, &rawPath));
    std::unique_ptr<wchar_t, FreeComString> path(rawPath);
    return fs::path(path.get());
}
#endif
}

std::optional<std::string> PickFile(GLFWwindow* owner, FilePick action,
                                    const std::string& currentPath) {
    const auto spec = SpecFor(action);
    const char* extension = spec.extension;
    const auto suggested = SuggestPath(currentPath, extension);
    fs::path selected;
#ifdef _WIN32
    auto result = NativePick(owner, spec, suggested);
    if (!result) return std::nullopt;
    selected = *result;
#else
    (void)owner;
    if (!pfd::settings::available())
        throw std::runtime_error("No file dialog available. Install zenity or kdialog.");
    const std::vector<std::string> filters = {spec.description, spec.patterns};
    if (spec.save) {
#ifdef __APPLE__
        // AppleScript's default name is a filename, not a POSIX path. Its native
        // panel retains the last folder; do not put slashes in the name field.
        const auto initial = suggested.filename().u8string();
#else
        const auto initial = suggested.u8string();
#endif
        auto path = pfd::save_file(spec.title, initial, filters).result();
        if (path.empty()) return std::nullopt;
        selected = fs::u8path(path);
    } else {
        auto paths = pfd::open_file(spec.title, suggested.parent_path().u8string(), filters).result();
        if (paths.empty()) return std::nullopt;
        selected = fs::u8path(paths.front());
    }
#endif
    if (spec.save && selected.extension() != extension) {
        auto normalized = selected;
        auto suffix = normalized.extension().u8string();
        for (auto& c : suffix) if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
        if (suffix == extension) normalized.replace_extension(extension);
        else normalized += extension;
        // A backend may omit the extension. Confirm the actual destination too,
        // so adding a suffix cannot silently overwrite a different existing file.
        if (fs::exists(normalized)) {
#ifdef _WIN32
            const std::wstring message = normalized.filename().wstring() + L" already exists. Replace it?";
            if (MessageBoxW(owner ? glfwGetWin32Window(owner) : nullptr, message.c_str(),
                            L"Replace file", MB_YESNO | MB_ICONQUESTION | MB_DEFBUTTON2) != IDYES)
                return std::nullopt;
#else
            if (pfd::message("Replace file", normalized.filename().u8string() + " already exists. Replace it?",
                             pfd::choice::yes_no, pfd::icon::question).result() != pfd::button::yes)
                return std::nullopt;
#endif
        }
        selected = std::move(normalized);
    }
    return fs::absolute(selected).lexically_normal().u8string();
}
