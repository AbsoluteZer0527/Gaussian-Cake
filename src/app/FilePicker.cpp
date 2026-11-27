#include "FilePicker.h"
#include <filesystem>
#include <memory>
#include <stdexcept>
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

std::optional<fs::path> NativePick(GLFWwindow* owner, bool save, bool glb, bool splats, bool forms,
                                  const fs::path& suggested) {
    ComScope com;
    IFileDialog* raw = nullptr;
    Check(CoCreateInstance(save ? CLSID_FileSaveDialog : CLSID_FileOpenDialog,
                           nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&raw)));
    std::unique_ptr<IFileDialog, ReleaseCom> dialog(raw);
    FILEOPENDIALOGOPTIONS options;
    Check(dialog->GetOptions(&options));
    Check(dialog->SetOptions(options | FOS_FORCEFILESYSTEM | FOS_PATHMUSTEXIST |
        FOS_NOCHANGEDIR | (save ? FOS_OVERWRITEPROMPT | FOS_STRICTFILETYPES : FOS_FILEMUSTEXIST)));
    const COMDLG_FILTERSPEC filter = forms
        ? COMDLG_FILTERSPEC{L"Gaussian Cake form project (*.gcformproject)", L"*.gcformproject"}
        : splats
        ? COMDLG_FILTERSPEC{L"Animated Gaussian splats (*.gcsplat)", L"*.gcsplat"}
        : glb
        ? COMDLG_FILTERSPEC{L"GLB animation (*.glb)", L"*.glb"}
        : COMDLG_FILTERSPEC{L"Gaussian Cake project (*.gcproject)", L"*.gcproject"};
    Check(dialog->SetFileTypes(1, &filter));
    Check(dialog->SetFileTypeIndex(1));
    Check(dialog->SetDefaultExtension(forms ? L"gcformproject" : splats ? L"gcsplat" : glb ? L"glb" : L"gcproject"));
    Check(dialog->SetTitle(forms ? L"Open form project" : splats ? L"Export splats" : glb ? L"Export GLB" : save ? L"Save project" : L"Load project"));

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
    const bool forms = action == FilePick::LoadForms;
    const bool save = action != FilePick::LoadProject && !forms;
    const bool glb = action == FilePick::ExportGlb;
    const bool splats = action == FilePick::ExportSplats;
    const char* extension = forms ? ".gcformproject" : splats ? ".gcsplat" : glb ? ".glb" : ".gcproject";
    const auto suggested = SuggestPath(currentPath, extension);
    fs::path selected;
#ifdef _WIN32
    auto result = NativePick(owner, save, glb, splats, forms, suggested);
    if (!result) return std::nullopt;
    selected = *result;
#else
    (void)owner;
    if (!pfd::settings::available())
        throw std::runtime_error("No file dialog available. Install zenity or kdialog.");
    const std::vector<std::string> filters = forms
        ? std::vector<std::string>{"Gaussian Cake form project", "*.gcformproject"}
        : splats
        ? std::vector<std::string>{"Animated Gaussian splats", "*.gcsplat"}
        : glb
        ? std::vector<std::string>{"GLB animation", "*.glb"}
        : std::vector<std::string>{"Gaussian Cake project", "*.gcproject"};
    if (save) {
#ifdef __APPLE__
        // AppleScript's default name is a filename, not a POSIX path. Its native
        // panel retains the last folder; do not put slashes in the name field.
        const auto initial = suggested.filename().u8string();
#else
        const auto initial = suggested.u8string();
#endif
        auto path = pfd::save_file(splats ? "Export splats" : glb ? "Export GLB" : "Save project", initial, filters).result();
        if (path.empty()) return std::nullopt;
        selected = fs::u8path(path);
    } else {
        auto paths = pfd::open_file("Load project", suggested.parent_path().u8string(), filters).result();
        if (paths.empty()) return std::nullopt;
        selected = fs::u8path(paths.front());
    }
#endif
    if (save && selected.extension() != extension) {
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
