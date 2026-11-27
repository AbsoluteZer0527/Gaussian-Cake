#pragma once
#include "FormLibrary.h"
#include <cstdint>

struct FormLibraryExportReport {
    size_t forms=0, splats=0, vertices=0;
    uint64_t bytes=0;
    std::vector<std::string> warnings;
};

// Form project paths are resolved relative to the project, independent of cwd.
// A prepared topology file preserves author-supplied shared vertex identities.
// Splat clips must share the same complete first frame, including record order.
FormLibraryBundle LoadFormProject(const std::string& path);
// Preserve source paths and preparation settings; only update graph and duration.
void SaveFormProjectSettings(const std::string& path, const FormLibraryBundle& library);
SplatFormLibrary LoadSplatFormLibrary(const std::string& path);
void SaveSplatFormLibrary(const std::string& path,const SplatFormLibrary& library);
FormLibraryExportReport ExportFormLibrary(const FormLibraryBundle& library,const std::string& directory);
FormLibraryExportReport ExportFormProject(const std::string& project,const std::string& directory);
// Export an edited snapshot while protecting the originating project and its inputs.
FormLibraryExportReport ExportFormProject(const std::string& project,const std::string& directory,
                                         const FormLibraryBundle& library);
