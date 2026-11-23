#include "AtomicFile.h"
#include <atomic>
#include <chrono>
#include <stdexcept>
#include <string>
#ifdef _WIN32
#include <windows.h>
#endif

void WriteFileAtomic(const std::filesystem::path& path, const std::function<void(std::ostream&)>& write) {
    static std::atomic<unsigned> serial{0};
    auto temp = path;
    temp += ".tmp-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "-" + std::to_string(serial++);
    try {
        std::ofstream out(temp, std::ios::binary);
        if (!out) throw std::runtime_error("Cannot write: " + path.string());
        out.exceptions(std::ios::failbit | std::ios::badbit);
        write(out);
        out.close();
#ifdef _WIN32
        if (!MoveFileExW(temp.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
            throw std::runtime_error("Cannot replace: " + path.string());
#else
        std::filesystem::rename(temp, path);
#endif
    } catch (...) {
        std::error_code ignored;
        std::filesystem::remove(temp, ignored);
        throw;
    }
}
