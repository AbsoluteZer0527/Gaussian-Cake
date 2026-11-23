#pragma once
#include <filesystem>
#include <fstream>
#include <functional>

// Writes beside the destination and atomically replaces it only after a successful close.
void WriteFileAtomic(const std::filesystem::path& path,
                     const std::function<void(std::ostream&)>& write);
