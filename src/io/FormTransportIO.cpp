#include "FormTransportIO.h"
#include "FormLibraryIO.h"
#include "AtomicFile.h"
#include <nlohmann/json.hpp>
#include <filesystem>
#include <fstream>
#include <cstring>
#include <iomanip>
#include <set>
#include <sstream>
#include <stdexcept>

namespace fs = std::filesystem;
using Json = nlohmann::json;
namespace {
constexpr char kMagic[] = "GCMAP\0\0\0";
constexpr size_t kMagicBytes = 8;
constexpr uint32_t kVersion = 1;
constexpr uint32_t kHeaderBytes = 32;
constexpr uint32_t kFlags = 1;
constexpr uint64_t kIndexBytes = sizeof(uint32_t);
constexpr uint64_t kMaxManifestBytes = 1024 * 1024;

uint64_t MapByteSize(size_t count) {
    return kHeaderBytes + kIndexBytes * count;
}

void Require(bool ok, const char* message) {
    if (!ok)
        throw std::runtime_error(message);
}
void WriteU32(std::ostream& stream, uint32_t value) {
    for (int i = 0; i < 4; ++i)
        stream.put(char(value >> (8 * i)));
}
uint32_t ReadU32(const std::vector<unsigned char>& bytes, size_t offset) {
    return uint32_t(bytes.at(offset)) | (uint32_t(bytes.at(offset + 1)) << 8) |
           (uint32_t(bytes.at(offset + 2)) << 16) | (uint32_t(bytes.at(offset + 3)) << 24);
}
Json Metrics(const FormTransportMetrics& m) {
    return {{"objective", m.objective},
            {"rms_distance", m.rmsDistance},
            {"p95_distance", m.p95Distance},
            {"rms_color", m.rmsColor}};
}
Json Entry(const SplatFormLibrary& library, const FormTransportMap& map, const std::string& path) {
    return {{"from", library.names.at(map.from)},
            {"to", library.names.at(map.to)},
            {"path", path},
            {"metrics",
             {{"before", Metrics(map.before)},
              {"after", Metrics(map.after)},
              {"color_weight", map.colorWeight},
              {"passes", map.passes},
              {"neighbors", map.neighbors},
              {"swaps", map.swaps},
              {"milliseconds", map.milliseconds},
              {"hierarchical_start", map.usedHierarchicalStart}}}};
}
std::string Filename(const FormTransportMap& map) {
    uint64_t hash = 1469598103934665603ull;
    for (auto value : map.permutation)
        for (int k = 0; k < 4; ++k) {
            hash ^= (value >> (8 * k)) & 255u;
            hash *= 1099511628211ull;
        }
    std::ostringstream name;
    name << "transport_" << map.from << '_' << map.to << '_' << std::hex << std::setw(16)
         << std::setfill('0') << hash << ".gcmap";
    return name.str();
}
} // namespace
void SaveFormTransportMap(const std::string& path, const FormTransportMap& map) {
    ValidateFormTransportMap(map);
    WriteFileAtomic(fs::u8path(path), [&](std::ostream& out) {
        out.write(kMagic, kMagicBytes);
        WriteU32(out, kVersion);
        WriteU32(out, kHeaderBytes);
        WriteU32(out, uint32_t(map.permutation.size()));
        WriteU32(out, map.from);
        WriteU32(out, map.to);
        WriteU32(out, kFlags);
        for (auto id : map.permutation)
            WriteU32(out, id);
    });
}
FormTransportMap LoadFormTransportMap(const std::string& path, size_t expectedCount,
                                      size_t formCount) {
    auto file = fs::u8path(path);
    auto size = fs::file_size(file);
    Require(size >= MapByteSize(1) && size <= MapByteSize(FormTransportLimits::MaxSplats),
            "Invalid transport map file size");
    std::ifstream input(file, std::ios::binary);
    std::vector<unsigned char> bytes(size_t(size), 0);
    input.read(reinterpret_cast<char*>(bytes.data()), std::streamsize(bytes.size()));
    Require(bool(input), "Cannot read transport map");
    Require(std::memcmp(bytes.data(), kMagic, kMagicBytes) == 0 && ReadU32(bytes, 8) == kVersion &&
                ReadU32(bytes, 12) == kHeaderBytes && ReadU32(bytes, 28) == kFlags,
            "Unsupported transport map magic, version or flags");
    uint32_t count = ReadU32(bytes, 16);
    Require(count > 0 && count <= FormTransportLimits::MaxSplats &&
                bytes.size() == MapByteSize(count),
            "Invalid transport map dimensions");
    FormTransportMap map;
    map.from = ReadU32(bytes, 20);
    map.to = ReadU32(bytes, 24);
    map.permutation.resize(count);
    for (size_t i = 0; i < count; ++i)
        map.permutation[i] = ReadU32(bytes, kHeaderBytes + i * kIndexBytes);
    ValidateFormTransportMap(map, expectedCount, formCount);
    return map;
}
std::vector<FormTransportMap>
RefineExportedForms(const std::string& path,
                    const std::vector<std::pair<std::string, std::string>>& pairs,
                    const FormTransportSettings& settings) {
    auto manifestPath = fs::absolute(fs::u8path(path));
    Require(fs::file_size(manifestPath) <= kMaxManifestBytes, "Form manifest exceeds 1 MiB");
    std::ifstream input(manifestPath);
    Json manifest = Json::parse(input);
    input.close();
    Require(manifest.at("format") == "GaussianCakeFormLibrary" && manifest.at("version") == 1,
            "Unsupported form library manifest");
    Require(!pairs.empty() && pairs.size() <= 128, "Choose 1-128 transport pairs");
    auto directory = manifestPath.parent_path();
    auto library = LoadSplatFormLibrary(
        (directory / fs::u8path(manifest.at("splats").get<std::string>())).u8string());
    Require(manifest.at("names").get<std::vector<std::string>>() == library.names,
            "Manifest and splat names differ");
    std::set<std::pair<size_t, size_t>> requested;
    std::vector<FormTransportMap> maps;
    for (const auto& pair : pairs) {
        size_t a = FindForm(library.names, pair.first), b = FindForm(library.names, pair.second);
        Require(a != b, "Transport pair requires two distinct forms");
        auto key = std::minmax(a, b);
        if (!requested.insert(key).second)
            continue;
        auto map = PrepareFormTransport(library, a, b, settings);
        maps.push_back(map);
        maps.push_back(InvertFormTransport(map));
    }
    Json entries = manifest.value("transport_maps", Json::array());
    Require(entries.is_array(), "Invalid transport_maps metadata");
    for (const auto& map : maps) {
        auto filename = Filename(map);
        auto file = directory / filename;
        if (fs::exists(file)) {
            auto existing =
                LoadFormTransportMap(file.u8string(), map.permutation.size(), library.names.size());
            Require(existing.from == map.from && existing.to == map.to &&
                        existing.permutation == map.permutation,
                    "Transport map filename collision");
        } else
            SaveFormTransportMap(file.u8string(), map);
        Json filtered = Json::array();
        for (const auto& entry : entries)
            if (entry.value("from", "") != library.names[map.from] ||
                entry.value("to", "") != library.names[map.to])
                filtered.push_back(entry);
        filtered.push_back(Entry(library, map, filename));
        entries = std::move(filtered);
    }
    manifest["transport_maps"] = std::move(entries);
    manifest["transport_profile"] = {
        {"version", 1},
        {"algorithm", "hierarchical-assignment-kd-swap"},
        {"cost", "mean_squared_position + color_weight^2 * mean_squared_linear_rgb"},
        {"mass", "equal per splat"},
        {"optimality", "approximate; selected pair cost never exceeds shared-ID baseline"}};
    WriteFileAtomic(manifestPath, [&](std::ostream& out) { out << manifest.dump(2) << '\n'; });
    return maps;
}
