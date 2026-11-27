#pragma once
#include "FormLibrary.h"
#include <cstddef>
#include <cstdint>

namespace FormTransportLimits {
constexpr size_t MaxSplats = 500000;
constexpr size_t MaxForms = 128;
constexpr int MaxPasses = 32;
constexpr int MaxNeighbors = 128;
constexpr float MaxColorWeight = 100.0f;
} // namespace FormTransportLimits

// Equal-mass, one-to-one transport with an explicit object-local cost:
// mean(||positionA-positionB||^2 + colorWeight^2 * ||linearRgbA-linearRgbB||^2).
// This is a bounded-memory approximation, not a globally optimal OT solver.
struct FormTransportSettings {
    float colorWeight = 0.35f;
    int passes = 8;
    int neighbors = 24;
};
struct FormTransportMetrics {
    double objective = 0;
    double rmsDistance = 0;
    double p95Distance = 0;
    double rmsColor = 0;
};
struct FormTransportMap {
    uint32_t from = 0, to = 1;
    // Source canonical ID -> destination canonical ID. Every destination appears once.
    std::vector<uint32_t> permutation;
    FormTransportMetrics before, after;
    double milliseconds = 0;
    uint64_t swaps = 0;
    int passes = 0;
    int neighbors = 24;
    float colorWeight = 0.35f;
    bool usedHierarchicalStart = false;
};

void ValidateFormTransportMap(const FormTransportMap& map, size_t expectedCount = 0,
                              size_t formCount = FormTransportLimits::MaxForms);
FormTransportMetrics MeasureFormTransport(const std::vector<Splat>& a, const std::vector<Splat>& b,
                                          const std::vector<uint32_t>& permutation,
                                          float colorWeight);
FormTransportMap PrepareFormTransport(const SplatFormLibrary& library, size_t from, size_t to,
                                      const FormTransportSettings& settings = {});
FormTransportMap InvertFormTransport(const FormTransportMap& map);
std::vector<Splat> ApplyFormTransport(const std::vector<Splat>& destination,
                                      const FormTransportMap& map);
