#pragma once
#include "SplatBake.h"
#include "SplatHeat.h"
#include "MorphDirector.h"

// Camera-independent attributes. The desktop adds view-dependent SH afterwards.
Splat EvaluateSplat(const Splat& a, const Splat& b, const glm::vec3* smooth,
                    float stretch, const SplatClock& clock);
void EvaluateSplatMorph(const SplatBakeResult& bake, const MorphStyle& style,
                        const std::vector<float>& delays, bool areaPreserve,
                        float progress, std::vector<Splat>& output);
