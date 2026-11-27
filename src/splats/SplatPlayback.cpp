#include "SplatPlayback.h"
#include <stdexcept>
#include <cmath>

Splat EvaluateSplat(const Splat& a, const Splat& b, const glm::vec3* smooth,
                    float stretch, const SplatClock& clock) {
    Splat s;
    s.mean = smooth ? a.mean + clock.e * *smooth + clock.g * (b.mean-a.mean-*smooth)
                    : glm::mix(a.mean,b.mean,clock.e);
    s.rot = glm::normalize(glm::slerp(a.rot,b.rot,clock.e));
    s.scale = clock.grow * glm::exp(glm::mix(glm::log(a.scale),glm::log(b.scale),clock.e));
    float k = std::pow(stretch,clock.stretchExp);
    s.scale.x *= k; s.scale.y *= k;
    s.color = glm::mix(a.color,b.color,clock.e);
    s.opacity = glm::mix(a.opacity,b.opacity,clock.e);
    return s;
}

void EvaluateSplatMorph(const SplatBakeResult& b, const MorphStyle& style,
                        const std::vector<float>& delays, bool areaPreserve,
                        float progress, std::vector<Splat>& output) {
    size_t n=b.start.size();
    if (!b.ok || !n || b.end.size()!=n || (!delays.empty() && delays.size()!=n) ||
        (!b.smoothDisp.empty() && b.smoothDisp.size()!=n) || (!b.stretch.empty() && b.stretch.size()!=n))
        throw std::invalid_argument("Invalid splat bake or delay count");
    output.resize(n);
    for (size_t i=0;i<n;++i) {
        auto clock=SplatClockAt(progress,delays.empty()?0:style.wave,delays.empty()?0:delays[i],
                               1+4*style.cohesion,style.midGrow,&style.early,&style.late);
        output[i]=EvaluateSplat(b.start[i],b.end[i],b.smoothDisp.empty()?nullptr:&b.smoothDisp[i],
                               areaPreserve&&!b.stretch.empty()?b.stretch[i]:1,clock);
    }
}
