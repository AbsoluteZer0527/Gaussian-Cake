#include "FormLibrary.h"
#include "MorphPlayback.h"
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace {
void Require(bool condition, const char* message) { if (!condition) throw std::runtime_error(message); }
bool Finite(glm::vec3 v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
bool Color(glm::vec3 v) { return Finite(v) && glm::all(glm::greaterThanEqual(v,glm::vec3(0))) && glm::all(glm::lessThanEqual(v,glm::vec3(1))); }
void Names(const std::vector<std::string>& names, size_t count, float duration) {
    Require(count >= 2 && count <= 128 && names.size() == count, "A library requires 2-128 named forms");
    std::set<std::string> unique;
    for (const auto& name:names) Require(!name.empty() && name.size()<=256 && unique.insert(name).second, "Form names must be nonempty and unique");
    Require(std::isfinite(duration) && duration>=.01f && duration<=3600, "Invalid default morph duration");
}
float Duration(float requested, float fallback) {
    float d=requested == -1 ? fallback : requested;
    Require(std::isfinite(d) && d>=.01f && d<=3600, "Morph duration must be between .01 and 3600 seconds");
    return d;
}
}

void ValidateFormLibrary(const SplatFormLibrary& l) {
    Names(l.names,l.forms.size(),l.duration);
    const auto count=l.forms.front().size();
    Require(count>0 && count<=500000 && uint64_t(count)*l.forms.size()*56<=512ull*1024*1024, "Invalid splat library size");
    for (const auto& form:l.forms) {
        Require(form.size()==count,"Splat forms must have the same identity count");
        for(const auto& s:form) {
            Require(Finite(s.mean) && Finite(s.scale) && glm::all(glm::greaterThan(s.scale,glm::vec3(0))),"Invalid splat position or scale");
            Require(Color(s.color) && std::isfinite(s.opacity) && s.opacity>=0 && s.opacity<=1,"Invalid splat color or opacity");
            Require(std::isfinite(glm::dot(s.rot,s.rot)) && std::abs(glm::dot(s.rot,s.rot)-1)<.001f,"Splat rotations must be unit quaternions");
            Require(SH::IsZero(s.sh),"Form libraries store DC color only; discard SH explicitly when preparing sources");
        }
    }
}

void ValidateFormLibrary(const TopologyFormLibrary& l) {
    Names(l.names,l.forms.size(),l.duration);
    size_t count=l.forms.front().positions.size();
    Require(count>0 && count<=1000000 && uint64_t(count)*l.forms.size()*36<=512ull*1024*1024,"Invalid topology library size");
    Require(!l.indices.empty() && l.indices.size()%3==0,"Topology library requires triangle indices");
    for(auto i:l.indices) Require(i<count,"Topology index out of range");
    for(const auto& f:l.forms) {
        Require(f.positions.size()==count && f.normals.size()==count && f.colors.size()==count,"Topology forms must share all vertex attributes");
        for(size_t i=0;i<count;++i) {
            Require(Finite(f.positions[i]) && Finite(f.normals[i]) && std::abs(glm::dot(f.normals[i],f.normals[i])-1)<.001f,"Invalid topology position or non-unit normal");
            Require(Color(f.colors[i]),"Topology colors must be linear RGB in [0,1]");
        }
    }
}
void ValidateFormLibrary(const FormLibraryBundle& l) {
    bool splats=!l.splats.forms.empty(), topology=!l.topology.forms.empty();
    Require(splats||topology,"Form project is empty");
    if(splats) ValidateFormLibrary(l.splats);
    if(topology) ValidateFormLibrary(l.topology);
    if(splats&&topology) Require(l.splats.names==l.topology.names && l.splats.duration==l.topology.duration,"Both renderers must use the same names, order and duration");
    ValidateFormStateMachine(l.stateMachine, splats ? l.splats.names : l.topology.names);
}
void ValidateFormStateMachine(const FormStateMachine& g, const std::vector<std::string>& names) {
    if (!g.enabled) return;
    const auto known = [&](const std::string& name) {
        return std::find(names.begin(), names.end(), name) != names.end();
    };
    Require(known(g.initial), "Unknown initial form in state machine");
    Require(g.positions.empty() || g.positions.size() == names.size(), "State layout must contain every form");
    for (auto p : g.positions)
        Require(std::isfinite(p.x) && std::isfinite(p.y) && std::abs(p.x) <= 100000 && std::abs(p.y) <= 100000,
                "Invalid state position");
    Require(g.transitions.size() <= names.size() * (names.size() - 1), "Too many transitions");
    std::set<std::pair<std::string, std::string>> pairs;
    for (const auto& edge : g.transitions) {
        Require(known(edge.from) && known(edge.to) && edge.from != edge.to, "Invalid transition endpoints");
        Require(pairs.insert({edge.from, edge.to}).second, "Duplicate directed transition");
        Duration(edge.duration, edge.duration);
    }
}
float FormTransitionDuration(const FormStateMachine& g, const std::string& from,
                             const std::string& to, float fallback) {
    if (!g.enabled) return fallback;
    for (const auto& edge : g.transitions)
        if (edge.from == from && edge.to == to) return edge.duration;
    return g.allowAny || from == to ? fallback : -1.0f;
}
size_t FindForm(const std::vector<std::string>& names,const std::string& name) {
    auto i=std::find(names.begin(),names.end(),name);
    if(i==names.end()) throw std::out_of_range("Unknown form: "+name);
    return size_t(i-names.begin());
}
float FormEase(float progress) {
    Require(std::isfinite(progress),"Invalid morph progress");
    float t=std::clamp(progress,0.f,1.f); return t*t*(3-2*t);
}
Splat InterpolateFormSplat(const Splat& a,const Splat& b,float t) {
    if(t<=0) return a;
    if(t>=1) return b;
    Splat s;
    s.mean=glm::mix(a.mean,b.mean,t);
    auto q=b.rot; if(glm::dot(a.rot,q)<0) q=-q;
    s.rot=glm::normalize(glm::slerp(a.rot,q,t));
    s.scale=glm::exp(glm::mix(glm::log(a.scale),glm::log(b.scale),t));
    s.color=glm::mix(a.color,b.color,t);
    s.opacity=glm::mix(a.opacity,b.opacity,t);
    return s;
}
void EvaluateFormSplats(const std::vector<Splat>& a,const std::vector<Splat>& b,float t,std::vector<Splat>& out) {
    Require(!a.empty() && a.size()==b.size() && std::isfinite(t),"Invalid splat endpoints or progress");
    t=std::clamp(t,0.f,1.f); out.resize(a.size());
    for(size_t i=0;i<a.size();++i) out[i]=InterpolateFormSplat(a[i],b[i],t);
}
TopologyForm EvaluateFormTopology(const TopologyFormLibrary& l,const std::vector<float>& weights) {
    Require(!l.forms.empty() && weights.size()==l.forms.size(),"Invalid form weights");
    float total=0; for(float w:weights) { Require(std::isfinite(w) && w>=0,"Invalid form weight"); total+=w; }
    Require(std::abs(total-1)<.001f,"Form weights must sum to one");
    TopologyForm out; size_t n=l.forms[0].positions.size();
    out.positions.resize(n,glm::vec3(0));out.normals.resize(n,glm::vec3(0));out.colors.resize(n,glm::vec3(0));
    for(size_t f=0;f<weights.size();++f) if(weights[f]>0) for(size_t i=0;i<n;++i) {
        out.positions[i]+=weights[f]*l.forms[f].positions[i];
        out.normals[i]+=weights[f]*l.forms[f].normals[i];
        out.colors[i]+=weights[f]*l.forms[f].colors[i];
    }
    for(auto& n:out.normals) n=glm::length(n)>.00001f?glm::normalize(n):glm::vec3(0,1,0);
    return out;
}
void SplatFormPlayer::Bind(const SplatFormLibrary& l,size_t initial) {
    ValidateFormLibrary(l); Require(initial<l.forms.size(),"Initial form out of range");
    library=&l;target=initial;duration=l.duration;progress=1;start=current=l.forms[initial];
    velocity.assign(start.size(),glm::vec3(0));startVelocity=velocity;
}
void SplatFormPlayer::MorphTo(size_t to,float seconds) {
    Require(library && to<library->forms.size(),"Target form out of range");
    float d=::Duration(seconds,library->duration);
    if(to==target) return;
    start=current;startVelocity=velocity;if(!preserveMomentum)std::fill(startVelocity.begin(),startVelocity.end(),glm::vec3(0));target=to;duration=d;progress=0;
}
void SplatFormPlayer::SetStartVelocity(const std::vector<glm::vec3>& value) {
    Require(value.size()==start.size(),"Invalid velocity count");
    for(auto v:value) for(int k=0;k<3;++k) Require(std::isfinite(v[k]),"Invalid velocity");
    startVelocity=value; Seek(progress);
}
const std::vector<Splat>& SplatFormPlayer::End() const {
    Require(library!=nullptr,"No form library bound"); return library->forms.at(target);
}
void SplatFormPlayer::Update(float seconds) {
    Require(std::isfinite(seconds) && seconds>=0,"Invalid morph delta time");
    if(Active()) Seek(progress+seconds/duration);
}
void SplatFormPlayer::Seek(float p) {
    Require(library && std::isfinite(p),"No form library or invalid progress");
    progress=std::clamp(p,0.f,1.f); EvaluateFormSplats(start,End(),FormEase(progress),current);
    float t=progress,h=t*(1-t)*(1-t),dh=(1-t)*(1-3*t),de=6*t*(1-t)/duration;
    for(size_t i=0;i<current.size();++i) {
        current[i].mean+=duration*h*startVelocity[i];
        velocity[i]=de*(End()[i].mean-start[i].mean)+dh*startVelocity[i];
    }
}
void TopologyFormPlayer::Bind(const TopologyFormLibrary& l,size_t initial) {
    ValidateFormLibrary(l); Require(initial<l.forms.size(),"Initial form out of range");
    library=&l;target=initial;duration=l.duration;progress=1;
    weights.assign(l.forms.size(),0);weights[initial]=1;startWeights=weights;velocity.assign(weights.size(),0);startVelocity=velocity;
}
void TopologyFormPlayer::MorphTo(size_t to,float seconds) {
    Require(library && to<library->forms.size(),"Target form out of range");
    float d=::Duration(seconds,library->duration);
    if(to==target) return;
    startWeights=weights;startVelocity=velocity;if(!preserveMomentum)std::fill(startVelocity.begin(),startVelocity.end(),0);target=to;duration=d;progress=0;
}
void TopologyFormPlayer::Update(float seconds) {
    Require(std::isfinite(seconds) && seconds>=0,"Invalid morph delta time");
    if(Active()) Seek(progress+seconds/duration);
}
void TopologyFormPlayer::Seek(float p) {
    Require(library && std::isfinite(p),"No form library or invalid progress");
    progress=std::clamp(p,0.f,1.f); float t=FormEase(progress);
    for(size_t i=0;i<weights.size();++i) {
        float end=i==target?1.f:0.f,h=progress*(1-progress)*(1-progress);
        weights[i]=(1-t)*startWeights[i]+t*end+duration*h*startVelocity[i];
        velocity[i]=6*progress*(1-progress)/duration*(end-startWeights[i])+(1-progress)*(1-3*progress)*startVelocity[i];
    }
}
TopologyForm TopologyFormPlayer::Current() const {
    Require(library!=nullptr,"No form library bound");
    if(progress>=1.f || (!preserveMomentum && std::all_of(weights.begin(),weights.end(),[](float w){return w>=0;}))) return EvaluateFormTopology(*library,weights);
    auto appearance=weights;float total=0;for(auto& w:appearance){w=std::max(w,0.f);total+=w;}for(auto& w:appearance)w/=total;
    auto result=EvaluateFormTopology(*library,appearance);
    std::fill(result.positions.begin(),result.positions.end(),glm::vec3(0));
    for(size_t f=0;f<weights.size();++f)for(size_t i=0;i<result.positions.size();++i)result.positions[i]+=weights[f]*library->forms[f].positions[i];
    result.normals=MorphNormals(result.positions,library->indices);return result;
}
