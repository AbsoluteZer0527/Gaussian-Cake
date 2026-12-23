#include "Project.h"
#include "AtomicFile.h"
#include "PlyMeshLoader.h"
#include <nlohmann/json.hpp>
#include <cmath>
#include <algorithm>
#include <cctype>
#include <set>
#include <stdexcept>

using Json = nlohmann::json;
namespace fs = std::filesystem;
namespace {
Json Vec(glm::vec3 v) { return {v.x,v.y,v.z}; }
glm::vec3 Vec(const Json& v) {
    if (!v.is_array() || v.size()!=3) throw std::runtime_error("Expected three coordinates");
    return {v.at(0).get<float>(),v.at(1).get<float>(),v.at(2).get<float>()};
}
Json Curve(const MorphCurve& c) { return {c.p1.x,c.p1.y,c.p2.x,c.p2.y}; }
MorphCurve Curve(const Json& c) {
    if (!c.is_array() || c.size()!=4) throw std::runtime_error("Expected four curve coordinates");
    return {c.at(0).get<float>(),c.at(1).get<float>(),c.at(2).get<float>(),c.at(3).get<float>()};
}
bool Finite(glm::vec3 v) { return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z); }
bool Range(float v, float lo, float hi) { return std::isfinite(v)&&v>=lo&&v<=hi; }
bool ValidCurve(const MorphCurve& c) {
    return Range(c.p1.x,0,1)&&Range(c.p2.x,0,1)&&Range(c.p1.y,-10,10)&&Range(c.p2.y,-10,10);
}
}

bool ValidateProject(const MorphProject& p, std::string& error, bool files) {
    try {
        auto require = [](bool ok, const char* message) { if (!ok) throw std::runtime_error(message); };
        require(p.keys.size()>=2 && p.keys.size()<=128 && p.segments.size()+1==p.keys.size(), "A project needs 2–128 keys and one step between each pair");
        require(p.assets.size()<=128, "Too many project assets");
        std::set<std::string> ids;
        for (const auto& a : p.assets) {
            require(!a.id.empty()&&!a.path.empty()&&ids.insert(a.id).second,"Asset IDs must be unique and paths nonempty");
            if (files && !fs::is_regular_file(fs::u8path(a.path))) throw std::runtime_error("Missing asset: "+a.path);
            if (files && p.mode == MorphProject::Mode::Hybrid &&
                std::find(p.keys.begin(), p.keys.end(), a.id) != p.keys.end()) {
                auto ext = fs::u8path(a.path).extension().u8string();
                std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) { return char(std::tolower(c)); });
                require(ext != ".ply" || PlyMeshLoader::IsMesh(a.path),
                        "Hybrid requires triangle meshes. Use Splats for face-free PLY captures.");
            }
        }
        for (const auto& k : p.keys) require(ids.count(k)!=0,"Timeline references an unknown asset ID");
        require(p.selected>=0&&p.selected<int(p.segments.size()),"Invalid selected step");
        require(Finite(p.origin)&&Range(p.exportScale,0.0001f,10000),"Invalid origin or export scale");
        const auto& b=p.bake;
        require(p.mode==MorphProject::Mode::Topology || p.mode==MorphProject::Mode::Splats ||
                p.mode==MorphProject::Mode::Hybrid,"Unknown project mode");
        const auto& spl=p.splats;
        require(p.splatShDegree>=0&&p.splatShDegree<=3,"Invalid splat color detail");
        require(spl.splatCount>=1&&spl.splatCount<=500000&&spl.sampleCount>=4&&spl.sampleCount<=1000000&&spl.mixtureK>=1&&spl.mixtureK<=128&&spl.mixtureK<=spl.sampleCount,"Invalid splat counts");
        require(Range(b.spectralWeight,0,10)&&Range(spl.curvatureSampling,0,10),"Invalid geometry preparation settings");
        require(Range(spl.sizeMul,0.01f,10)&&Range(spl.colorMatch,0,10)&&Range(spl.sinkhornEps,0.00001f,10)&&Range(spl.posteriorTemp,0.001f,100)&&Range(spl.ply.cropRadius,0.1f,100)&&int(spl.ply.up)>=0&&int(spl.ply.up)<=3,"Invalid splat settings");
        require(int(b.method)>=0&&int(b.method)<=3 && b.sdfResolution>=8&&b.sdfResolution<=256 && b.sampleCount>=4&&b.sampleCount<=1000000,
                "Invalid bake method, resolution, or sample count");
        require(Range(b.fitStiffness,0.01f,100)&&b.mixtureK>=1&&b.mixtureK<=128&&Range(b.sinkhornEps,0.00001f,10)&&Range(b.posteriorTemp,0.001f,100)&&Finite(b.fallbackColor),"Invalid fitting settings");
        require(p.sampling.fps>=1&&p.sampling.fps<=120&&Range(p.sampling.positionTolerance,0,1)&&Range(p.sampling.normalTolerance,0,2)&&Range(p.sampling.maxSettleSeconds,0,30),"Invalid export settings");
        for (const auto& segment : p.segments) {
            const auto& s=segment.spec; const auto& style=s.style;
            require(s.preset>=-1&&s.preset<int(BuiltinStyles().size())&&s.basePreset>=0&&s.basePreset<int(BuiltinStyles().size()),"Invalid style preset");
            require(Range(s.duration,0.01f,3600),"Step duration must be between 0.01 and 3600 seconds");
            require(s.hybrid.Valid(),"Hybrid needs a valid flight, 0 <= detach < reattach <= 1 and surface motion, fog strength and scatter in [0, 1]");
            require(int(style.origin)>=0&&int(style.origin)<=3&&ValidCurve(style.early)&&ValidCurve(style.late),"Invalid origin mode or easing curve");
            require(Range(style.volume,0,1)&&Range(style.flow,-10,10)&&Finite(style.flowDirection)&&glm::length(style.flowDirection)<=10,"Invalid geometry style");
            require(Range(style.wave,0,0.95f)&&Range(style.jiggle,0,1)&&Range(style.sag,0,10)&&Range(style.cohesion,0,1)&&Range(style.midGrow,0,10),"Invalid motion style");
            require(style.flowPins.size()<=4096,"Too many flow constraints");
            for(auto pin:style.flowPins)require(Finite(pin.first)&&Finite(pin.second)&&glm::length(pin.second)<=10,"Invalid flow constraint");
            for (const auto& pin:s.pins) require(Finite(pin.onA)&&Finite(pin.onB),"Invalid pin coordinates");
            require(segment.paint.points.size()==segment.paint.values.size(),"Timing paint counts do not match");
            for (size_t i=0;i<segment.paint.points.size();++i)
                require(Finite(segment.paint.points[i])&&Range(segment.paint.values[i],-1,1),"Invalid timing paint");
        }
        error.clear(); return true;
    } catch (const std::exception& e) { error=e.what(); return false; }
}

bool SaveProject(const std::string& path, const MorphProject& p, std::string& error) {
    if (!ValidateProject(p,error)) return false;
    try {
        Json j={{"format","GaussianCakeProject"},{"version",2},{"normalization","independent-aabb"}};
        j["mode"]=p.mode==MorphProject::Mode::Hybrid?"hybrid":p.mode==MorphProject::Mode::Splats?"splats":"topology";
        const auto& spl=p.splats;
        j["splats"]={{"count",spl.splatCount},{"samples",spl.sampleCount},{"mixture_k",spl.mixtureK},
            {"size",spl.sizeMul},{"sinkhorn_epsilon",spl.sinkhornEps},{"posterior_temperature",spl.posteriorTemp},
            {"curvature_sampling",spl.curvatureSampling},{"color_match",spl.colorMatch},{"crop_radius",spl.ply.cropRadius},{"up",int(spl.ply.up)},
            {"area_preserve",p.splatAreaPreserve},{"export_dc_only",p.splatDcOnly},{"sh_degree",p.splatShDegree}};
        auto dir=fs::absolute(fs::u8path(path)).parent_path();
        j["assets"]=Json::array();
        for (const auto& a:p.assets) {
            std::error_code ec;
            auto relative=fs::relative(fs::absolute(fs::u8path(a.path)),dir,ec);
            j["assets"].push_back({{"id",a.id},{"path",(!ec&&!relative.empty()?relative:fs::absolute(fs::u8path(a.path))).generic_u8string()}});
        }
        const auto& b=p.bake;
        j["bake"]={{"method",int(b.method)},{"sdf_resolution",b.sdfResolution},{"samples",b.sampleCount},{"seed",b.seed},
            {"fit_stiffness",b.fitStiffness},{"spectral_weight",b.spectralWeight},{"cotan",b.fitCotan},{"mixture_k",b.mixtureK},{"sinkhorn_epsilon",b.sinkhornEps},
            {"posterior_temperature",b.posteriorTemp},{"fallback_color",Vec(b.fallbackColor)},{"sphere_match",b.sphereMatch},
            {"ground_base",b.groundBase},{"match_order",b.matchOrder}};
        j["export"]={{"fps",p.sampling.fps},{"rigid",p.sampling.rigid},{"position_tolerance",p.sampling.positionTolerance},
            {"normal_tolerance",p.sampling.normalTolerance},{"settle_seconds",p.sampling.maxSettleSeconds},{"scale",p.exportScale}};
        j["keys"]=p.keys; j["selected"]=p.selected; j["loop"]=p.loop;
        j["origin"]={{"enabled",p.hasOrigin},{"position",Vec(p.origin)}};
        j["segments"]=Json::array();
        for (const auto& segment:p.segments) {
            const auto& s=segment.spec; const auto& style=s.style;
            Json step={{"duration",s.duration},{"preset",s.preset},{"base_preset",s.basePreset},{"easing_linked",s.easingLinked},
                {"style",{{"name",style.name},{"origin",int(style.origin)},{"wave",style.wave},{"early",Curve(style.early)},
                    {"late",Curve(style.late)},{"sag",style.sag},{"jiggle",style.jiggle},{"cohesion",style.cohesion},{"surface_aware",style.surfaceAware},{"volume",style.volume},{"flow",style.flow},{"flow_direction",Vec(style.flowDirection)},{"mid_grow",style.midGrow}}}};
            if (p.mode == MorphProject::Mode::Hybrid)
                step["hybrid"] = {{"detach", s.hybrid.detach}, {"reattach", s.hybrid.reattach},
                                  {"surface_motion", s.hybrid.surfaceMotion}, {"scatter", s.hybrid.scatter},
                                  {"flight", HybridFlightName(s.hybrid.flight)}, {"fog_strength", s.hybrid.fogStrength}};
            step["flow_pins"]=Json::array();for(auto pin:style.flowPins)step["flow_pins"].push_back({Vec(pin.first),Vec(pin.second)});
            step["pins"]=Json::array(); for (const auto& pin:s.pins) step["pins"].push_back({{"a",Vec(pin.onA)},{"b",Vec(pin.onB)}});
            step["paint"]=Json::array();
            for (size_t i=0;i<segment.paint.points.size();++i) step["paint"].push_back({Vec(segment.paint.points[i]),segment.paint.values[i]});
            j["segments"].push_back(std::move(step));
        }
        WriteFileAtomic(fs::u8path(path),[&](std::ostream& out){out<<j.dump(2)<<'\n';});
        error.clear(); return true;
    } catch (const std::exception& e) { error=e.what(); return false; }
}

bool LoadProject(const std::string& path, MorphProject& project, std::string& error) {
    try {
        if (fs::file_size(fs::u8path(path))>64u*1024u*1024u) throw std::runtime_error("Project exceeds 64 MiB");
        std::ifstream in(fs::u8path(path)); Json j=Json::parse(in);
        if (j.at("format")!="GaussianCakeProject"||(j.at("version")!=1&&j.at("version")!=2)) throw std::runtime_error("Unsupported project format/version");
        if (j.value("normalization", "independent-aabb") != "independent-aabb")
            throw std::runtime_error("Unsupported mesh normalization mode");
        MorphProject p;
        if (j.at("version")==2) {
            auto mode=j.at("mode").get<std::string>();
            if (mode!="splats"&&mode!="topology"&&mode!="hybrid") throw std::runtime_error("Unknown project mode");
            p.mode=mode=="hybrid"?MorphProject::Mode::Hybrid:mode=="splats"?MorphProject::Mode::Splats:MorphProject::Mode::Topology;
            const auto& v=j.at("splats"); auto& s=p.splats;
            s.splatCount=v.at("count"); s.sampleCount=v.at("samples"); s.mixtureK=v.at("mixture_k");
            s.sizeMul=v.at("size"); s.sinkhornEps=v.at("sinkhorn_epsilon"); s.posteriorTemp=v.at("posterior_temperature");
            s.curvatureSampling=v.value("curvature_sampling",0.f);s.colorMatch=v.at("color_match"); s.ply.cropRadius=v.at("crop_radius"); s.ply.up=PlyLoadOptions::Up(v.at("up").get<int>());
            p.splatAreaPreserve=v.at("area_preserve"); p.splatDcOnly=v.at("export_dc_only");
            p.splatShDegree=v.value("sh_degree",3);
        }
        auto dir=fs::absolute(fs::u8path(path)).parent_path();
        for (const auto& a:j.at("assets")) p.assets.push_back({a.at("id").get<std::string>(),(dir/fs::u8path(a.at("path").get<std::string>())).lexically_normal().u8string()});
        p.keys=j.at("keys").get<std::vector<std::string>>(); p.selected=j.at("selected"); p.loop=j.at("loop");
        p.hasOrigin=j.at("origin").at("enabled"); p.origin=Vec(j.at("origin").at("position"));
        auto& b=p.bake; const auto& q=j.at("bake");
        b.method=MorphMethod(q.at("method").get<int>()); b.sdfResolution=q.at("sdf_resolution"); b.sampleCount=q.at("samples"); b.seed=q.at("seed");
        b.fitStiffness=q.at("fit_stiffness"); b.fitCotan=q.at("cotan");b.spectralWeight=q.value("spectral_weight",0.f); b.mixtureK=q.at("mixture_k");
        b.sinkhornEps=q.at("sinkhorn_epsilon"); b.posteriorTemp=q.at("posterior_temperature"); b.fallbackColor=Vec(q.at("fallback_color")); b.sphereMatch=q.at("sphere_match");
        b.groundBase=q.value("ground_base",false); b.matchOrder=q.value("match_order",b.matchOrder);
        const auto& x=j.at("export"); p.sampling.fps=x.at("fps"); p.sampling.rigid=x.at("rigid");
        p.sampling.positionTolerance=x.at("position_tolerance"); p.sampling.normalTolerance=x.at("normal_tolerance");
        p.sampling.maxSettleSeconds=x.at("settle_seconds"); p.exportScale=x.at("scale");
        for (const auto& step:j.at("segments")) {
            ProjectSegment segment; auto& s=segment.spec;
            if (step.contains("hybrid")) {
                const auto& h = step.at("hybrid");
                s.hybrid.detach = h.at("detach");
                s.hybrid.reattach = h.at("reattach");
                s.hybrid.surfaceMotion = h.value("surface_motion", s.hybrid.surfaceMotion);
                s.hybrid.scatter = h.value("scatter", s.hybrid.scatter);
                // Earlier Hybrid clips always applied Clump and Puff, even at zero scatter.
                s.hybrid.flight = ParseHybridFlight(h.value("flight", "scatter"));
                s.hybrid.fogStrength = h.value("fog_strength", s.hybrid.fogStrength);
            }
            s.duration=step.at("duration"); s.preset=step.at("preset"); s.basePreset=step.at("base_preset"); s.easingLinked=step.at("easing_linked");
            const auto& v=step.at("style"); auto& style=s.style;
            int preset=FindStyle(v.at("name").get<std::string>());
            if (preset>=0) style=BuiltinStyles()[preset];
            style.name=v.at("name"); style.origin=OriginMode(v.at("origin").get<int>()); style.wave=v.at("wave");
            style.early=Curve(v.at("early")); style.late=Curve(v.at("late")); style.sag=v.at("sag"); style.jiggle=v.at("jiggle");
            style.surfaceAware=v.value("surface_aware",false);style.volume=v.value("volume",0.f);style.flow=v.value("flow",0.f);
            style.flowDirection=v.contains("flow_direction")?Vec(v.at("flow_direction")):glm::vec3(1,0,0);
            style.cohesion=v.at("cohesion"); style.midGrow=v.at("mid_grow");
            if(step.contains("flow_pins"))for(const auto& pin:step.at("flow_pins"))style.flowPins.push_back({Vec(pin.at(0)),Vec(pin.at(1))});
            for (const auto& pin:step.at("pins")) s.pins.push_back({Vec(pin.at("a")),Vec(pin.at("b"))});
            for (const auto& paint:step.at("paint")) { segment.paint.points.push_back(Vec(paint.at(0))); segment.paint.values.push_back(paint.at(1).get<float>()); }
            p.segments.push_back(std::move(segment));
        }
        if (!ValidateProject(p,error)) return false;
        project=std::move(p); error.clear(); return true;
    } catch (const std::exception& e) { error=e.what(); return false; }
}

TrueMorphSettings ProjectBakeSettings(const MorphProject& p, size_t segment) {
    if (segment>=p.segments.size()) throw std::out_of_range("Step index out of range");
    auto find=[&](const std::string& id) { for (const auto& a:p.assets) if (a.id==id) return a.path; throw std::runtime_error("Unknown asset ID"); };
    auto b=p.bake; b.pathA=find(p.keys.at(segment)); b.pathB=find(p.keys.at(segment+1)); b.pins=p.segments.at(segment).spec.pins;
    if (b.groundBase) b.groundReference=find(p.keys.front());
    return b;
}

MorphDirector ProjectDirector(const MorphProject& p, size_t segment) {
    MorphDirector director; director.hasOrigin=p.hasOrigin; director.origin=p.origin;
    director.RestorePaint(0,p.segments.at(segment).paint);
    return director;
}

SplatBakeSettings ProjectSplatSettings(const MorphProject& p, size_t segment) {
    auto assets=ProjectBakeSettings(p,segment);
    auto s=p.splats; s.pathA=assets.pathA; s.pathB=assets.pathB;
    s.hybrid = p.mode == MorphProject::Mode::Hybrid;
    s.rigid = p.sampling.rigid;
    return s;
}
