#include "Project.h"
#include "GlbExporter.h"
#include "SplatExporter.h"
#include "FormLibraryIO.h"
#include "FormTransportIO.h"
#include <filesystem>
#include <iostream>
#include <map>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#ifdef _WIN32
#include <windows.h>
#endif

namespace fs=std::filesystem;
static void Help() {
    std::cout << "Gaussian Cake (no window or GPU required)\n"
        "  gc_cli new --a source.obj --b target.obj --output shot.gcproject [--mode topology|splats|hybrid] [--duration 3] [--style ripple] [--rigid 0|1]\n"
        "    Hybrid (meshes): [--detach 0.25] [--reattach 0.75] [--surface-motion 0.75] (all 0..1)\n"
        "    Flight: [--flight direct|fog|scatter] [--fog-strength 0.6] [--scatter 0.12] (strengths 0..1)\n"
        "    Splats: [--count 5000] [--samples 5000] [--mixtures 8] [--size 1] [--color-match 0] [--up 0..3] [--crop 1.5]\n"
        "    Shared topology: [--ground-base 0|1] [--match-order 0|1] (default 1: detect matching vertices, otherwise use OT)\n"
        "    Geometry: [--surface-aware 0|1] [--volume 0..1] [--flow -1..1] [--spectral 0..10] [--curvature 0..10]\n"
        "  gc_cli export shot.gcproject --output morph.glb|morph.gcsplat [--segment 0] [--fps 30] [--tolerance 0.001] [--scale 1] [--dc-only 0|1]\n"
        "  gc_cli inspect shot.gcproject\n"
        "  gc_cli forms library.gcformproject --output directory\n"
        "  gc_cli inspect-forms library.gcforms\n"
        "  gc_cli refine-forms directory/library.json --pairs cactus:island,island:reef [--color-weight 0.35] [--passes 8] [--neighbors 24]\n"
        "GLB uses one shared template and fixed start appearance. Exported bounce includes a settling tail.\n";
}
static int CliMain(int argc,char** argv) {
    try {
        if(argc<2||std::string(argv[1])=="--help") {Help(); return 0;}
        std::string command=argv[1],projectPath;
        std::map<std::string,std::string> opts;
        int first=2;
        if(command=="export"||command=="inspect"||command=="forms"||command=="inspect-forms"||command=="refine-forms") {
            if(argc<3) throw std::runtime_error("Project filename required");
            projectPath=argv[2]; first=3;
        }
        const std::vector<std::string> allowed=command=="new"?
            std::vector<std::string>{"--curvature","--spectral","--surface-aware","--volume","--flow","--a","--b","--output","--duration","--style","--rigid","--mode","--count","--samples","--mixtures","--size","--color-match","--up","--crop",
                                     "--ground-base","--match-order","--detach","--reattach","--surface-motion","--flight","--fog-strength","--scatter"}:
            command=="export"?std::vector<std::string>{"--output","--segment","--fps","--tolerance","--scale","--dc-only"}:
            command=="forms"?std::vector<std::string>{"--output"}:
            command=="refine-forms"?std::vector<std::string>{"--pairs","--color-weight","--passes","--neighbors"}:std::vector<std::string>{};
        for(int i=first;i<argc;i+=2) {
            std::string key=argv[i];
            if(i+1==argc||std::find(allowed.begin(),allowed.end(),key)==allowed.end()||opts.count(key))
                throw std::runtime_error("Unknown, duplicate, or incomplete option: "+key);
            opts[key]=argv[i+1];
        }
        auto need=[&](const std::string& key) {if(!opts.count(key)||opts[key].empty()) throw std::runtime_error("Required option: "+key); return opts[key];};
        auto number=[&](const std::string& key,float fallback) {if(!opts.count(key)) return fallback; size_t end=0;float value=std::stof(opts[key],&end); if(end!=opts[key].size()) throw std::runtime_error("Invalid number: "+key);return value;};
        auto integer=[&](const std::string& key,int fallback) {float v=number(key,float(fallback));if(!std::isfinite(v)||v!=std::floor(v)||v<0||v>1000000) throw std::runtime_error("Invalid integer: "+key);return int(v);};
        if(command=="refine-forms") {
            std::vector<std::pair<std::string,std::string>> pairs;
            auto text=need("--pairs");size_t begin=0;
            while(begin<=text.size()) {
                auto end=text.find(',',begin);auto pair=text.substr(begin,end==std::string::npos?end:end-begin);auto colon=pair.find(':');
                if(colon==std::string::npos||colon==0||colon+1==pair.size()||pair.find(':',colon+1)!=std::string::npos)
                    throw std::runtime_error("--pairs must be comma-separated source:destination names");
                pairs.emplace_back(pair.substr(0,colon),pair.substr(colon+1));
                if(end==std::string::npos)break;begin=end+1;
            }
            FormTransportSettings settings;settings.colorWeight=number("--color-weight",settings.colorWeight);
            settings.passes=integer("--passes",settings.passes);settings.neighbors=integer("--neighbors",settings.neighbors);
            auto maps=RefineExportedForms(projectPath,pairs,settings);
            for(const auto& map:maps)std::cout<<"Transport "<<map.from<<" -> "<<map.to<<": objective "<<map.before.objective<<" -> "<<map.after.objective
                <<", RMS travel "<<map.before.rmsDistance<<" -> "<<map.after.rmsDistance<<", p95 travel "<<map.before.p95Distance<<" -> "<<map.after.p95Distance
                <<", swaps "<<map.swaps<<", "<<map.milliseconds<<" ms, "<<(32+map.permutation.size()*4)<<" bytes\n";
            std::cout<<"Updated selected transport maps in "<<projectPath<<" (approximate one-to-one matching; endpoint records unchanged)\n";return 0;
        }
        if(command=="forms") {
            auto report=ExportFormProject(projectPath,need("--output"));
            std::cout<<"Exported form library: "<<report.forms<<" forms, "<<report.splats<<" splats/form, "<<report.vertices<<" vertices/form, "<<report.bytes<<" bytes\n";
            return 0;
        }
        if(command=="inspect-forms") {
            auto library=LoadSplatFormLibrary(projectPath);
            std::cout<<library.names.size()<<" forms, "<<library.forms.front().size()<<" splats/form, "<<library.duration<<" second default\n";
            for(const auto& name:library.names)std::cout<<name<<'\n';
            return 0;
        }
        MorphProject p; std::string error;
        if(command=="new") {
            auto mode=opts.count("--mode")?opts["--mode"]:"topology";
            if(mode!="topology"&&mode!="splats"&&mode!="hybrid")throw std::runtime_error("--mode must be topology, splats or hybrid");
            p.mode=mode=="hybrid"?MorphProject::Mode::Hybrid:mode=="splats"?MorphProject::Mode::Splats:MorphProject::Mode::Topology;
            p.splats.splatCount=integer("--count",5000);p.splats.sampleCount=integer("--samples",5000);p.splats.mixtureK=integer("--mixtures",8);
            p.splats.curvatureSampling=number("--curvature",0);p.bake.spectralWeight=number("--spectral",0);
            p.splats.sizeMul=number("--size",1);p.splats.colorMatch=number("--color-match",0);
            p.splats.ply.up=PlyLoadOptions::Up(integer("--up",1));p.splats.ply.cropRadius=number("--crop",1.5f);
            p.assets={{"a",fs::absolute(fs::u8path(need("--a"))).u8string()},{"b",fs::absolute(fs::u8path(need("--b"))).u8string()}};
            p.keys={"a","b"}; p.segments.resize(1);
            auto& s=p.segments[0].spec; s.duration=number("--duration",3);
            if (mode != "hybrid" && (opts.count("--detach") || opts.count("--reattach") ||
                                     opts.count("--surface-motion") || opts.count("--scatter") ||
                                     opts.count("--flight") || opts.count("--fog-strength")))
                throw std::runtime_error("Attachment and flight controls require --mode hybrid");
            auto& h = s.hybrid;
            h.detach = number("--detach", h.detach);
            h.reattach = number("--reattach", h.reattach);
            h.surfaceMotion = number("--surface-motion", h.surfaceMotion);
            h.scatter = number("--scatter", h.scatter);
            h.fogStrength = number("--fog-strength", h.fogStrength);
            if (opts.count("--flight")) h.flight = ParseHybridFlight(need("--flight"));
            else if (opts.count("--fog-strength")) h.flight = HybridFlight::Fog;
            else if (opts.count("--scatter")) h.flight = HybridFlight::Scatter;
            std::string style=opts.count("--style")?opts["--style"]:"classic";
            int preset=FindStyle(style); if(preset<0) throw std::runtime_error("Unknown style: "+style);
            s.style=BuiltinStyles()[preset];s.style.volume=number("--volume",0);s.style.flow=number("--flow",0);
            int surface=integer("--surface-aware",0);if(surface>1)throw std::runtime_error("--surface-aware must be 0 or 1");s.style.surfaceAware=surface!=0;s.preset=s.basePreset=preset;s.easingLinked=s.style.early==s.style.late;
            int rigid=integer("--rigid",1);if(rigid>1)throw std::runtime_error("--rigid must be 0 or 1");p.sampling.rigid=rigid!=0;
            int ground = integer("--ground-base",0), order = integer("--match-order",p.bake.matchOrder);
            if (ground > 1 || order > 1) throw std::runtime_error("--ground-base and --match-order must be 0 or 1");
            if (mode != "topology" && (ground || (opts.count("--match-order") && order)))
                throw std::runtime_error("Grounding and mesh order require --mode topology");
            p.bake.groundBase = ground != 0;
            p.bake.matchOrder = order != 0;
            if(mode!="topology" && (s.style.surfaceAware || s.style.volume!=0 || s.style.flow!=0 || p.bake.spectralWeight!=0))
                throw std::runtime_error("Surface-aware timing, volume, tangent flow and spectral matching currently require --mode topology");
            if(mode=="topology" && p.splats.curvatureSampling!=0)throw std::runtime_error("Curvature sampling requires --mode splats or hybrid");
            auto output=fs::u8path(need("--output"));
            if(output.extension()!=".gcproject") throw std::runtime_error("Project filename must end in .gcproject");
            if(!output.parent_path().empty())fs::create_directories(output.parent_path());
            if(!SaveProject(output.u8string(),p,error))throw std::runtime_error(error);
            std::cout<<"Saved "<<output.u8string()<<'\n'; return 0;
        }
        if(command!="export"&&command!="inspect")throw std::runtime_error("Unknown command: "+command);
        if(!LoadProject(projectPath,p,error))throw std::runtime_error(error);
        if (command=="inspect") {
            std::cout << (p.mode==MorphProject::Mode::Hybrid?"Hybrid: ":p.mode==MorphProject::Mode::Splats?"Splats: ":"Topology: ")
                      << p.keys.size() << " keys, " << p.segments.size() << " steps\n";
            if (p.mode==MorphProject::Mode::Topology &&
                (p.bake.method==MorphMethod::Auto || p.bake.method==MorphMethod::SharedTopology))
                std::cout << "Shared vertex matching: " << (p.bake.matchOrder ? "automatic (OT fallback)" : "OT fit") << '\n';
            for (size_t i=0; i<p.segments.size(); ++i) {
                const auto& s = p.segments[i].spec;
                std::cout << i << ": " << s.style.name << ", " << s.duration << " seconds";
                if (p.mode==MorphProject::Mode::Hybrid) {
                    std::cout << ", detach " << s.hybrid.detach << ", reattach " << s.hybrid.reattach
                              << ", surface motion " << s.hybrid.surfaceMotion << ", flight " << HybridFlightName(s.hybrid.flight);
                    if (s.hybrid.flight == HybridFlight::Fog) std::cout << ", fog strength " << s.hybrid.fogStrength;
                    if (s.hybrid.flight == HybridFlight::Scatter) std::cout << ", scatter " << s.hybrid.scatter;
                }
                std::cout << '\n';
            }
            return 0;
        }
        p.sampling.fps=integer("--fps",p.sampling.fps);p.sampling.positionTolerance=number("--tolerance",p.sampling.positionTolerance);p.exportScale=number("--scale",p.exportScale);
        auto output=fs::u8path(need("--output"));
        const auto ext=p.mode==MorphProject::Mode::Topology?".glb":".gcsplat";
        if(output.extension()!=ext)throw std::runtime_error(std::string("Export filename must end in ")+ext);
        if(!output.parent_path().empty())fs::create_directories(output.parent_path());
        if(p.mode!=MorphProject::Mode::Topology) {
            int dc=integer("--dc-only",p.splatDcOnly?1:0);if(dc>1)throw std::runtime_error("--dc-only must be 0 or 1");p.splatDcOnly=dc!=0;
            auto r=ExportProjectSplats(p,integer("--segment",p.selected),output.u8string());
            std::cout<<"Exported "<<output.u8string()<<": "<<r.splats<<" splats, "<<r.frames<<" frames, "<<r.duration<<" seconds, "<<r.bytes<<" bytes\n";
            for(const auto& warning:r.warnings)std::cout<<"Note: "<<warning<<'\n';
            return 0;
        }
        auto r=ExportProjectGLB(p,integer("--segment",p.selected),output.u8string());
        std::cout<<"Exported "<<output.u8string()<<": "<<r.vertices<<" vertices, "<<r.targets<<" targets, "<<r.duration<<" seconds, "<<r.bytes<<" bytes\n";
        for(const auto& warning:r.warnings)std::cout<<"Note: "<<warning<<'\n';
        return 0;
    }catch(const std::exception& e){std::cerr<<"Error: "<<e.what()<<'\n';return 1;}
}

#ifdef _WIN32
// Windows' narrow argv uses the active code page. Convert the original UTF-16
// arguments once; the authoring core consistently interprets paths as UTF-8.
int wmain(int argc,wchar_t** argv) {
    std::vector<std::string> utf8;
    utf8.reserve(argc);
    for(int i=0;i<argc;++i) {
        const int size=WideCharToMultiByte(CP_UTF8,WC_ERR_INVALID_CHARS,argv[i],-1,nullptr,0,nullptr,nullptr);
        if(size==0) {std::cerr<<"Error: Cannot decode a command-line argument as UTF-8.\n";return 1;}
        std::string value(size,'\0');
        if(WideCharToMultiByte(CP_UTF8,WC_ERR_INVALID_CHARS,argv[i],-1,value.data(),size,nullptr,nullptr)==0) {
            std::cerr<<"Error: Cannot decode a command-line argument as UTF-8.\n";return 1;
        }
        value.pop_back();
        utf8.push_back(std::move(value));
    }
    std::vector<char*> arguments;
    for(auto& value:utf8) arguments.push_back(value.data());
    arguments.push_back(nullptr);
    return CliMain(argc,arguments.data());
}
#else
int main(int argc,char** argv) { return CliMain(argc,argv); }
#endif
