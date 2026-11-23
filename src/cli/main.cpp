#include "Project.h"
#include "GlbExporter.h"
#include <filesystem>
#include <iostream>
#include <map>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace fs=std::filesystem;
static void Help() {
    std::cout << "Gaussian Cake (no window or GPU required)\n"
        "  gc_cli new --a source.obj --b target.obj --output shot.gcproject [--duration 3] [--style ripple] [--rigid 0|1]\n"
        "  gc_cli export shot.gcproject --output morph.glb [--segment 0] [--fps 30] [--tolerance 0.001] [--scale 1]\n"
        "  gc_cli inspect shot.gcproject\n"
        "GLB uses one shared template and fixed start appearance. Exported bounce includes a settling tail.\n";
}
int main(int argc,char** argv) {
    try {
        if(argc<2||std::string(argv[1])=="--help") {Help(); return 0;}
        std::string command=argv[1],projectPath;
        std::map<std::string,std::string> opts;
        int first=2;
        if(command=="export"||command=="inspect") {
            if(argc<3) throw std::runtime_error("Project filename required");
            projectPath=argv[2]; first=3;
        }
        const std::vector<std::string> allowed=command=="new"?
            std::vector<std::string>{"--a","--b","--output","--duration","--style","--rigid"}:
            command=="export"?std::vector<std::string>{"--output","--segment","--fps","--tolerance","--scale"}:std::vector<std::string>{};
        for(int i=first;i<argc;i+=2) {
            std::string key=argv[i];
            if(i+1==argc||std::find(allowed.begin(),allowed.end(),key)==allowed.end()||opts.count(key))
                throw std::runtime_error("Unknown, duplicate, or incomplete option: "+key);
            opts[key]=argv[i+1];
        }
        auto need=[&](const std::string& key) {if(!opts.count(key)||opts[key].empty()) throw std::runtime_error("Required option: "+key); return opts[key];};
        auto number=[&](const std::string& key,float fallback) {if(!opts.count(key)) return fallback; size_t end=0;float value=std::stof(opts[key],&end); if(end!=opts[key].size()) throw std::runtime_error("Invalid number: "+key);return value;};
        auto integer=[&](const std::string& key,int fallback) {float v=number(key,float(fallback));if(!std::isfinite(v)||v!=std::floor(v)||v<0||v>1000000) throw std::runtime_error("Invalid integer: "+key);return int(v);};
        MorphProject p; std::string error;
        if(command=="new") {
            p.assets={{"a",fs::absolute(fs::u8path(need("--a"))).u8string()},{"b",fs::absolute(fs::u8path(need("--b"))).u8string()}};
            p.keys={"a","b"}; p.segments.resize(1);
            auto& s=p.segments[0].spec; s.duration=number("--duration",3);
            std::string style=opts.count("--style")?opts["--style"]:"classic";
            int preset=FindStyle(style); if(preset<0) throw std::runtime_error("Unknown style: "+style);
            s.style=BuiltinStyles()[preset];s.preset=s.basePreset=preset;s.easingLinked=s.style.early==s.style.late;
            int rigid=integer("--rigid",1);if(rigid>1)throw std::runtime_error("--rigid must be 0 or 1");p.sampling.rigid=rigid!=0;
            auto output=fs::u8path(need("--output"));
            if(output.extension()!=".gcproject") throw std::runtime_error("Project filename must end in .gcproject");
            if(!output.parent_path().empty())fs::create_directories(output.parent_path());
            if(!SaveProject(output.u8string(),p,error))throw std::runtime_error(error);
            std::cout<<"Saved "<<output.u8string()<<'\n'; return 0;
        }
        if(command!="export"&&command!="inspect")throw std::runtime_error("Unknown command: "+command);
        if(!LoadProject(projectPath,p,error))throw std::runtime_error(error);
        if(command=="inspect") { std::cout<<p.keys.size()<<" keys, "<<p.segments.size()<<" steps\n";for(size_t i=0;i<p.segments.size();++i)std::cout<<i<<": "<<p.segments[i].spec.style.name<<", "<<p.segments[i].spec.duration<<" seconds\n";return 0; }
        p.sampling.fps=integer("--fps",p.sampling.fps);p.sampling.positionTolerance=number("--tolerance",p.sampling.positionTolerance);p.exportScale=number("--scale",p.exportScale);
        auto output=fs::u8path(need("--output"));if(output.extension()!=".glb")throw std::runtime_error("Export filename must end in .glb");
        if(!output.parent_path().empty())fs::create_directories(output.parent_path());
        auto r=ExportProjectGLB(p,integer("--segment",p.selected),output.u8string());
        std::cout<<"Exported "<<output.u8string()<<": "<<r.vertices<<" vertices, "<<r.targets<<" targets, "<<r.duration<<" seconds, "<<r.bytes<<" bytes\n";
        for(const auto& warning:r.warnings)std::cout<<"Note: "<<warning<<'\n';
        return 0;
    }catch(const std::exception& e){std::cerr<<"Error: "<<e.what()<<'\n';return 1;}
}
