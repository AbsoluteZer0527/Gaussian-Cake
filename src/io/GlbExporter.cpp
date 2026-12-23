#include "GlbExporter.h"
#include "AtomicFile.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <stdexcept>

using Json = nlohmann::json;
namespace {
using Bytes = std::vector<unsigned char>;
void U32(Bytes& b, uint32_t v) { for (int i=0;i<4;++i) b.push_back(static_cast<unsigned char>(v>>(8*i))); }
void BE32(Bytes& b, uint32_t v) { for (int i=3;i>=0;--i) b.push_back(static_cast<unsigned char>(v>>(8*i))); }
void Float(Bytes& b, float f) {
    if (!std::isfinite(f)) throw std::runtime_error("Non-finite geometry in export");
    uint32_t v; static_assert(sizeof(float)==4,"Requires IEEE float32"); std::memcpy(&v,&f,4); U32(b,v);
}
uint32_t CRC(const unsigned char* p,size_t n) {
    uint32_t c=0xffffffffu;
    for(size_t i=0;i<n;++i) { c^=p[i]; for(int k=0;k<8;++k) c=(c>>1)^(0xedb88320u&uint32_t(-int(c&1))); }
    return ~c;
}
void PNGChunk(Bytes& out,const char* type,const Bytes& data) {
    BE32(out,uint32_t(data.size())); size_t a=out.size();
    out.insert(out.end(),type,type+4); out.insert(out.end(),data.begin(),data.end());
    BE32(out,CRC(out.data()+a,out.size()-a));
}
// Lossless RGB PNG with stored DEFLATE blocks. No graphics/image-writer dependency.
Bytes PNG(const Texture& image) {
    if (image.Width()<=0||image.Height()<=0) throw std::runtime_error("Empty texture");
    Bytes raw;
    for (int y=0;y<image.Height();++y) {
        raw.push_back(0);
        for(int x=0;x<image.Width();++x) for(int c=0;c<3;++c)
            raw.push_back(static_cast<unsigned char>(std::lround(std::clamp(image.Texels()[size_t(y)*image.Width()+x][c],0.f,1.f)*255)));
    }
    Bytes z{0x78,0x01};
    for(size_t offset=0;offset<raw.size();) {
        size_t n=std::min<size_t>(65535,raw.size()-offset); z.push_back(offset+n==raw.size()?1:0);
        z.push_back(n&255); z.push_back((n>>8)&255); z.push_back((~n)&255); z.push_back(((~n)>>8)&255);
        z.insert(z.end(),raw.begin()+offset,raw.begin()+offset+n); offset+=n;
    }
    uint32_t a=1,b=0; for(auto v:raw) { a=(a+v)%65521; b=(b+a)%65521; } BE32(z,(b<<16)|a);
    Bytes out{137,80,78,71,13,10,26,10}, header;
    BE32(header,image.Width()); BE32(header,image.Height()); header.insert(header.end(),{8,2,0,0,0});
    PNGChunk(out,"IHDR",header); PNGChunk(out,"IDAT",z); PNGChunk(out,"IEND",{}); return out;
}
struct Builder {
    Json j={{"asset",{{"version","2.0"},{"generator","Gaussian Cake"}}},
            {"bufferViews",Json::array()},{"accessors",Json::array()}};
    Bytes bin;
    int View(const Bytes& bytes,int target=0) {
        while(bin.size()%4) bin.push_back(0);
        Json view={{"buffer",0},{"byteOffset",bin.size()},{"byteLength",bytes.size()}};
        if(target) view["target"]=target;
        int id=int(j["bufferViews"].size()); j["bufferViews"].push_back(view);
        bin.insert(bin.end(),bytes.begin(),bytes.end()); return id;
    }
    int Floats(const std::vector<float>& values,int components,const char* type,int target=0,bool bounds=false) {
        if(values.empty()||values.size()%components) throw std::runtime_error("Invalid attribute size");
        Bytes data; data.reserve(values.size()*4); for(float v:values) Float(data,v);
        Json a={{"bufferView",View(data,target)},{"componentType",5126},{"count",values.size()/components},{"type",type}};
        if(bounds) {
            std::vector<float> lo(components,std::numeric_limits<float>::max()),hi(components,-std::numeric_limits<float>::max());
            for(size_t i=0;i<values.size();++i) { lo[i%components]=std::min(lo[i%components],values[i]); hi[i%components]=std::max(hi[i%components],values[i]); }
            a["min"]=lo; a["max"]=hi;
        }
        int id=int(j["accessors"].size()); j["accessors"].push_back(a); return id;
    }
    int Vectors(const std::vector<glm::vec3>& values,const std::vector<unsigned>& remap,
                const std::vector<glm::vec3>* base=nullptr,bool bounds=false) {
        std::vector<float> f; f.reserve(remap.size()*3);
        for(auto index:remap) {
            auto v=values.at(index); if(base) v-=base->at(index);
            f.insert(f.end(),{v.x,v.y,v.z});
        }
        return Floats(f,3,"VEC3",34962,bounds);
    }
};
glm::vec3 Linear(glm::vec3 c) { return glm::pow(glm::clamp(c,glm::vec3(0),glm::vec3(1)),glm::vec3(2.2f)); }
glm::vec3 Tangent(glm::vec3 normal) {
    return glm::normalize(glm::cross(std::abs(normal.y)<0.9f?glm::vec3(0,1,0):glm::vec3(1,0,0),normal));
}
}

GlbExportReport ExportGLB(const std::string& path,const TrueMorphResult& baked,
                         const MorphSamples& samples,float scale,glm::vec3 fallback) {
    if (!baked.ok||!baked.shared||samples.frames.size()<2||samples.indices.empty()||!std::isfinite(scale)||scale<=0)
        throw std::invalid_argument("Export requires a shared-topology animation and positive scale");
    const auto& base=samples.frames.front(); size_t n=base.positions.size(), targets=samples.frames.size()-1;
    if(targets>256) throw std::runtime_error("More than 256 morph targets; lower FPS or increase the reduction tolerance");
    if(samples.indices.size()%3) throw std::runtime_error("Invalid triangle count");
    for(auto i:samples.indices) if(i>=n) throw std::runtime_error("Invalid mesh index");
    float last=-1;
    for(const auto& f:samples.frames) {
        if(!std::isfinite(f.time)||f.time<=last||f.positions.size()!=n||f.normals.size()!=n) throw std::runtime_error("Invalid animation frames");
        last=f.time;
    }
    Builder out; auto& j=out.j;
    GlbExportReport report; report.targets=targets; report.duration=last;
    if (!baked.matchedByOrder)
        report.warnings.push_back("Uses the fitted template at both ends; original endpoint meshes are not swapped in.");
    report.warnings.push_back("Appearance is fixed to the start shape; color and texture transitions are not exported.");
    j["materials"]=Json::array(); j["images"]=Json::array(); j["textures"]=Json::array();
    Json primitives=Json::array();
    const bool corners=baked.sharedCorners.size()==samples.indices.size();
    std::map<int,std::vector<unsigned>> groups;
    for(size_t c=0;c<samples.indices.size();++c) groups[corners?baked.sharedCorners[c].matA:-1].push_back(unsigned(c));
    for(const auto& group:groups) {
        int materialIndex=int(j["materials"].size());
        Json pbr={{"metallicFactor",0},{"roughnessFactor",1}};
        bool textured=corners&&group.first>=0&&group.first<int(baked.dataA.materials.size())&&baked.dataA.materials[group.first].texture;
        if(textured) {
            int image=int(j["images"].size()), tex=int(j["textures"].size());
            j["images"].push_back({{"bufferView",out.View(PNG(*baked.dataA.materials[group.first].texture))},{"mimeType","image/png"}});
            j["textures"].push_back({{"source",image}}); pbr["baseColorTexture"]={{"index",tex}};
        }
        j["materials"].push_back({{"name","Source appearance"},{"pbrMetallicRoughness",pbr}});
        std::vector<unsigned> remap; std::vector<float> colors,uv;
        // Untextured shared meshes retain welding; textured meshes split at UV seams.
        if(!corners) { remap.resize(n); for(size_t i=0;i<n;++i) remap[i]=unsigned(i); }
        else for(auto c:group.second) remap.push_back(samples.indices[c]);
        Bytes indices;
        if(!corners) for(auto index:samples.indices) U32(indices,index);
        else for(size_t i=0;i<remap.size();++i) U32(indices,uint32_t(i));
        int indexAccessor=int(j["accessors"].size());
        j["accessors"].push_back({{"bufferView",out.View(indices,34963)},{"componentType",5125},{"count",indices.size()/4},{"type","SCALAR"}});
        for(size_t i=0;i<remap.size();++i) {
            glm::vec3 c=baked.sharedColorStart.size()==n?baked.sharedColorStart[remap[i]]:fallback;
            if(textured) c=baked.sharedCorners[group.second[i]].tintA;
            c=Linear(c); colors.insert(colors.end(),{c.x,c.y,c.z});
            if(textured) { auto t=baked.sharedCorners[group.second[i]].uvA; uv.insert(uv.end(),{t.x,t.y}); }
        }
        Json attrs={{"POSITION",out.Vectors(base.positions,remap,nullptr,true)},
                    {"NORMAL",out.Vectors(base.normals,remap)},{"COLOR_0",out.Floats(colors,3,"VEC3",34962)}};
        // Materials have no normal maps, so a geometric tangent frame suffices.
        // Supplying it explicitly prevents importers from trying to derive tangents
        // from nonexistent UVs on untextured meshes, including each morph target.
        std::vector<float> tangents;
        for(auto v:remap) { auto t=Tangent(base.normals[v]); tangents.insert(tangents.end(),{t.x,t.y,t.z,1}); }
        attrs["TANGENT"]=out.Floats(tangents,4,"VEC4",34962);
        if(textured) attrs["TEXCOORD_0"]=out.Floats(uv,2,"VEC2",34962);
        Json primitive={{"attributes",attrs},{"indices",indexAccessor},{"material",materialIndex},{"targets",Json::array()}};
        for(size_t k=1;k<samples.frames.size();++k) {
            std::vector<float> tangentDeltas;
            for(auto v:remap) { auto t=Tangent(samples.frames[k].normals[v])-Tangent(base.normals[v]); tangentDeltas.insert(tangentDeltas.end(),{t.x,t.y,t.z}); }
            primitive["targets"].push_back({{"POSITION",out.Vectors(samples.frames[k].positions,remap,&base.positions,true)},
                                            {"NORMAL",out.Vectors(samples.frames[k].normals,remap,&base.normals)},
                                            {"TANGENT",out.Floats(tangentDeltas,3,"VEC3",34962)}});
        }
        primitives.push_back(primitive); report.vertices+=remap.size();
    }
    if(j["images"].empty()) { j.erase("images"); j.erase("textures"); }
    std::vector<float> times,weights(samples.frames.size()*targets,0);
    std::vector<std::string> names;
    for(size_t k=0;k<samples.frames.size();++k) { times.push_back(samples.frames[k].time); if(k) { weights[k*targets+k-1]=1; names.push_back("Frame_"+std::to_string(k)); } }
    j["meshes"]=Json::array({{{"name","Morph"},{"primitives",primitives},{"weights",std::vector<float>(targets,0)},
                              {"extras",{{"targetNames",names}}}}});
    j["nodes"]=Json::array({{{"name","GaussianCakeMorph"},{"mesh",0},{"scale",{scale,scale,scale}}}});
    j["scenes"]=Json::array({{{"nodes",{0}}}}); j["scene"]=0;
    j["animations"]=Json::array({{{"name","Morph"},{"samplers",Json::array({{{"input",out.Floats(times,1,"SCALAR",0,true)},
        {"output",out.Floats(weights,1,"SCALAR")},{"interpolation","LINEAR"}}})},
        {"channels",Json::array({{{"sampler",0},{"target",{{"node",0},{"path","weights"}}}}})}}});
    j["extras"]={{"gaussian_cake",{{"profile","shared-topology-v1"},{"warnings",report.warnings}}}};
    j["buffers"]=Json::array({{{"byteLength",out.bin.size()}}});
    std::string json=j.dump(); while(json.size()%4) json+=' ';
    while(out.bin.size()%4) out.bin.push_back(0);
    uint64_t length=12+8+json.size()+8+out.bin.size();
    if(length>std::numeric_limits<uint32_t>::max()) throw std::runtime_error("GLB exceeds 4 GiB");
    WriteFileAtomic(std::filesystem::u8path(path),[&](std::ostream& f) {
        Bytes header; U32(header,0x46546c67); U32(header,2); U32(header,uint32_t(length));
        U32(header,uint32_t(json.size())); U32(header,0x4e4f534a);
        f.write(reinterpret_cast<const char*>(header.data()),header.size()); f.write(json.data(),json.size());
        header.clear(); U32(header,uint32_t(out.bin.size())); U32(header,0x004e4942);
        f.write(reinterpret_cast<const char*>(header.data()),header.size()); f.write(reinterpret_cast<const char*>(out.bin.data()),out.bin.size());
    });
    report.bytes=size_t(length); return report;
}

GlbExportReport ExportProjectGLB(const MorphProject& p,size_t segment,const std::string& path,const BakeProgress& progress) {
    if(p.mode!=MorphProject::Mode::Topology) throw std::runtime_error("Use .gcsplat export for Splats and Hybrid projects");
    std::string error; if(!ValidateProject(p,error)) throw std::runtime_error(error);
    const auto destination=std::filesystem::weakly_canonical(std::filesystem::u8path(path));
    for(const auto& a:p.assets) {
        std::error_code ec;
        if(destination==std::filesystem::weakly_canonical(std::filesystem::u8path(a.path)) ||
           (std::filesystem::exists(destination)&&std::filesystem::equivalent(destination,std::filesystem::u8path(a.path),ec)))
            throw std::runtime_error("Export destination is a source asset; choose a different filename");
    }
    auto settings=ProjectBakeSettings(p,segment);
    settings.sharedOnly = true;
    if(settings.method==MorphMethod::SDF||settings.method==MorphMethod::Piecewise)
        throw std::runtime_error("GLB export supports Auto/shared-topology steps, not SDF or Piecewise");
    auto baked=RunTrueMorphBake(settings,progress);
    if(!baked.ok) throw std::runtime_error(baked.status);
    if(!baked.shared) throw std::runtime_error("This pair changes topology; choose two shapes with compatible topology");
    auto samples=SampleSharedMorph(baked,p.segments.at(segment).spec,ProjectDirector(p,segment),p.sampling);
    return ExportGLB(path,baked,samples,p.exportScale,p.bake.fallbackColor);
}
