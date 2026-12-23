#include "GeometryTools.h"
#include "Laplacian.h"
#include <Eigen/Eigenvalues>
#include <glm/gtx/quaternion.hpp>
#include <queue>
#include <limits>
#include <stdexcept>
#include <algorithm>
#include <cmath>

namespace GeometryTools {
namespace {
void Check(const IndexedMesh& m) {
    if (m.verts.empty() || m.indices.empty() || m.indices.size()%3)
        throw std::invalid_argument("Geometry requires a triangle mesh");
    for (auto i:m.indices) if (i>=m.verts.size()) throw std::invalid_argument("Invalid geometry index");
    for (auto p:m.verts) for(int k=0;k<3;++k) if(!std::isfinite(p[k])) throw std::invalid_argument("Nonfinite geometry");
}
}
std::vector<float> Distances(const IndexedMesh& m, const std::vector<unsigned>& seeds) {
    Check(m);
    auto rings=MeshTopology::OneRings(m);
    std::vector<float> d(m.verts.size(),std::numeric_limits<float>::infinity());
    using Item=std::pair<float,unsigned>;
    std::priority_queue<Item,std::vector<Item>,std::greater<Item>> q;
    for(auto s:seeds) { if(s>=d.size()) throw std::invalid_argument("Invalid distance seed"); d[s]=0; q.emplace(0,s); }
    while(!q.empty()) {
        auto [value,i]=q.top(); q.pop(); if(value!=d[i]) continue;
        for(auto j:rings[i]) { float next=value+glm::length(m.verts[j]-m.verts[i]);
            if(next<d[j]) {d[j]=next;q.emplace(next,j);} }
    }
    return d;
}
std::vector<glm::vec3> TangentField(const IndexedMesh& m,const std::vector<glm::vec3>& pins,int iterations) {
    Check(m); if(pins.size()!=m.verts.size() || iterations<0 || iterations>1000) throw std::invalid_argument("Invalid field constraints");
    auto normals=MeshTopology::VertexNormals(m,m.verts); auto rings=MeshTopology::OneRings(m);
    auto v=pins; std::vector<bool> fixed(v.size());
    for(size_t i=0;i<v.size();++i) { for(int k=0;k<3;++k) if(!std::isfinite(v[i][k])) throw std::invalid_argument("Nonfinite field constraint");
        v[i]-=normals[i]*glm::dot(v[i],normals[i]); fixed[i]=glm::length(v[i])>1e-7f; }
    for(int step=0;step<iterations;++step) {
        auto next=v;
        for(size_t i=0;i<v.size();++i) if(!fixed[i] && !rings[i].empty()) {
            glm::vec3 sum(0); float total=0;
            for(auto j:rings[i]) { float w=1/std::max(glm::length(m.verts[j]-m.verts[i]),1e-6f);
                auto transported=glm::rotation(normals[j],normals[i])*v[j];
                sum+=w*transported;total+=w; }
            next[i]=sum/total; next[i]-=normals[i]*glm::dot(next[i],normals[i]);
        }
        v.swap(next);
    }
    return v;
}
std::vector<float> Curvature(const IndexedMesh& m) {
    Check(m); auto area=VertexAreas(m,m.verts); auto L=CotanMatrix(m,m.verts);
    Eigen::MatrixXd p(m.verts.size(),3);
    for(size_t i=0;i<m.verts.size();++i) p.row(i)=ToE(m.verts[i]);
    Eigen::MatrixXd hp=L*p;
    std::vector<float> result(m.verts.size());
    for(size_t i=0;i<result.size();++i) result[i]=float(hp.row(i).norm()/std::sqrt(std::max(area[i],1e-20)));
    return result;
}
std::vector<std::array<double,8>> HeatSignature(const IndexedMesh& m) {
    Check(m); const int n=int(m.verts.size());
    if(n>2048) throw std::invalid_argument("Spectral matching requires meshes of at most 2048 vertices; simplify first");
    auto info=MeshTopology::Analyze(m);
    if(info.parts!=1 || info.nonManifoldEdges) throw std::invalid_argument("Spectral matching requires a connected manifold mesh");
    auto mass=VertexAreas(m,m.verts); double area=0; for(double a:mass) area+=a;
    Eigen::VectorXd inv(n);
    for(int i=0;i<n;++i) {if(mass[i]<=1e-15) throw std::invalid_argument("Spectral matching requires positive vertex areas"); inv[i]=std::sqrt(area/mass[i]);}
    Eigen::MatrixXd A=Eigen::MatrixXd(CotanMatrix(m,m.verts));
    A=inv.asDiagonal()*A*inv.asDiagonal();
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(A);
    if(eig.info()!=Eigen::Success) throw std::runtime_error("Spectral solve failed");
    std::vector<std::array<double,8>> result(n);
    // Fixed dimensionless diffusion times after total-area normalization. Squared
    // eigenfunctions remove arbitrary eigenvector signs (and full eigenspaces
    // avoid truncation instability at repeated eigenvalues).
    for(int k=0;k<8;++k) {
        double time=0.001*std::pow(1000.0,k/7.0);
        for(int i=0;i<n;++i) {double h=0;
            for(int j=0;j<n;++j) h+=std::exp(-time*std::max(0.0,eig.eigenvalues()[j]))*std::pow(inv[i]*eig.eigenvectors()(i,j),2);
            result[i][k]=std::log(std::max(h,1e-30)); }
    }
    return result;
}
double Volume(const std::vector<glm::vec3>& p,const std::vector<unsigned>& idx) {
    if(p.empty() || idx.size()%3) throw std::invalid_argument("Invalid volume mesh");
    const glm::dvec3 origin=p.front(); double v=0;
    for(size_t f=0;f<idx.size();f+=3) {
        for(int k=0;k<3;++k) if(idx[f+k]>=p.size()) throw std::invalid_argument("Invalid volume index");
        v+=glm::dot(glm::dvec3(p[idx[f]])-origin,glm::cross(glm::dvec3(p[idx[f+1]])-origin,glm::dvec3(p[idx[f+2]])-origin))/6;
    }
    return v;
}
bool MatchVolume(std::vector<glm::vec3>& p,const std::vector<glm::vec3>& a,const std::vector<glm::vec3>& b,const std::vector<unsigned>& idx,float t,float strength) {
    if(!std::isfinite(t)||!std::isfinite(strength)||strength<0||strength>1||p.size()!=a.size()||a.size()!=b.size()) throw std::invalid_argument("Invalid volume settings");
    if(strength==0 || t<=0 || t>=1) return true;
    IndexedMesh mesh{a,idx}; Check(mesh); auto info=MeshTopology::Analyze(mesh);
    if(info.boundaryEdges || info.nonManifoldEdges || !info.orientable) return false;
    // Explicitly check winding, without silently modifying the user's connectivity.
    auto forms=MeshTopology::BuildForms(mesh);
    Eigen::VectorXd circulation=forms.d1.transpose()*Eigen::VectorXd::Ones(mesh.FaceCount());
    if(circulation.squaredNorm()!=0) return false;
    auto rings=MeshTopology::OneRings(mesh); std::vector<int> label(p.size(),-1); int count=0;
    for(size_t seed=0;seed<p.size();++seed) if(label[seed]<0) {std::vector<int> stack{int(seed)};label[seed]=count;
        while(!stack.empty()){int i=stack.back();stack.pop_back();for(int j:rings[i])if(label[j]<0){label[j]=count;stack.push_back(j);}} ++count;}
    auto corrected=p;
    for(int part=0;part<count;++part) {
        std::vector<unsigned> faces,vertices;
        for(size_t i=0;i<p.size();++i) if(label[i]==part) vertices.push_back(unsigned(i));
        for(size_t f=0;f<idx.size();f+=3) if(label[idx[f]]==part) faces.insert(faces.end(),idx.begin()+f,idx.begin()+f+3);
        double va=Volume(a,faces),vb=Volume(b,faces),v=Volume(p,faces);
        if(va*vb<=0 || v*va<=0 || std::abs(v)<1e-12) return false;
        double target=(1-t)*va+t*vb; double scale=std::cbrt(((1-strength)*v+strength*target)/v);
        if(!std::isfinite(scale)||scale<0.25||scale>4) return false;
        glm::dvec3 center(0);for(auto i:vertices)center+=glm::dvec3(p[i]);center/=double(vertices.size());
        for(auto i:vertices)corrected[i]=glm::vec3(center+scale*(glm::dvec3(p[i])-center));
    }
    p.swap(corrected); return true;
}
}
