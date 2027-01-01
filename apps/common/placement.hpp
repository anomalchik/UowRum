#pragma once
#include "archive.hpp"
#include <uowrum/gpu.hpp>
#include <numeric>
#include <cmath>

namespace app {
using Vec=std::array<double,3>;
inline Vec sub(Vec a,Vec b){for(int i=0;i<3;++i)a[i]-=b[i];return a;}
inline Vec mul(Vec a,double k){for(auto& x:a)x*=k;return a;}
inline double dot(Vec a,Vec b){return std::inner_product(a.begin(),a.end(),b.begin(),0.);}
inline Vec cross(Vec a,Vec b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
inline Vec unit(Vec v){
    auto n=std::sqrt(dot(v,v));
    if (!(n>1e-12)) throw std::runtime_error(tr(S::err_base_degenerate));
    return mul(v,1/n);
}
inline Vec xyz(PreviewVertex p){return {p.x,p.y,p.z};}
struct Placement {
    std::array<Vec,3> rows{{{1,0,0},{0,1,0},{0,0,1}}};
    Vec shift{};
    double scale=1;
    bool largest=false;
    Vec rotate(Vec p) const {return {dot(rows[0],p),dot(rows[1],p),dot(rows[2],p)};}
    Vec apply(Vec p) const {return mul(sub(rotate(p),mul(shift,-1)),scale);}
    NLOHMANN_DEFINE_TYPE_INTRUSIVE(Placement,rows,shift,scale,largest)
};
inline std::vector<std::array<uint32_t,3>> largestComponent(const PreviewMesh& m) {
    // Weld UV seams by exact position, without moving any vertices.
    std::vector<unsigned> parent(m.vertices.size());
    std::map<Vec,unsigned> weld;
    for (unsigned i=0;i<parent.size();++i) parent[i]=weld.emplace(xyz(m.vertices[i]),i).first->second;
    auto root=[&](unsigned i){while (parent[i]!=i) {parent[i]=parent[parent[i]];i=parent[i];}return i;};
    for (auto f:m.triangles) for(int k=1;k<3;++k) parent[root(f[k])]=root(f[0]);
    std::vector<size_t> count(parent.size());
    for (auto f:m.triangles) ++count[root(f[0])];
    auto best=std::max_element(count.begin(),count.end())-count.begin();
    auto out=m.triangles;
    std::erase_if(out,[&](auto f){return root(f[0])!=best;});
    return out;
}
}
