#include "surface.hpp"
#include <algorithm>
#include <unordered_map>
#include <PreProcessor.h>
// Fine cells in a wide scene need more than 15 octree levels.
#define USE_DEEP_TREE_NODES
#if defined(__aarch64__) || defined(_M_ARM64)
// The level set code relies on the store order of x86.
#define SANITIZED_PR
#endif
#ifdef __MINGW32__
// The Windows branch of MyAtomic.h needs MSVC-only intrinsics; Clang supports the portable one.
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <psapi.h>
#include <io.h>
#include <mutex>
#include <unistd.h>
#include <sys/time.h>
#include <iostream>
#include <sstream>
#include <MyExceptions.h>
#pragma push_macro("_WIN32")
#pragma push_macro("_WIN64")
#undef _WIN32
#undef _WIN64
#include <MyAtomic.h>
#pragma pop_macro("_WIN64")
#pragma pop_macro("_WIN32")
#endif
#include <Reconstructors.h>

namespace {
struct Tint {
    float r{},g{},b{};
    Tint& operator+=(const Tint& c) { r+=c.r;g+=c.g;b+=c.b;return *this; }
    Tint& operator*=(float s) { r*=s;g*=s;b*=s;return *this; }
    Tint& operator/=(float s) { return *this*=1/s; }
    Tint operator+(const Tint& c) const { return {r+c.r,g+c.g,b+c.b}; }
    Tint operator*(float s) const { return {r*s,g*s,b*s}; }
    Tint operator/(float s) const { return *this*(1/s); }
};
}
namespace PoissonRecon {
template<> struct Atomic<Tint> {
    static void Add(volatile Tint& a,const Tint& b) {
        Atomic<float>::Add(a.r,b.r);Atomic<float>::Add(a.g,b.g);Atomic<float>::Add(a.b,b.b);
    }
};
}

namespace ur::surface {
namespace {
using namespace sfm;
namespace pr=PoissonRecon;
using P=pr::Point<float,3>;
struct Input : pr::Reconstructor::InputOrientedSampleStream<float,3,Tint> {
    const std::vector<Sample>& samples;
    const std::vector<V>& normals;
    size_t next=0;
    Input(const std::vector<Sample>& s,const std::vector<V>& n):samples(s),normals(n) {}
    void reset() override { next=0; }
    bool read(P& p,P& n,Tint& c) override {
        while (next<samples.size() && normals[next]==V{}) ++next;
        if (next==samples.size()) return false;
        for (int j=0;j<3;++j) { p[j]=float(samples[next].point[j]);n[j]=float(normals[next][j]); }
        const auto& rgb=samples[next++].color;
        c={float(rgb[0]),float(rgb[1]),float(rgb[2])};
        return true;
    }
};
struct Points : pr::Reconstructor::OutputLevelSetVertexStream<float,3,Tint> {
    std::vector<Vertex>& out;
    explicit Points(std::vector<Vertex>& v):out(v) {}
    size_t size() const override { return out.size(); }
    size_t write(const P& p,const P&,const float&,const Tint& c) override {
        if (out.size()>=40000000) throw std::runtime_error("Mesh too large; increase --voxel");
        out.push_back({V(p[0],p[1],p[2]),V(c.r,c.g,c.b)});
        return out.size()-1;
    }
};
struct Polygons : pr::Reconstructor::OutputFaceStream<2> {
    std::vector<std::array<uint32_t,3>>& out;
    explicit Polygons(std::vector<std::array<uint32_t,3>>& f):out(f) {}
    size_t size() const override { return out.size(); }
    size_t write(const std::vector<pr::node_index_type>& f) override {
        for (size_t i=2;i<f.size();++i) out.push_back({uint32_t(f[0]),uint32_t(f[i-1]),uint32_t(f[i])});
        return out.size()-1;
    }
};
}

struct Index::Hash {
    size_t operator()(const std::array<int,3>& p) const {
        return size_t(p[0])*73856093u ^ size_t(p[1])*19349663u ^ size_t(p[2])*83492791u;
    }
};
struct Index::Cells : std::unordered_map<std::array<int,3>,std::vector<uint32_t>,Hash> {};
Index::Index(const std::vector<Sample>& s,double r):samples(s),radius(r),cells(std::make_unique<Cells>()) {
    for (uint32_t i=0;i<samples.size();++i) {
        const auto& p=samples[i].point;
        (*cells)[{int(std::floor(p[0]/r)),int(std::floor(p[1]/r)),int(std::floor(p[2]/r))}].push_back(i);
    }
}
Index::~Index()=default;
Index::Index(Index&&) noexcept=default;
void Index::visit(V p,const std::function<bool(uint32_t,double)>& fn) const {
    std::array<int,3> c;
    for (int j=0;j<3;++j) c[j]=int(std::floor(p[j]/radius));
    for (int x=-1;x<=1;++x) for (int y=-1;y<=1;++y) for (int z=-1;z<=1;++z) {
        const auto it=cells->find({c[0]+x,c[1]+y,c[2]+z});
        if (it==cells->end()) continue;
        for (auto i:it->second) {
            const V d=samples[i].point-p;
            const double q=d.dot(d);
            if (q<=radius*radius && !fn(i,q)) return;
        }
    }
}

Neighbours::Neighbours(const std::vector<Sample>& samples,double r,float largest):radius(r) {
    for (double size=1;;size*=2) {
        levels.emplace_back(samples,r*size);
        if (size>=largest) break;
    }
}
void Neighbours::visit(V p,float scale,const std::function<bool(uint32_t,double)>& fn) const {
    size_t level=0;
    while (level+1<levels.size() && float(1u<<level)<scale) ++level;
    const double unit=1./(double(scale)*scale);
    levels[level].visit(p,[&](uint32_t i,double q){return q*unit>radius*radius || fn(i,q*unit);});
}

void poisson(std::vector<Sample> samples,std::vector<Vertex>& vertices,std::vector<std::array<uint32_t,3>>& faces) {
    std::vector<V> normals(samples.size());
    size_t measured=0;
    float largest=1;
    for (const auto& s:samples) largest=std::max(largest,s.scale);
    for (const auto& s:samples) measured+=s.normal!=V{};
    const bool precise=measured*10>=samples.size()*9;
    if (precise) {
        // Consistent depth maps already know their slopes: average only close neighbours of the same
        // orientation and move points along the normal, so that relief of a few steps survives.
        std::erase_if(samples,[](const Sample& s){return s.normal==V{};});
        normals.assign(samples.size(),V{});
        for (auto& s:samples) s.normal=cv::normalize(s.normal);
        const Neighbours index(samples,2.2,largest);
        std::vector<V> shift(samples.size());
        parallel(samples.size(),[&](size_t i) {
            const auto& own=samples[i];
            V n{};
            double weight=0,height=0;
            int count=0;
            index.visit(own.point,own.scale,[&](uint32_t j,double q) {
                const auto& s=samples[j];
                const double similar=own.normal.dot(s.normal);
                if (similar<.5) return true;
                const double w=std::min(s.count,8u)*s.support*similar*similar*similar*std::exp(-q/1.8);
                n+=w*s.normal;weight+=w;height+=w*own.normal.dot(s.point-own.point);
                ++count;
                return true;
            });
            if (count<3 || !(weight>0)) return;
            normals[i]=cv::normalize(n)*double(own.support);
            shift[i]=own.normal*(height/weight);
        });
        for (size_t i=0;i<samples.size();++i) samples[i].point+=shift[i];
    } else {
    // Depth noise is a few grid steps thick: project points onto local planes twice,
    // then keep the normals of the thinned layer.
    for (int pass=0;pass<3;++pass) {
        const Neighbours index(samples,3.5,largest);
        std::vector<V> shift(samples.size());
        parallel(samples.size(),[&](size_t i) {
            const V p=samples[i].point;
            const V previous=normals[i];
            double weight=0;
            V sum{},toward{};
            M moments=M::zeros();
            int count=0;
            index.visit(p,samples[i].scale,[&](uint32_t j,double q) {
                const auto& s=samples[j];
                // Points across a crease or on the back of a thin part do not belong here.
                double similar=1;
                if (pass && previous!=V{} && normals[j]!=V{}) {
                    similar=std::max(0.,previous.dot(normals[j])/(cv::norm(previous)*cv::norm(normals[j])));
                    similar*=similar*similar;
                } else if (samples[i].direction.dot(s.direction)<0) return true;
                const V d=(s.point-p)/samples[i].scale;
                const double w=std::min(s.count,8u)*s.support*similar*std::exp(-q/5);
                weight+=w;sum+=w*d;toward+=w*s.direction;moments+=w*(d*d.t());
                ++count;
                return true;
            });
            if (count<6 || !(weight>0)) return;
            const V centre=sum/weight;
            V spectrum;
            M axes;
            if (!cv::eigen(moments*(1/weight)-centre*centre.t(),spectrum,axes) || spectrum[1]<.2) return;
            V n(axes(2,0),axes(2,1),axes(2,2));
            const double facing=n.dot(toward)/std::max(1e-12,cv::norm(toward));
            if (std::abs(facing)<.1) return;
            if (facing<0) n=-n;
            // A volume of scattered points has no surface direction: let it vote weakly.
            shift[i]=n*(n.dot(centre)*samples[i].scale);
            normals[i]=n*(std::clamp(1.2-2*spectrum[2]/spectrum[1],.1,1.)*samples[i].support);
        });
        if (pass<2) for (size_t i=0;i<samples.size();++i) samples[i].point+=shift[i];
    }
    }
    if (std::ranges::count_if(normals,[](const V& n){return n!=V{};})<100) throw std::runtime_error("Too few points for a surface");
    using Kind=pr::Reconstructor::Poisson;
    using Sigs=pr::IsotropicUIntPack<3,pr::FEMDegreeAndBType<Kind::DefaultFEMDegree,Kind::DefaultFEMBoundary>::Signature>;
    pr::ThreadPool::ParallelizationType=pr::ThreadPool::ParallelType::ASYNC;
    Kind::SolutionParameters<float> options;
    options.width=1;
    options.confidence=true;
    options.samplesPerNode=precise?2.f:4.f;
    options.pointWeight=precise?2.f:.3f;
    pr::Reconstructor::LevelSetExtractionParameters extraction;
    Input input(samples,normals);
    std::unique_ptr<pr::Reconstructor::Implicit<float,3,Sigs,Tint>> field(
        Kind::Solver<float,3,Sigs,Tint>::Solve(input,options,Tint{}));
    Points points(vertices);
    Polygons polygons(faces);
    field->extractLevelSet(points,polygons,extraction);
}
}
