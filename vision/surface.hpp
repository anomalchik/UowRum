#pragma once
#include <uowrum/mesh.hpp>
#include "scene.hpp"
#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <thread>

namespace ur::surface {
struct Sample {
    sfm::V point{},direction{},color{};
    sfm::V normal{}; // Measured by the depth maps, zero if unknown.
    uint32_t count{};
    float support=1;
    float scale=1; // Local detail size in grid steps: larger where photos are farther away.
};
struct Vertex { sfm::V p,color; float scale=1; };
using Painter=std::function<size_t(std::vector<Vertex>&,const std::vector<sfm::V>&)>;
// Search along each normal within +-range local detail sizes; offsets are in grid steps.
// Trust is 0..1.
using Refiner=std::function<void(const std::vector<Vertex>&,const std::vector<sfm::V>& normals,double range,bool fine,
                                 double fraction,std::vector<float>& offset,std::vector<float>& trust)>;
// How photos show a vertex: number of views, how many of them are black there, mean brightness.
struct Tone { uint16_t seen{},dark{}; float mean{}; };
using Shade=std::function<std::vector<Tone>(const std::vector<Vertex>&,const std::vector<sfm::V>& normals)>;
// How well photos support grid-space points, 0..1. Zero: photos or masks prove the space empty.
using Judge=std::function<std::vector<float>(const std::vector<sfm::V>&)>;
template<class Fn> void parallel(size_t count,Fn fn,size_t block=512) {
    std::atomic<size_t> next=0;
    auto work=[&] {
        for (size_t begin;(begin=next.fetch_add(block))<count;)
            for (size_t i=begin;i<std::min(count,begin+block);++i) fn(i);
    };
    std::vector<std::jthread> pool;
    for (unsigned i=1;i<std::max(1u,std::thread::hardware_concurrency());++i) pool.emplace_back(work);
    work();
}
class Index {
public:
    Index(const std::vector<Sample>&,double radius);
    ~Index();
    Index(Index&&) noexcept;
    // Stops when fn(sample, squared distance) returns false.
    void visit(sfm::V,const std::function<bool(uint32_t,double)>& fn) const;
private:
    struct Hash;
    struct Cells;
    const std::vector<Sample>& samples;
    double radius;
    std::unique_ptr<Cells> cells;
};
// Neighbour search with a radius that follows the local detail size.
class Neighbours {
public:
    Neighbours(const std::vector<Sample>&,double radius,float largest);
    // The squared distance passed to fn is in units of scale.
    void visit(sfm::V,float scale,const std::function<bool(uint32_t,double)>& fn) const;
private:
    double radius;
    std::vector<Index> levels;
};
// A closed surface over all samples, including places without any data.
void poisson(std::vector<Sample>,std::vector<Vertex>&,std::vector<std::array<uint32_t,3>>& faces);
struct DepthInput {
    const std::vector<sfm::Camera>& cams;
    const std::vector<size_t>& maps;
    std::function<std::vector<float>(size_t)> load;
    std::vector<Sample> removed{}; // points deleted by the user, in grid space
    std::function<float(sfm::V)> scale{}; // local detail size at a grid-space point
    Shade shade{}; // finds openings that depth maps cover with a film
    uint64_t stamp=14695981039346656037ull;
    void update(const void* data,size_t bytes) {
        auto p=static_cast<const unsigned char*>(data);
        for (size_t j=0;j<bytes;++j) stamp=(stamp^p[j])*1099511628211ull;
    }
};
MeshReport extract(const std::vector<Sample>& samples,double voxel,const MeshOptions& options,const fs::path& path,
                   const Painter& paint,const Refiner& refine,const Judge& empty,const DepthInput& input);
}
