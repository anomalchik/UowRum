#pragma once
#include <uowrum/mesh.hpp>
#include "scene.hpp"
#include <functional>

namespace ur::surface {
struct Sample {
    sfm::V point{},direction{},color{};
    uint32_t count{};
};
struct Vertex { sfm::V p,color; };
using Painter=std::function<size_t(std::vector<Vertex>&,const std::vector<sfm::V>&)>;
struct DepthInput {
    const std::vector<sfm::Camera>& cams;
    const std::vector<size_t>& maps;
    std::function<std::vector<float>(size_t)> load;
    uint64_t stamp=14695981039346656037ull;
    void update(const void* data,size_t bytes) {
        auto p=static_cast<const unsigned char*>(data);
        for (size_t j=0;j<bytes;++j) stamp=(stamp^p[j])*1099511628211ull;
    }
};
MeshReport extract(const std::vector<Sample>& samples,double voxel,const MeshOptions& options,const fs::path& path,
                   const Painter& paint,const DepthInput& input);
}
