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
MeshReport extract(const std::vector<Sample>& samples,double voxel,const MeshOptions& options,const fs::path& path,
                   const Painter& paint);
}
