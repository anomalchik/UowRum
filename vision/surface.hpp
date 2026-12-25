#pragma once
#include <uowrum/mesh.hpp>
#include "scene.hpp"

namespace ur::surface {
struct Sample {
    sfm::V point{},direction{},color{};
    uint32_t count{};
};
MeshReport extract(const std::vector<Sample>& samples,double voxel,size_t minFaces,bool adaptive,const fs::path& path);
}
