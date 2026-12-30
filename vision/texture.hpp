#pragma once
#include "scene.hpp"
#include <uowrum/mesh.hpp>
#include <functional>

namespace ur {
using DepthReader=std::function<std::vector<float>(size_t)>;
TextureReport bake(const Project&,const std::vector<sfm::Camera>&,const std::vector<size_t>&,
                   const DepthReader&,bool,const fs::path&,const fs::path&,uint32_t,bool reduceGlare,Progress);
}
