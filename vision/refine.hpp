#pragma once
#include "surface.hpp"

namespace ur::surface {
// Photos are reduced so that their long side does not exceed `side`.
// The returned function refers to cams and maps, which must outlive it.
Refiner makeRefiner(const Project&,const std::vector<sfm::Camera>& cams,const std::vector<size_t>& maps,
                    std::function<std::vector<float>(size_t)> depths,bool masks,double step,uint32_t side,Progress);
}
