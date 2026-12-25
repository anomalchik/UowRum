#pragma once
#include <uowrum/project.hpp>
#include <array>
#include <span>

namespace ur {
struct SweepSource {
    // Row-major [A | b]: project A*(u,v,1) + b/Z by homogeneous division.
    std::array<float,12> warp;
    std::span<const float> gray; // [0,255], negative outside object
};
struct DepthMap {
    std::vector<float> z, confidence;
};
DepthMap sweepGpu(Size,std::span<const float> reference,const std::array<SweepSource,3>&,
                  float nearZ,float farZ);
struct DepthReport {
    Size size;
    std::array<size_t,3> sources; // zero-based frame indices
    size_t valid{};
};
DepthReport estimateDepth(const Project&,const fs::path& alignment,size_t reference,
                          const fs::path& output,bool useMasks);
struct DenseReport { size_t maps{},points{}; };
DenseReport reconstructDense(const Project&,const fs::path& alignment,const fs::path& output,bool useMasks);
}
