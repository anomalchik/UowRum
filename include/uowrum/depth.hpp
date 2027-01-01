#pragma once
#include <uowrum/project.hpp>
#include <uowrum/progress.hpp>
#include <array>
#include <functional>
#include <span>

namespace ur {
struct GapView {
    std::array<float,12> warp;
    std::span<const uint8_t> pixels; // 0 outside mask, 1..255 grayscale
};
// Queries: native pixel x, y, approximate Z. Returns Z or zero.
std::vector<float> gapsGpu(Size,float focal,const std::array<GapView,3>&,
                           std::span<const std::array<float,3>> queries,bool shadows=false);
struct DepthRegion { uint32_t x,y,width,height; };
size_t refineGaps(const Project&,const fs::path& alignment,const fs::path& depth,
                  const fs::path& output,bool useMasks,std::optional<DepthRegion> region={});
struct RefinementReport { size_t frames{},input{},added{}; };
RefinementReport refineSeries(const Project&,const fs::path& alignment,const fs::path& dense,
                              const fs::path& output,bool useMasks,size_t limit=12);
struct SweepSource {
    // Row-major [A | b]: project A*(u,v,1) + b/Z by homogeneous division.
    std::array<float,12> warp;
    std::span<const float> gray; // [0,255], negative outside object
};
struct DepthMap {
    std::vector<float> z, confidence;
    // Optional unresolved peaks: first Z, score, second Z, score (zero if ineligible).
    std::vector<std::array<float,4>> ambiguous;
};
DepthMap sweepGpu(Size,std::span<const float> reference,std::span<const SweepSource>,
                  float nearZ,float farZ,std::span<const float> prior={},float slantFocal=0,
                  bool collectPeaks=false,float patchFocal=0,bool shadows=false,
                  uint32_t maxDispatchRows=64);
struct StereoView {
    std::array<float,12> warp,back; // Reference to source and source to reference, as in SweepSource.
    std::span<const uint8_t> gray; // zero outside the object
    std::span<const float> inverseDepth; // Of the source itself, for geometric consistency.
};
struct StereoTask {
    Size size;
    std::array<float,4> camera; // fx, fy, cx, cy
    std::span<const uint8_t> reference;
    std::vector<StereoView> views; // 2 to 8
    float nearZ{},farZ{},geometry{}; // Cost of one pixel of geometric disagreement, zero to disable.
    int iterations=3;
    bool warm=false; // Start from the given planes instead of random ones.
};
// Planes: inverse depth at the pixel, its horizontal and vertical derivatives, cost (0 best, 2 none).
using StereoFunction=std::function<void(const StereoTask&,std::span<std::array<float,4>> planes)>;
// Data beyond maxBinding bytes (zero: the device limit) is split between several bindings.
void withStereo(size_t maxPixels,size_t maxViews,const std::function<void(const StereoFunction&)>& batch,
                size_t maxBinding=0);
struct DepthReport {
    Size size;
    std::vector<size_t> sources; // zero-based frame indices
    size_t valid{};
    float nearZ{},farZ{};
};
DepthReport estimateDepth(const Project&,const fs::path& alignment,size_t reference,
                          const fs::path& output,bool useMasks,bool detail=false,bool slanted=false,
                          bool guideDepth=false,bool patchmatch=false,bool shadows=false);
struct DenseReport { size_t maps{},points{}; };
enum class DensePass { all, maps, fusion };
struct StereoOptions {
    uint32_t side=0; // longer side of depth maps, zero: previous algorithm
    size_t sources=8; // neighbours of every photograph, 2 to 8
    int rounds=2; // comparisons with the maps of neighbours
    size_t minViews=3; // photographs behind every point of the cloud
};
DenseReport reconstructDense(const Project&,const fs::path& alignment,const fs::path& output,bool useMasks,
                             bool detail=false,bool slanted=false,bool guideDepth=false,bool patchmatch=false,
                             bool shadows=false,DensePass pass=DensePass::all,Progress progress={},size_t maxPoints=0,const StereoOptions& stereo={});
struct HullReport { size_t input{}, kept{}, untested{}; };
HullReport filterHull(const Project&,const fs::path& alignment,const fs::path& dense,
                      const fs::path& output);
struct VisibilityReport { size_t input{},kept{},unobserved{}; };
VisibilityReport filterVisibility(const Project&,const fs::path& alignment,const fs::path& dense,
                                  const fs::path& output);
}
