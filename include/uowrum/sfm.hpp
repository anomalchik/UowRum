#pragma once
#include <uowrum/project.hpp>
#include <array>
#include <span>

namespace ur {
struct Observation {
    size_t frame;
    uint32_t feature;
    Pixel pixel;
};
struct Correspondence {
    Observation a,b;
};
struct Edge {
    size_t first,second;
    std::vector<Correspondence> links;
    size_t homographySupport{};
};
using Track=std::vector<Observation>;
std::vector<Track> buildTracks(std::span<const Edge> edges);

struct Pose {
    // World to camera, row-major: X_camera = R * X_world + t.
    std::array<double,9> rotation;
    Point3 translation;
};
struct Landmark {
    Point3 point;
    Track observations;
};
struct SparseModel {
    std::vector<std::optional<Pose>> poses;
    std::vector<Landmark> points;
    size_t seedA{},seedB{},seedAttempts{},trackCount{},adjustments{};
    double medianError{},p95Error{};
    double focalScale=1.;
    size_t maskWarnings{};
};
struct AlignOptions {
    bool refineFocal=false,checkMasks=false;
    std::optional<fs::path> excludePairs;
};
SparseModel reconstruct(std::span<const Pinhole> cameras,std::vector<Edge> edges,bool refineFocal=false);
SparseModel alignProject(const Project&,const fs::path& matches,const fs::path& output,AlignOptions options={});
}
