#pragma once
#include <uowrum/project.hpp>
#include <uowrum/progress.hpp>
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
    bool trackOnly=false;
    bool weak=false; // Too few matches on its own; only helps to join separate groups of views.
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
enum class TableSolver { free, constrained, hybrid };
struct TableReport {
    bool constrained{};
    std::string reason;
    Point3 axis{},pivot{};
    std::vector<double> radians;
    double rotationError{},centreError{},freeError{},fixedError{};
    size_t validationCount{},stationary{};
};
struct SparseModel {
    std::optional<TableReport> table;
    std::vector<std::optional<Pose>> poses;
    std::vector<Landmark> points;
    size_t seedA{},seedB{},seedAttempts{},trackCount{},adjustments{};
    double medianError{},p95Error{};
    double focalScale=1.;
    std::vector<Lens> lenses; // Empty without calibration. Observations are corrected pixels.
    size_t maskWarnings{};
    std::vector<std::array<size_t,2>> rejectedPairs; // Zero-based, automatically rejected.
};
struct AlignOptions {
    std::optional<TableSolver> solver;
    bool refineFocal=false,calibrate=false,checkMasks=false,guideMasks=false;
    std::optional<fs::path> excludePairs;
    bool deferCloud=false;
    Progress progress;
};
struct Silhouette {
    static constexpr size_t side=256;
    std::array<uint8_t,side*side> pixels{};
};
SparseModel reconstruct(std::span<const Pinhole> cameras,std::vector<Edge> edges,bool refineFocal=false,
                        std::span<const Silhouette> masks={},Progress progress={},std::span<const size_t> lenses={});
SparseModel alignProject(const Project&,const fs::path& matches,const fs::path& output,AlignOptions options={});
void buildSparseCloud(const Project&,const fs::path& alignment,Progress progress={},size_t maxPoints=0,size_t minViews=2);
// Views with the lens correction recorded by the alignment.
Project withLenses(Project,const fs::path& alignment);
Project calibrate(const Project&,const fs::path& alignment,const fs::path& output);
Project subtractBackground(Project,const fs::path& output,const std::optional<fs::path>& empty,Progress progress={});
}
