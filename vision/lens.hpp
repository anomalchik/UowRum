#pragma once
#include "scene.hpp"

namespace ur::sfm {
// Joint refinement of poses, points, focal lengths and radial distortion.
// Observations are photo pixels before correction.
struct LensFit {
    struct Group { double common{},k1{},k2{}; };
    std::vector<Camera> cameras;
    std::vector<V> points;
    std::vector<size_t> group; // Lens of every camera.
    std::vector<Group> groups;
    std::vector<double> offsets; // Log focal length of a view relative to its lens.
    bool valid() const;
    Lens lens(size_t camera) const {
        const auto& g=groups[group[camera]];
        return {cameras[camera].k,g.k1,g.k2};
    }
};
struct LensReport { double before{},after{}; int steps{}; };
double lensCost(const LensFit&,std::span<const Track>,std::vector<double>* errors=nullptr);
LensReport refineLens(LensFit&,std::span<const Track>,size_t anchor,int iterations=18);
}
