#pragma once
#include <uowrum/project.hpp>
#include <uowrum/progress.hpp>

namespace ur {
struct MeshOptions {
    std::optional<fs::path> refined;
    double voxel{}; // zero: estimate from depth maps
    double coarseness=1; // multiplies the estimated voxel
    size_t minFaces=500;
    bool adaptive=false;
    bool denoise=false;
    bool photoColors=false;
    bool relief=false;
    bool multiscale=false;
    bool tsdf=false;
    bool poisson=false; // one smooth surface through all points
    bool subject=false; // with poisson: only what the photographs are aimed at, if it is one place
    int holes=1; // with poisson: 0 keep, 1 close small, 2 close all
    size_t maxFaces=0; // zero: no limit
    int refine=0; // photometric refinement: 1 moves vertices, 2 also subdivides faces
    uint32_t refineSide=0; // longer side of photographs for refinement, zero: by level
    int smooth=3; // smoothing passes after refinement
    std::optional<fs::path> tsdfCache;
    std::vector<bool> excluded; // indexed by source PLY vertex, before voxel aggregation
    Progress progress;
};
struct MeshReport {
    size_t vertices{},faces{},components{};
    double voxel{};
    size_t recolored{};
    size_t batches{},reused{};
};
MeshReport reconstructMesh(const Project&,const fs::path& alignment,const fs::path& dense,
                           const fs::path& output,const MeshOptions& options={});
struct TextureReport { size_t faces{},texels{},photographic{},glare{},unchecked{}; };
TextureReport textureMesh(const Project&,const fs::path& alignment,const fs::path& dense,
                          const fs::path& mesh,const fs::path& output,size_t resolution=4096,Progress progress={},bool reduceGlare=false);
}
