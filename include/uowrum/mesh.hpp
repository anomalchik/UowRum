#pragma once
#include <uowrum/project.hpp>
#include <uowrum/progress.hpp>

namespace ur {
struct MeshOptions {
    std::optional<fs::path> refined;
    double voxel{}; // zero: estimate from depth maps
    size_t minFaces=500;
    bool adaptive=false;
    bool denoise=false;
    bool photoColors=false;
    bool relief=false;
    bool multiscale=false;
    bool tsdf=false;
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
struct TextureReport { size_t faces{},texels{},photographic{}; };
TextureReport textureMesh(const Project&,const fs::path& alignment,const fs::path& dense,
                          const fs::path& mesh,const fs::path& output,size_t resolution=4096,Progress progress={});
}
