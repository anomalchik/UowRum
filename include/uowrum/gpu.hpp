#pragma once
#include <cstdint>
#include <span>
#include <string>
#include <array>
#include <vector>

namespace ur {
struct PreviewVertex { float x,y,z; uint32_t rgb; };
constexpr size_t maxMeshFaces=20000000,maxMeshVertices=40000000;
struct PreviewMesh {
    std::vector<PreviewVertex> vertices;
    std::vector<std::array<uint32_t,3>> triangles;
    std::array<double,3> center{};
    double radius=1;
    std::vector<std::array<float,2>> uv;
    std::vector<uint32_t> texture;
    uint32_t side{};
};
// Equal nonzero stamps promise an unchanged mesh, which is then not uploaded again.
std::vector<uint32_t> renderPreview(const PreviewMesh&,uint32_t width,uint32_t height,
                                    float yaw,float pitch,float zoom,bool shaded,bool points,float dx=0,float dy=0,uint64_t stamp=0);
struct DeviceInfo {
    std::string name;
    std::string api;
    uint64_t localBytes;
    uint32_t maxStorageBytes;
};
// The byte cap applies to the storage buffer, not to the entire GPU context.
DeviceInfo applyMask(std::span<uint32_t> pixels, bool invert,
                     uint32_t maxBufferBytes=8u*1024*1024);
}
