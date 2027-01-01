#pragma once
#include <uowrum/project.hpp>
#include <span>

namespace ur {
Scan scanDirectory(ScanOptions options);
Scan scanPhotos(ScanOptions options,const std::vector<fs::path>& photos);
// Photographs and masks of a project as a MessagePack document, paths relative to root where possible.
std::vector<uint8_t> encodeProject(const Project&,const fs::path& root={});
Project decodeProject(std::span<const uint8_t> document,const fs::path& root,bool allowEmpty=false);
struct ImageData {
    std::vector<uint8_t> rgb,mask;
};
ImageData loadImage(const View&,bool useMask);
std::vector<uint8_t> loadMask(const View&);
std::vector<uint32_t> loadMaskedPixels(const View&);
void writePreview(const fs::path&, Size, std::span<const uint32_t>);
void writePng(const fs::path&, Size, std::span<const uint8_t>, int channels);
}
