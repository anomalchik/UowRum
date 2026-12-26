#pragma once
#include <uowrum/project.hpp>
#include <uowrum/progress.hpp>
#include <memory>
#include <span>

namespace ur {
// Finds the salient object with a packed ncnn network (tools/pack_model.py).
class Segmenter {
    struct Impl;
    std::unique_ptr<Impl> impl;
public:
    explicit Segmenter(const fs::path& model);
    ~Segmenter();
    std::vector<uint8_t> mask(Size,std::span<const uint8_t> rgb,int orientation=1);
};
// Writes one mask per view into a new directory. Photos stay unchanged.
Project segmentPhotos(Project,const fs::path& output,const fs::path& model,Progress progress={});
}
