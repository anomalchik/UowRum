#pragma once
#include <uowrum/camera.hpp>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace ur {
namespace fs = std::filesystem;
enum class Mode { object, turntable, environment };
struct View {
    fs::path photo;
    std::optional<fs::path> mask;
    Size size;
    Metadata metadata{};
    std::optional<Lens> lens{};
    Orientation orientation() const { return {size,metadata.orientation}; }
};
struct Project {
    Mode mode = Mode::object;
    std::vector<View> views;
};
struct ScanOptions {
    fs::path photos;
    std::optional<fs::path> masks;
    std::string pattern = "{stem}_msk.png";
};
struct Scan {
    std::vector<View> views; // Proposed associations; activation is a separate decision.
    size_t matched{}, unused{};
    std::vector<std::string> warnings;
};
std::string utf8(const fs::path& path);
fs::path pathFromUtf8(const std::string& text);
Scan matchFiles(const ScanOptions&, const std::vector<fs::path>& photos,
                const std::vector<fs::path>& masks);
Project selectPhotos(Scan scan, Mode mode, bool useMasks);
}
