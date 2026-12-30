#pragma once
#include <uowrum/camera.hpp>
#include <array>
#include <span>
#include <vector>

namespace ur {
using Descriptor = std::array<uint8_t,128>;
struct Features {
    Size original;
    Size working;
    std::vector<Pixel> points; // Pixel centers in raw image space.
    std::vector<Descriptor> descriptors;
};
struct Nearest {
    uint32_t index, bestSquared, nextSquared;
    bool operator==(const Nearest&) const = default;
};
struct Neighbors {
    std::vector<Nearest> forward, reverse;
};
struct Match {
    uint32_t first, second;
    bool fundamental=false, homography=false;
};
struct Verification {
    std::vector<Match> matches;
    size_t fundamentalCount=0, homographyCount=0;
    bool supported=false, planarOrRotation=false;
    std::array<double,9> epipolar{}; // Row-major F between working images, zero if unknown.
};

enum class MatchProfile { standard, thorough };
// Zeros keep the values of the profile.
struct SearchOptions {
    size_t features=0; // per photograph, at most 8192
    uint32_t side=0; // longer side of the searched image
    double ratio=0; // best to second best distance
    bool guided=true; // thorough only
};
Descriptor rootSift(Descriptor);
Features sift(Size size, std::span<const uint8_t> rgb, std::span<const uint8_t> mask={},
              MatchProfile profile=MatchProfile::standard, const SearchOptions& options={});
std::vector<Match> mutualMatches(const Neighbors&, double ratio=0.78);
Verification verify(const Features& a, const Features& b, std::vector<Match> matches);
// Second search of a supported pair along its epipolar lines, where the ratio
// test no longer has to reject lookalikes from the rest of the photograph.
Verification guide(const Features& a, const Features& b, Verification first);
}
