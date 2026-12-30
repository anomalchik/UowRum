#pragma once
#include <cstdint>
#include <optional>
#include <string>

namespace ur {
struct Size {
    uint32_t width{}, height{};
    bool operator==(const Size&) const = default;
};
struct Metadata {
    std::string make, model, lens, captured;
    std::optional<double> focalMm, equivalent35Mm, digitalZoom;
    uint16_t orientation=1;
    bool operator==(const Metadata&) const = default;
};
struct Pixel { double x,y; };
struct Point3 { double x,y,z; };

// All calibration and rays stay in the encoded sensor image's coordinates.
// Only presentation transforms include EXIF reflections.
struct Orientation {
    Size raw;
    uint16_t tag;
    Size displaySize() const;
    Pixel toDisplay(Pixel rawPixel) const;
    Pixel toRaw(Pixel displayPixel) const;
};
struct Pinhole {
    Size size;
    double fx,fy,cx,cy;
    Pixel project(Point3 p) const;
    Point3 unproject(Pixel p, double depthZ) const;
    Pinhole resized(Size target) const;
    Pinhole cropped(uint32_t left, uint32_t top, Size target) const;
};
// Radial distortion around the principal point. Every stage after alignment
// works with corrected pixels, photographs are corrected while loading.
struct Lens {
    Pinhole k;
    double k1{},k2{};
    Pixel distort(Pixel corrected) const;
    Pixel correct(Pixel photo) const;
};
std::optional<Pinhole> estimatePinhole(Size raw, const Metadata& metadata);
}
