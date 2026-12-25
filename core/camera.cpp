#include <uowrum/camera.hpp>
#include <cmath>
#include <stdexcept>

namespace ur {
namespace {
void checkSize(Size s) {
    if (!s.width || !s.height) throw std::invalid_argument("Empty image");
}
void checkCamera(const Pinhole& k) {
    checkSize(k.size);
    if (!std::isfinite(k.fx) || !std::isfinite(k.fy) || k.fx<=0 || k.fy<=0 ||
        !std::isfinite(k.cx) || !std::isfinite(k.cy))
        throw std::invalid_argument("Invalid camera intrinsics");
}
}
Size Orientation::displaySize() const {
    checkSize(raw);
    if (tag<1 || tag>8) throw std::invalid_argument("Invalid EXIF orientation");
    return tag>=5 ? Size{raw.height,raw.width} : raw;
}
Pixel Orientation::toDisplay(Pixel p) const {
    const auto s=displaySize();
    if (tag>=5) std::swap(p.x,p.y);
    if (tag==2 || tag==3 || tag==6 || tag==7) p.x=s.width-1-p.x;
    if (tag==3 || tag==4 || tag==7 || tag==8) p.y=s.height-1-p.y;
    return p;
}
Pixel Orientation::toRaw(Pixel p) const {
    const uint16_t inverse=tag==6 ? 8 : tag==8 ? 6 : tag;
    return Orientation{displaySize(),inverse}.toDisplay(p);
}
Pixel Pinhole::project(Point3 p) const {
    checkCamera(*this);
    if (!(p.z>0) || !std::isfinite(p.z) || !std::isfinite(p.x) || !std::isfinite(p.y))
        throw std::invalid_argument("Expected finite point in front of camera");
    return {fx*(p.x/p.z)+cx,fy*(p.y/p.z)+cy};
}
Point3 Pinhole::unproject(Pixel p,double z) const {
    checkCamera(*this);
    if (!(z>0) || !std::isfinite(z) || !std::isfinite(p.x) || !std::isfinite(p.y))
        throw std::invalid_argument("Invalid pixel or depth");
    return {(p.x-cx)*z/fx,(p.y-cy)*z/fy,z};
}
Pinhole Pinhole::resized(Size target) const {
    checkCamera(*this);
    checkSize(target);
    const double sx=double(target.width)/size.width, sy=double(target.height)/size.height;
    return {target,fx*sx,fy*sy,(cx+0.5)*sx-0.5,(cy+0.5)*sy-0.5};
}
Pinhole Pinhole::cropped(uint32_t left,uint32_t top,Size target) const {
    checkCamera(*this);
    checkSize(target);
    if (left>=size.width || top>=size.height ||
        target.width>size.width-left || target.height>size.height-top)
        throw std::invalid_argument("Crop exceeds image");
    return {target,fx,fy,cx-left,cy-top};
}
std::optional<Pinhole> estimatePinhole(Size raw,const Metadata& metadata) {
    checkSize(raw);
    if (!metadata.equivalent35Mm) return std::nullopt;
    // Diagonal angle of view of a 36 x 24 mm frame, square pixels.
    const double f=*metadata.equivalent35Mm*std::hypot(double(raw.width),double(raw.height))/
                   std::hypot(36.,24.);
    if (!std::isfinite(f) || f<=0) return std::nullopt;
    return Pinhole{raw,f,f,(raw.width-1)*0.5,(raw.height-1)*0.5};
}
}
