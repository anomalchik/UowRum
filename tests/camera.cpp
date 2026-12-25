#include <uowrum/camera.hpp>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void check(bool valid,const char* message) {
    if (!valid) throw std::runtime_error(message);
}
void close(double value,double expected) {
    check(std::abs(value-expected)<1e-9,"Incorrect coordinate");
}
template<class F> void invalid(F f) {
    try { f(); } catch (const std::invalid_argument&) { return; }
    throw std::runtime_error("Expected invalid_argument");
}
}

int main() try {
    using namespace ur;
    for (uint16_t tag=1;tag<=8;++tag) {
        const Orientation o{{19,11},tag};
        const Size expected=tag>=5 ? Size{11,19} : Size{19,11};
        check(o.displaySize()==expected,"Orientation size");
        for (double x : {0.,2.25,18.}) for (double y : {0.,6.75,10.}) {
            const auto display=o.toDisplay({x,y});
            check(display.x>=0 && display.x<expected.width &&
                  display.y>=0 && display.y<expected.height,"Out of bounds");
            const auto raw=o.toRaw(display);
            close(raw.x,x);
            close(raw.y,y);
        }
    }
    invalid([]{Orientation{{3,4},9}.displaySize();});
    Metadata m;
    m.focalMm=5.59;
    check(!estimatePinhole({3600,2400},m),"Physical focal length alone is insufficient");
    m.equivalent35Mm=24;
    m.digitalZoom=1.5;
    const auto k=estimatePinhole({3600,2400},m).value();
    close(k.fx,2400);
    close(k.fy,2400);
    close(k.cx,1799.5);
    close(k.cy,1199.5);
    const auto q=k.cropped(100,200,{3000,2000}).resized({1500,500});
    close(q.cx,849.5);
    close(q.cy,249.5);
    close(q.fx,1200);
    close(q.fy,600);
    const auto pixel=q.project({1,-1,4});
    close(pixel.x,1149.5);
    close(pixel.y,99.5);
    const auto p=q.unproject(pixel,4);
    close(p.x,1);
    close(p.y,-1);
    close(p.z,4);
    invalid([&]{k.project({0,0,-1});});
    invalid([&]{k.unproject({0,0},0);});
    invalid([&]{k.project({std::numeric_limits<double>::quiet_NaN(),0,1});});
    invalid([&]{k.resized({0,800});});
    invalid([&]{k.cropped(1,1,{UINT32_MAX,2});});
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
