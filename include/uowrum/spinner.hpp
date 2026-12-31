#pragma once
#include <array>
#include <cstdint>
#include <memory>

namespace ur {
struct SpinState {
    bool started{},tracking{},full{}; // full: a whole turn is behind
    double angle{}; // radians since the beginning, counterclockwise from above
    double shift{}; // how far the object has moved since the last picture, in widths of the picture
};

// Measures how far an object on a turntable has turned while the phone stands still. The axis is
// vertical. The motionless background is ignored.
class Spinner {
public:
    Spinner();
    ~Spinner();
    // The arguments are those of Tracker::frame.
    SpinState frame(const uint8_t* gray,int width,int height,double focal,const std::array<double,9>& rotation);
private:
    struct Data;
    std::unique_ptr<Data> data;
};
}
