#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace ur {
// Units: the distance from the first camera to the chosen spot. Origin: that spot. Z is up.
struct TrackState {
    bool aimed{},tracking{};
    size_t points{};
    std::array<double,3> camera{},target{}; // target: middle of the object
    std::array<double,9> rotation{}; // camera (Z forward, Y down) to world, rows
};

// Follows a motionless object in a video while the phone goes around it. The turn of the phone comes
// from its sensors, positions from the picture.
class Tracker {
public:
    Tracker();
    ~Tracker();
    // Upright grey picture; focal length in widths of the picture; rotation of the phone (X right,
    // Y up, Z towards the user) to the world, rows. aim: the object is now at x, y, shares of the picture.
    TrackState frame(const uint8_t* gray,int width,int height,double focal,const std::array<double,9>& rotation,bool aim,
                     double x=.5,double y=.5);
private:
    struct Data;
    std::unique_ptr<Data> data;
};
}
