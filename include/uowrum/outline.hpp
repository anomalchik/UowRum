#pragma once
#include <array>
#include <cstdint>
#include <vector>

namespace ur {
using Spot=std::array<float,2>; // shares of the width and of the height
// Border of the object that the user has circled, stroked along or, with a single spot, touched. Three bytes per
// pixel, a few hundred pixels per side are enough. Empty if there is nothing to separate.
std::vector<Spot> outlineObject(const uint8_t* rgb,int width,int height,const std::vector<Spot>& path);
}
