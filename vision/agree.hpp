#pragma once
#include "scene.hpp"
#include <opencv2/core.hpp>
#include <functional>
#include <vector>
namespace ur::sfm {
// Depth maps of different photographs are precise on their own but lie slightly apart, and their
// average loses fine relief. Give every map a smooth correction towards the maps around it.
// Maps are loaded one at a time; store() receives the state of a round, commit() ends the round.
struct DepthStore {
    std::function<std::vector<float>(size_t)> load;
    std::function<void(size_t,const std::vector<float>&)> store;
    std::function<void()> commit;
};
void agree(const std::vector<Camera>& cams,const std::vector<std::vector<size_t>>& neighbours,const DepthStore& maps,
           int rounds=6,const std::function<void(double)>& progress={});
// Beside a sharp edge of the subject a blurred background takes over its depth. Such pixels look like
// the far side of the edge, not like the surface they were assigned to: clear them.
void separate(std::vector<float>& depth,const cv::Mat& rgb);
}
