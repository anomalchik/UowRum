#pragma once
#include "scene.hpp"
#include <opencv2/core.hpp>
#include <algorithm>
#include <deque>
#include <functional>
#include <memory>
#include <vector>
namespace ur::sfm {
// The maps used last stay in memory while they fit: every map is a neighbour of many others.
class RecentMaps {
public:
    using Map=std::shared_ptr<const std::vector<float>>;
    explicit RecentMaps(std::function<std::vector<float>(size_t)> source):load(std::move(source)) {}
    Map get(size_t i) {
        const auto found=std::ranges::find(kept,i,&std::pair<size_t,Map>::first);
        auto entry=found==kept.end()?std::pair{i,std::make_shared<const std::vector<float>>(load(i))}:*found;
        if (found==kept.end()) bytes+=entry.second->size()*sizeof(float);
        else kept.erase(found);
        kept.push_back(entry);
        while (bytes>(size_t(384)<<20) && kept.size()>1) {
            bytes-=kept.front().second->size()*sizeof(float);
            kept.pop_front();
        }
        return entry.second;
    }
    void clear() { kept.clear();bytes=0; }
private:
    std::function<std::vector<float>(size_t)> load;
    std::deque<std::pair<size_t,Map>> kept;
    size_t bytes=0;
};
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
