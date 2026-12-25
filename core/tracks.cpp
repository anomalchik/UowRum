#include <uowrum/sfm.hpp>
#include <algorithm>
#include <map>
#include <numeric>
#include <stdexcept>

namespace ur {
std::vector<Track> buildTracks(std::span<const Edge> edges) {
    // Strong pairs get first choice. Join components only if their frame sets
    // are disjoint: a landmark must not have two observations in one camera.
    std::vector<size_t> order(edges.size());
    std::iota(order.begin(),order.end(),0);
    std::stable_sort(order.begin(),order.end(),[&](size_t a,size_t b){
        return edges[a].links.size()>edges[b].links.size();
    });
    std::map<std::pair<size_t,uint32_t>,size_t> ids;
    std::vector<size_t> parent;
    std::vector<Track> tracks;
    auto find=[&](const Observation& o) {
        auto [it,added]=ids.emplace(std::pair{o.frame,o.feature},tracks.size());
        if (added) {
            parent.push_back(tracks.size());
            tracks.push_back({o});
        }
        auto i=it->second;
        while (i!=parent[i]) {
            parent[i]=parent[parent[i]];
            i=parent[i];
        }
        return i;
    };
    for (auto k : order) for (const auto& link : edges[k].links) {
        auto i=find(link.a),j=find(link.b);
        if (i==j) continue;
        if (tracks[i].size()<tracks[j].size()) std::swap(i,j);
        auto& a=tracks[i];
        auto& b=tracks[j];
        bool conflict=false;
        for (const auto& x : a) for (const auto& y : b)
            if (x.frame==y.frame) conflict=true;
        if (conflict) continue;
        parent[j]=i;
        a.insert(a.end(),b.begin(),b.end());
        b.clear();
    }
    std::erase_if(tracks,[](const Track& t){return t.size()<2;});
    return tracks;
}
}
