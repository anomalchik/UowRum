#include <uowrum/gpu_match.hpp>
#include <algorithm>
#include <iostream>
#include <random>
#include <stdexcept>

namespace {
using namespace ur;
void compare(const std::vector<Descriptor>& a,const std::vector<Descriptor>& b,
             const std::vector<Nearest>& results) {
    if (results.size()!=a.size()) throw std::runtime_error("Missing nearest neighbors");
    for (size_t i=0;i<a.size();++i) {
        std::vector<std::pair<uint32_t,uint32_t>> costs;
        for (size_t j=0;j<b.size();++j) {
            uint32_t d=0;
            for (size_t k=0;k<a[i].size();++k) {
                int v=int(a[i][k])-int(b[j][k]);
                d+=uint32_t(v*v);
            }
            costs.emplace_back(d,uint32_t(j));
        }
        std::sort(costs.begin(),costs.end());
        if (results[i]!=Nearest{costs[0].second,costs[0].first,costs[1].first})
            throw std::runtime_error("Incorrect GPU index or squared distance");
    }
}
}
int main() try {
    std::mt19937 rng(17);
    for (size_t n : {2u,127u,128u,129u,273u}) {
        std::vector<ur::Descriptor> a(n),b(n+7);
        for (auto* set : {&a,&b}) for (auto& d : *set)
            for (auto& x : d) x=uint8_t(rng());
        a[0].fill(0);
        a[1].fill(255);
        b.back()=b[0]=a[0];
        auto result=ur::nearestGpu(a,b);
        compare(a,b,result.forward);
        compare(b,a,result.reverse);
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
