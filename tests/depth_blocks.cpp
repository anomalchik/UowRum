#include <uowrum/depth.hpp>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>

int main() try {
    constexpr unsigned w=127,h=99,n=w*h;
    std::mt19937 rng(4723);
    std::vector<float> ref(n),prior(n,5.f);
    for (auto& v:ref) v=float(12+rng()%44);
    std::array<std::vector<float>,3> images;
    std::array<ur::SweepSource,3> src;
    for (int k=0;k<3;++k) {
        const int shift=std::array{7,-7,11}[k];
        auto& image=images[k];
        image.assign(n,-1);
        for (unsigned y=0;y<h;++y) for (int x=12;x<int(w)-12;++x) {
            // At Z=5 the matching ray lies at x+shift. One view is
            // occluded throughout, a second across a dispatch boundary.
            if (k==0 || (k==1 && y>=44 && y<78)) continue;
            image[y*w+x+shift]=ref[y*w+x];
        }
        src[k]={{1,0,0,5.f*shift,0,1,0,0,0,0,1,0},image};
    }
    for (bool detail:{false,true}) {
        auto run=[&](unsigned rows) {
            const auto init=detail?std::span<const float>(prior):std::span<const float>{};
            return ur::sweepGpu({w,h},ref,src,4,6,init,110,true,110,true,rows);
        };
        auto base=run(64);
        for (auto rows:{8u,24u}) {
            auto other=run(rows);
            if (base.z!=other.z || base.confidence!=other.confidence || base.ambiguous!=other.ambiguous)
                throw std::runtime_error("Changing dispatch height changed depth results");
        }
        for (unsigned y=8;y<91;++y) {
            int good=0;
            for (unsigned x=32;x<95;++x) {
                float z=base.z[y*w+x];
                if (y>=44 && y<78 && z!=0)
                    throw std::runtime_error("Depth accepted with only one visible neighbour");
                good+=std::abs(z-5)<.04f;
            }
            if ((y<36 || y>=85) && good<60)
                throw std::runtime_error("Missing plane at dispatch boundary");
        }
        for (unsigned bad:{0u,7u,9u}) {
            try { run(bad); throw std::runtime_error("Invalid row limit accepted"); }
            catch (const std::invalid_argument&) {}
        }
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
