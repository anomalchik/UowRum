#include <uowrum/depth.hpp>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>

int main() try {
    constexpr unsigned w=127,h=99,n=w*h;
    std::mt19937 rng(4723);
    std::vector<float> ref(n),prior(n,5.f),inverse(n,.2f);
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
    // Phones bind at most 128 MiB at once: data in small windows has to give the same maps.
    auto bytes=[](const std::vector<float>& gray) {
        std::vector<uint8_t> result;
        for (float v:gray) result.push_back(uint8_t(std::max(v,0.f)));
        return result;
    };
    auto stereo=[&](size_t window) {
        std::vector<std::array<float,4>> planes(n);
        std::array<std::vector<uint8_t>,3> grays;
        for (int k=0;k<3;++k) grays[k]=bytes(images[k]);
        const auto reference=bytes(ref);
        ur::withStereo(n,3,[&](const ur::StereoFunction& match) {
            for (float geometry:{0.f,.1f}) {
                ur::StereoTask task{{w,h},{100,100,63,49},reference,{},4,6,geometry,3,geometry>0};
                for (int k=0;k<3;++k) {
                    const float shift=5.f*std::array{7,-7,11}[k];
                    task.views.push_back({{1,0,0,shift,0,1,0,0,0,0,1,0},{1,0,0,-shift,0,1,0,0,0,0,1,0},grays[k],
                                          geometry>0?std::span<const float>(inverse):std::span<const float>{}});
                }
                match(task,planes);
            }
        },window);
        return planes;
    };
    // Compilers round differently and the search is random, so single pixels may settle elsewhere.
    const auto whole=stereo(0),again=stereo(0),windows=stereo(65536);
    size_t found=0,kept=0,close=0,repeated=0;
    for (size_t i=0;i<n;++i) {
        const bool a=std::abs(whole[i][0]-.2f)<.002f,b=std::abs(windows[i][0]-.2f)<.002f;
        found+=a;kept+=b;
        close+=std::abs(whole[i][3]-windows[i][3])<.02f;
        repeated+=whole[i]==again[i];
    }
    std::cout<<"stereo: "<<found<<" correct, "<<kept<<" in windows, equal cost "<<close<<", repeated "<<repeated<<" of "<<n<<'\n';
    if (found<n/4) throw std::runtime_error("Stereo missed the plane");
    if (kept*100<found*99 || close*100<n*97) throw std::runtime_error("Data windows changed the depth map");
    // Bright paper with a faint grain: rounding must not drown it.
    std::vector<uint8_t> paper(n);
    for (auto& v:paper) v=uint8_t(228+rng()%4);
    std::array<std::vector<uint8_t>,3> sheets;
    std::vector<std::array<float,4>> planes(n);
    ur::withStereo(n,3,[&](const ur::StereoFunction& match) {
        ur::StereoTask task{{w,h},{100,100,63,49},paper,{},4,6,0,4};
        for (int k=0;k<3;++k) {
            const int shift=std::array{7,-7,11}[k];
            sheets[k].assign(n,0);
            for (unsigned y=0;y<h;++y) for (int x=12;x<int(w)-12;++x) sheets[k][y*w+x+shift]=paper[y*w+x];
            task.views.push_back({{1,0,0,5.f*shift,0,1,0,0,0,0,1,0},{1,0,0,-5.f*shift,0,1,0,0,0,0,1,0},sheets[k],{}});
        }
        match(task,planes);
    });
    size_t sharp=0;
    for (unsigned y=8;y<h-8;++y) for (unsigned x=24;x<w-24;++x) sharp+=std::abs(planes[y*w+x][0]-.2f)<.002f && planes[y*w+x][3]<.05f;
    std::cout<<"faint grain: "<<sharp<<" of "<<(h-16)*(w-48)<<'\n';
    if (sharp*100<(h-16)*(w-48)*95) throw std::runtime_error("Faint grain is lost");
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
