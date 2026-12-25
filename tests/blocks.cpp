#include <uowrum/gpu.hpp>
#include <iostream>
#include <stdexcept>
#include <vector>

int main() try {
    std::vector<uint32_t> pixels(1025);
    try {
        ur::applyMask(pixels,false,3);
        throw std::runtime_error("Accepted undersized buffer");
    } catch (const std::invalid_argument&) {}

    // Exercise an exact workgroup, an odd byte limit, and a final single pixel.
    for (uint32_t limit : {512u, 519u, 4096u}) {
        for (bool invert : {true,false}) {
            std::vector<uint32_t> reference;
            for (size_t i=0;i<pixels.size();++i) {
                const auto alpha=uint32_t(i%256);
                const auto rgb=uint32_t(i*757u+1);
                pixels[i]=rgb|(alpha<<24);
                const auto opacity=invert ? 255-alpha : alpha;
                reference.push_back(opacity ? rgb|(opacity<<24) : 0);
            }
            ur::applyMask(pixels,invert,limit);
            if (pixels!=reference) throw std::runtime_error("Blocked mask mismatch");
        }
    }
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
