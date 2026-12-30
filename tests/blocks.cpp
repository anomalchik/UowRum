#include <uowrum/gpu.hpp>
#include <iostream>
#include <stdexcept>
#include <vector>

int main() try {
    ur::PreviewMesh mesh;
    for (float z:{-.2f,.2f}) {
        const uint32_t rgb=z<0?255u:0xff0000u;
        mesh.vertices.push_back({-.5f,-.5f,z,rgb});
        mesh.vertices.push_back({0,.5f,z,rgb});
        mesh.vertices.push_back({.5f,-.5f,z,rgb});
    }
    mesh.triangles={{0,1,2},{3,4,5}};
    auto front=ur::renderPreview(mesh,129,127,0,0,1,false,false);
    auto moved=ur::renderPreview(mesh,129,127,0,0,3,false,true,90,90);
    if (!moved[63*129+64]) throw std::runtime_error("Pan must reveal offscreen points");
    auto zoomed=ur::renderPreview(mesh,129,127,0,0,64,false,true,1910,1910);
    if (!zoomed[63*129+64]) throw std::runtime_error("High zoom point preview mismatch");
    if (front[63*129+64]!=0xff0000ff || front[0]) throw std::runtime_error("Incorrect preview depth or bounds");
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
    auto back=ur::renderPreview(mesh,129,127,3.14159265f,0,1,false,false);
    if (back[63*129+64]!=0xffff0000) throw std::runtime_error("Preview failed after Vulkan context switch");
    auto cloud=ur::renderPreview(mesh,129,127,0,0,1,false,true);
    if (cloud[63*129+64] || !cloud[33*129+34]) throw std::runtime_error("Point preview mismatch");
    auto relief=ur::renderPreview(mesh,257,255,0,0,1,true,false);
    if (!(relief[127*257+128]&0xff00)) throw std::runtime_error("Preview shading failed");
    // More triangles than one dispatch dimension can address; only the last one is visible.
    auto large=mesh;
    large.triangles.assign(4300000,{0,0,0});
    large.triangles.back()={3,4,5};
    const auto last=ur::renderPreview(large,129,127,0,0,1,false,false,0,0,1);
    if (last[63*129+64]!=0xffff0000) throw std::runtime_error("Large mesh is drawn incompletely");
    // The same stamp keeps the uploaded mesh, another one replaces it.
    if (ur::renderPreview(large,129,127,0,0,1,false,false,0,0,1)!=last) throw std::runtime_error("Repeated frame differs");
    if (ur::renderPreview(mesh,129,127,0,0,1,false,false,0,0,2)!=front) throw std::runtime_error("Stale preview mesh");
    mesh.triangles[0][1]=42;
    try {
        ur::renderPreview(mesh,129,127,0,0,1,false,false);
        throw std::runtime_error("Bad preview index accepted");
    } catch (const std::invalid_argument&) {}
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
