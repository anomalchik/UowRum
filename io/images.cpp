#include <uowrum/io.hpp>
#include "exif.hpp"
#include <stb_image.h>
#include <stb_image_write.h>
#include <algorithm>
#include <atomic>
#include <bit>
#include <cstdio>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <thread>

namespace ur {
namespace {
using File = std::unique_ptr<FILE, decltype(&std::fclose)>;
File open(const fs::path& p) {
#ifdef _WIN32
    File f(_wfopen(p.c_str(),L"rb"),std::fclose);
#else
    File f(std::fopen(p.c_str(),"rb"),std::fclose);
#endif
    if (!f) throw std::runtime_error("Cannot open " + utf8(p));
    return f;
}
Size inspect(const fs::path& p, bool mask) {
    auto f = open(p);
    int w,h,n;
    if (!stbi_info_from_file(f.get(),&w,&h,&n) || w<=0 || h<=0 ||
        uint64_t(w)*h > 64000000 || (mask && (n!=1 || stbi_is_16_bit_from_file(f.get()))))
        throw std::runtime_error("Unsupported image (max 64 MP, masks grayscale 8-bit): " + utf8(p));
    return {uint32_t(w),uint32_t(h)};
}
auto decode(const fs::path& p, Size expected, int channels) {
    auto f = open(p);
    int w,h,n;
    if (inspect(p,channels==1)!=expected) throw std::runtime_error("Image size changed: " + utf8(p));
    std::unique_ptr<stbi_uc,decltype(&stbi_image_free)> data(
        stbi_load_from_file(f.get(),&w,&h,&n,channels),stbi_image_free);
    if (!data || w!=int(expected.width) || h!=int(expected.height))
        throw std::runtime_error("Cannot decode " + utf8(p));
    return data;
}
std::vector<fs::path> entries(const fs::path& dir) {
    std::vector<fs::path> files;
    for (const auto& e : fs::directory_iterator(dir))
        if (e.is_regular_file()) files.push_back(e.path());
    return files;
}
}
Scan scanDirectory(ScanOptions o) {
    o.photos = fs::canonical(o.photos);
    if (o.masks) {
        o.masks = fs::canonical(*o.masks);
        if (fs::equivalent(*o.masks,o.photos)) o.masks.reset();
    }
    return scanPhotos(o,entries(o.photos));
}
Scan scanPhotos(ScanOptions o,const std::vector<fs::path>& files) {
    auto scan = matchFiles(o,files,o.masks ? entries(*o.masks) : files);
    for (auto& v : scan.views) {
        v.size = inspect(v.photo,false);
        try {
            v.metadata=readJpegMetadata(v.photo);
        } catch (const std::runtime_error& e) {
            scan.warnings.push_back(utf8(v.photo.filename())+": "+e.what()+"; ignoring EXIF");
        }
        if (v.mask) {
            try {
                if (inspect(*v.mask,true)!=v.size)
                    throw std::runtime_error("Mask size mismatch: " + utf8(*v.mask));
            } catch (const std::runtime_error& e) {
                scan.warnings.emplace_back(e.what());
                v.mask.reset();
                --scan.matched;
            }
        }
    }
    return scan;
}
namespace {
void rectify(const View& view,std::vector<uint8_t>& pixels,int channels) {
    if (!view.lens) return;
    const auto [w,h]=view.size;
    const auto source=std::move(pixels);
    pixels.assign(source.size(),0);
    std::atomic<uint32_t> next=0;
    auto work=[&] {
        for (uint32_t y;(y=next++)<h;) for (uint32_t x=0;x<w;++x) {
            const auto p=view.lens->distort({double(x),double(y)});
            if (!(p.x>-1 && p.y>-1 && p.x<w && p.y<h)) continue;
            const double u=std::clamp(p.x,0.,w-1.),v=std::clamp(p.y,0.,h-1.);
            const auto a=uint32_t(u),b=uint32_t(v),a1=std::min(a+1,w-1),b1=std::min(b+1,h-1);
            const int fx=int((u-a)*256),fy=int((v-b)*256);
            const auto* p00=&source[(size_t(b)*w+a)*channels];
            const auto* p10=&source[(size_t(b)*w+a1)*channels];
            const auto* p01=&source[(size_t(b1)*w+a)*channels];
            const auto* p11=&source[(size_t(b1)*w+a1)*channels];
            auto* out=&pixels[(size_t(y)*w+x)*channels];
            for (int c=0;c<channels;++c)
                out[c]=uint8_t(((p00[c]*(256-fx)+p10[c]*fx)*(256-fy)+(p01[c]*(256-fx)+p11[c]*fx)*fy+32768)>>16);
        }
    };
    std::vector<std::jthread> workers;
    for (unsigned i=1;i<std::max(1u,std::thread::hardware_concurrency());++i) workers.emplace_back(work);
    work();
}
}
std::vector<uint8_t> loadMask(const View& view) {
    if (!view.mask) throw std::runtime_error("No active mask for "+utf8(view.photo));
    auto mask=decode(*view.mask,view.size,1);
    std::vector<uint8_t> pixels(mask.get(),mask.get()+size_t(view.size.width)*view.size.height);
    rectify(view,pixels,1);
    return pixels;
}
ImageData loadImage(const View& view,bool useMask) {
    ImageData image;
    const size_t n=size_t(view.size.width)*view.size.height;
    {
        auto data=decode(view.photo,view.size,3);
        image.rgb.assign(data.get(),data.get()+3*n);
    }
    rectify(view,image.rgb,3);
    if (useMask) image.mask=loadMask(view);
    return image;
}
std::vector<uint32_t> loadMaskedPixels(const View& view) {
    if (!view.mask) throw std::runtime_error("No active mask for this photograph");
    const auto rgb = decode(view.photo,view.size,3);
    const auto m = decode(*view.mask,view.size,1);
    std::vector<uint32_t> pixels(size_t(view.size.width)*view.size.height);
    const auto transform=view.orientation();
    const auto output=transform.displaySize();
    for (uint32_t y=0;y<view.size.height;++y) {
        for (uint32_t x=0;x<view.size.width;++x) {
            const auto i=size_t(y)*view.size.width+x;
            size_t dst=i;
            if (transform.tag!=1) {
                auto p=transform.toDisplay({double(x),double(y)});
                dst=size_t(p.y)*output.width+size_t(p.x);
            }
            const auto* c=rgb.get()+3*i;
            pixels[dst]=uint32_t(c[0]) | (uint32_t(c[1])<<8) | (uint32_t(c[2])<<16) |
                        (uint32_t(m.get()[i])<<24);
        }
    }
    return pixels;
}
void writePreview(const fs::path& path, Size size, std::span<const uint32_t> pixels) {
    static_assert(std::endian::native==std::endian::little);
    writePng(path,size,{reinterpret_cast<const uint8_t*>(pixels.data()),pixels.size_bytes()},4);
}
void writePng(const fs::path& path,Size size,std::span<const uint8_t> pixels,int channels) {
    if ((channels!=1 && channels!=3 && channels!=4) || !size.width || !size.height ||
        uint64_t(size.width)*size.height>100000000 || pixels.size()!=size_t(size.width)*size.height*channels ||
        path.extension()!=".png")
        throw std::runtime_error("Expected PNG output");
    if (fs::exists(path)) throw std::runtime_error("Output already exists");
    std::ofstream stream(path,std::ios::binary);
    auto write = [](void* ctx,void* bytes,int count){
        static_cast<std::ofstream*>(ctx)->write(static_cast<char*>(bytes),count);
    };
    int ok = stbi_write_png_to_func(write,&stream,int(size.width),int(size.height),channels,
                                    pixels.data(),int(size.width)*channels);
    stream.close();
    if (!ok || !stream) throw std::runtime_error("PNG write failed: " + utf8(path));
}
}
