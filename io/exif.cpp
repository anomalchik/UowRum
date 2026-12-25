#include "exif.hpp"
#include <algorithm>
#include <cstring>
#include <fstream>
#include <span>
#include <stdexcept>

namespace ur {
namespace {
// Offsets are relative to this one APP1's TIFF header, never to the whole file.
class Tiff {
    std::span<const uint8_t> bytes;
    bool little=false;
    std::span<const uint8_t> slice(size_t pos,size_t count) const {
        if (pos>bytes.size() || count>bytes.size()-pos)
            throw std::runtime_error("Truncated EXIF value");
        return bytes.subspan(pos,count);
    }
    uint16_t u16(size_t pos) const {
        auto b=slice(pos,2);
        return little ? uint16_t(b[0]|b[1]<<8) : uint16_t(b[1]|b[0]<<8);
    }
    uint32_t u32(size_t pos) const {
        const uint32_t a=u16(pos), b=u16(pos+2);
        return little ? a|(b<<16) : b|(a<<16);
    }
    std::string text(size_t entry,uint32_t length) const {
        if (!length || length>1024) return {};
        auto data=slice(length<=4 ? entry+8 : u32(entry+8),length);
        std::string result;
        for (auto c : data) {
            if (!c) break;
            result.push_back(c>=32 && c<=126 ? char(c) : '?');
        }
        while (!result.empty() && result.back()==' ') result.pop_back();
        return result;
    }
    std::optional<double> rational(size_t pos) const {
        const auto numerator=u32(pos),denominator=u32(pos+4);
        if (!numerator || !denominator) return std::nullopt;
        return double(numerator)/denominator;
    }
    size_t directory(size_t offset,bool primary,Metadata& result) const {
        const auto n=u16(offset);
        slice(offset+2,size_t(n)*12);
        size_t exif=0;
        for (size_t i=0;i<n;++i) {
            const auto e=offset+2+i*12;
            const auto tag=u16(e),type=u16(e+2);
            const auto count=u32(e+4);
            if (primary) {
                if (tag==0x010f && type==2) result.make=text(e,count);
                if (tag==0x0110 && type==2) result.model=text(e,count);
                if (tag==0x0112 && type==3 && count==1) {
                    result.orientation=u16(e+8);
                    if (result.orientation<1 || result.orientation>8)
                        throw std::runtime_error("Invalid EXIF orientation");
                }
                if (tag==0x8769 && type==4 && count==1) exif=u32(e+8);
            } else {
                if (tag==0x9003 && type==2) result.captured=text(e,count);
                if (tag==0xa434 && type==2) result.lens=text(e,count);
                if (tag==0x920a && type==5 && count==1) result.focalMm=rational(u32(e+8));
                if (tag==0xa404 && type==5 && count==1) result.digitalZoom=rational(u32(e+8));
                if (tag==0xa405 && type==3 && count==1 && u16(e+8))
                    result.equivalent35Mm=u16(e+8);
            }
        }
        return exif;
    }
public:
    explicit Tiff(std::span<const uint8_t> data): bytes(data) {}
    Metadata read() {
        auto order=u16(0);
        if (order!=0x4949 && order!=0x4d4d) throw std::runtime_error("Invalid EXIF byte order");
        little=order==0x4949;
        if (u16(2)!=42) throw std::runtime_error("Invalid TIFF header");
        Metadata result;
        const auto sub=directory(u32(4),true,result);
        if (sub) directory(sub,false,result);
        return result;
    }
};
}
Metadata readJpegMetadata(const fs::path& path) {
    std::ifstream file(path,std::ios::binary);
    if (!file) throw std::runtime_error("Cannot read metadata");
    if (file.get()!=0xff || file.get()!=0xd8) return {};
    // Stop before compressed pixels. Never decode thumbnails, GPS or maker notes.
    while (file.get()==0xff) {
        int marker;
        do { marker=file.get(); } while (marker==0xff);
        if (marker<0 || marker==0xda || marker==0xd9) break;
        if (marker==1 || (marker>=0xd0 && marker<=0xd8)) continue;
        const int high=file.get(),low=file.get();
        if (high<0 || low<0 || high*256+low<2)
            throw std::runtime_error("Invalid JPEG segment");
        const int length=high*256+low-2;
        if (marker!=0xe1 || length<6) {
            file.seekg(length,std::ios::cur);
            continue;
        }
        std::vector<uint8_t> data(length);
        if (!file.read(reinterpret_cast<char*>(data.data()),length))
            throw std::runtime_error("Truncated JPEG APP1");
        if (std::memcmp(data.data(),"Exif\0\0",6)==0)
            return Tiff(std::span<const uint8_t>(data).subspan(6)).read();
    }
    return {};
}
}
