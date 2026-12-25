#pragma once
#include <cstdint>
#include <span>
#include <string>

namespace ur {
struct DeviceInfo {
    std::string name;
    std::string api;
    uint64_t localBytes;
    uint32_t maxStorageBytes;
};
// The byte cap applies to the storage buffer, not to the entire GPU context.
DeviceInfo applyMask(std::span<uint32_t> pixels, bool invert,
                     uint32_t maxBufferBytes=8u*1024*1024);
}
