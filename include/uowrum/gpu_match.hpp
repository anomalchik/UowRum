#pragma once
#include <uowrum/matching.hpp>
#include <functional>

namespace ur {
Neighbors nearestGpu(std::span<const Descriptor> a, std::span<const Descriptor> b);
// Synchronous batch: reuse command pool, device, storage and pipeline. Callbacks
// must not submit other Vulkan work through this module while the batch is active.
using MatchFunction=std::function<Neighbors(std::span<const Descriptor>,std::span<const Descriptor>)>;
void withMatcher(const std::function<void(const MatchFunction&)>& batch);
}
