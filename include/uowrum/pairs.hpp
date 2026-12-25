#pragma once
#include <cstddef>
#include <functional>
#include <optional>

namespace ur {
struct PairOptions {
    std::optional<size_t> window=5; // nullopt: all pairs
    bool closedLoop=false;
};
struct CandidatePair {
    size_t first,second; // zero-based view indices, first < second
    bool crossesSeam;
};
// Emit in increasing sequence distance; return false from the visitor to stop.
size_t visitPairs(size_t viewCount, PairOptions options,
                  const std::function<bool(CandidatePair)>& visit);
}
