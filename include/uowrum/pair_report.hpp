#pragma once
#include <uowrum/project.hpp>
#include <uowrum/matching.hpp>
#include <uowrum/pairs.hpp>
#include <uowrum/progress.hpp>

namespace ur {
struct PairReport {
    size_t firstCount,secondCount;
    Verification verification;
};
// Zero-based view indices, new output directory. No writes to the project.
PairReport analyzePair(const Project&,size_t first,size_t second,bool useMasks,
                       const fs::path& output);
struct SeriesReport {
    size_t pairs=0,epipolar=0,planar=0,insufficient=0;
    size_t reused=0; // of the pairs
};
// Results of analyzeSeries with the same masks and search options. Pairs of photographs found there are not compared again.
struct EarlierPairs {
    fs::path directory;
    std::vector<int> index; // for every view its number in the earlier series, -1 for a new one
};
SeriesReport analyzeSeries(const Project&,PairOptions,bool useMasks,const fs::path& output,
                           MatchProfile profile=MatchProfile::standard,Progress progress={},const SearchOptions& search={},
                           const EarlierPairs& earlier={});
}
