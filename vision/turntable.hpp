#pragma once
#include <uowrum/sfm.hpp>
namespace ur {
SparseModel alignTable(std::span<const Pinhole>,std::vector<Edge>,bool,
                       std::span<const Silhouette>,TableSolver,Progress progress={},std::span<const size_t> lenses={});
}
