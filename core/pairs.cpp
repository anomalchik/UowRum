#include <uowrum/pairs.hpp>
#include <algorithm>
#include <stdexcept>

namespace ur {
size_t visitPairs(size_t n,PairOptions options,const std::function<bool(CandidatePair)>& visit) {
    if (options.window==0) throw std::invalid_argument("Pair window must be positive");
    if (options.closedLoop && !options.window)
        throw std::invalid_argument("Full enumeration already includes the seam");
    if (n<2) return 0;
    const auto limit=std::min(options.window.value_or(n-1),options.closedLoop ? n/2 : n-1);
    size_t count=0;
    for (size_t d=1;d<=limit;++d) {
        for (size_t i=0;i<n-d;++i) {
            ++count;
            if (!visit({i,i+d,false})) return count;
        }
        // An even-length ring's antipodal pairs were already emitted above.
        if (options.closedLoop && d<n-d) {
            for (size_t i=0;i<d;++i) {
                ++count;
                if (!visit({i,n-d+i,true})) return count;
            }
        }
    }
    return count;
}
}
