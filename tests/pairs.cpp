#include <uowrum/pairs.hpp>
#include <algorithm>
#include <iostream>
#include <set>
#include <stdexcept>
#include <utility>

int main() try {
    using namespace ur;
    using Pairs=std::set<std::pair<size_t,size_t>>;
    for (size_t n=0;n<=25;++n) {
        for (size_t window=1;window<=n+2;++window) for (bool loop : {true,false}) {
            Pairs actual,expected;
            const auto count=visitPairs(n,{window,loop},[&](CandidatePair p){
                if (p.crossesSeam!=(loop && p.second-p.first>n/2))
                    throw std::runtime_error("Incorrect pair source");
                actual.emplace(p.first,p.second);
                return true;
            });
            for (size_t i=0;i<n;++i) for (size_t j=i+1;j<n;++j) {
                const auto d=j-i;
                if ((loop ? std::min(d,n-d) : d)<=window) expected.emplace(i,j);
            }
            if (actual!=expected || count!=expected.size())
                throw std::runtime_error("Missing or duplicate pairs");
        }
    }
    auto all=[](CandidatePair){return true;};
    if (visitPairs(200,{std::nullopt,false},all)!=19900 || visitPairs(97,{},all)!=470)
        throw std::runtime_error("Pair count mismatch");
    if (visitPairs(1000000,{std::nullopt,false},[](CandidatePair){return false;})!=1)
        throw std::runtime_error("Visitor cancellation failed");
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
