#include <uowrum/matching.hpp>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>

namespace {
void require(bool ok,const char* message) {
    if (!ok) throw std::runtime_error(message);
}
}
int main() try {
    using namespace ur;
    require(rootSift({})==Descriptor{},"Zero descriptor");
    require(rootSift({1,3})==Descriptor{128,221},"RootSIFT normalization");
    require(rootSift({10,30})==rootSift({1,3}),"RootSIFT contrast invariance");
    Neighbors nn{{{0,1,20},{0,2,20},{1,0,0},{2,65,100},{3,4,12}},
                 {{0,2,40},{2,0,0},{3,1,100},{4,9,10}}};
    auto matches=mutualMatches(nn);
    require(matches.size()==1 && matches[0].first==0,"Ratio, tie or mutual check");
    Features a{{1200,800},{1200,800},{},{}},b=a;
    std::mt19937 rng(51);
    std::uniform_real_distribution<double> r(0.,1.);
    std::vector<Match> pairs;
    for (uint32_t i=0;i<100;++i) {
        double x=rng()%800+200.,y=rng()%600+100.,z=1.+r(rng)*5;
        a.points.push_back({x,y});
        b.points.push_back({x-140./z,i<80 ? y : y+70+r(rng)*50});
        pairs.push_back({i,i});
    }
    auto verified=verify(a,b,pairs);
    require(verified.supported && !verified.planarOrRotation,"3D geometry");
    require(verified.fundamentalCount>=78 && verified.fundamentalCount<=83,"Outlier removal");
    for (size_t i=0;i<b.points.size();++i)
        b.points[i]={a.points[i].x+17,a.points[i].y-33};
    a.points.push_back(a.points.front());
    b.points.push_back(b.points.front());
    pairs.push_back({100,100});
    verified=verify(a,b,pairs);
    require(verified.matches.size()==100,"Duplicate keypoint orientations counted twice");
    require(verified.planarOrRotation && verified.homographyCount==100,"Plane warning");
    require(!verify(a,b,{}).supported,"No matches");
    const Size size{64,64};
    std::vector<uint8_t> blank(64*64*3,127);
    require(sift(size,blank).points.empty(),"Constant image");
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
