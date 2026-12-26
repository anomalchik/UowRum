#include <uowrum/matching.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <set>
#include <stdexcept>

namespace ur {
namespace {
constexpr uint32_t maxSide=1600;
void initVision() {
#if defined(__MINGW32__)
    // LLVM-MinGW: OpenCV's pthread pool can fail during process teardown.
    // Set once before entering OpenCV; Vulkan dispatch is independent.
    static const bool configured=[] { cv::setNumThreads(1); return true; }();
    (void)configured;
#endif
}
cv::Point2f workingPoint(const Features& view,uint32_t index) {
    const auto p=view.points.at(index);
    return {float((p.x+0.5)*view.working.width/view.original.width-0.5),
            float((p.y+0.5)*view.working.height/view.original.height-0.5)};
}
}

Descriptor rootSift(Descriptor d) {
    unsigned sum=0;
    for (auto v : d) sum+=v;
    // Quantize the unit Hellinger embedding for the existing Vulkan L2 kernel.
    if (sum) for (auto& v : d) v=uint8_t(std::lround(255.*std::sqrt(double(v)/sum)));
    return d;
}

Features sift(Size size,std::span<const uint8_t> rgb,std::span<const uint8_t> mask,
              MatchProfile profile,size_t limit) {
    initVision();
    const auto count=uint64_t(size.width)*size.height;
    if (!count || count>64000000 || size.width>32768 || size.height>32768 ||
        rgb.size()!=3*count || (!mask.empty() && mask.size()!=count))
        throw std::invalid_argument("Invalid input to SIFT");
    const double scale=std::min(1.,double(maxSide)/std::max(size.width,size.height));
    const Size target{uint32_t(std::max(1L,std::lround(size.width*scale))),
                      uint32_t(std::max(1L,std::lround(size.height*scale)))};
    Features output{size,target,{},{}};
    if (std::min(target.width,target.height)<16) return output;
    const cv::Size scaled(int(target.width),int(target.height));
    cv::Mat color(int(size.height),int(size.width),CV_8UC3,const_cast<uint8_t*>(rgb.data()));
    cv::Mat gray,small,region;
    cv::cvtColor(color,gray,cv::COLOR_RGB2GRAY);
    cv::resize(gray,small,scaled,0,0,cv::INTER_AREA);
    gray.release();
    if (!mask.empty()) {
        cv::Mat raw(int(size.height),int(size.width),CV_8UC1,const_cast<uint8_t*>(mask.data()));
        cv::resize(raw,region,scaled,0,0,cv::INTER_NEAREST_EXACT);
        cv::threshold(region,region,127,255,cv::THRESH_BINARY);
        if (!cv::countNonZero(region)) return output;
    }
    // Limit after masking so textured backgrounds cannot consume the object's quota.
    const bool thorough=profile==MatchProfile::thorough;
    // The Vulkan matcher accepts at most 8192 descriptors.
    const size_t maxFeatures=limit ? std::min<size_t>(limit,8192) : thorough ? 6000 : 3000;
    auto detector=cv::SIFT::create(0,3,thorough ? 0.025 : 0.04,10,1.6,CV_8U,true);
    std::vector<cv::KeyPoint> keys;
    detector->detect(small,keys,region);
    std::stable_sort(keys.begin(),keys.end(),[](const auto& a,const auto& b){
        return a.response>b.response;
    });
    if (keys.size()>maxFeatures) keys.resize(maxFeatures);
    if (keys.empty()) return output;
    cv::Mat desc;
    detector->compute(small,keys,desc);
    for (size_t i=0;i<keys.size();++i) {
        const auto pt=keys[i].pt;
        const Pixel raw{(pt.x+0.5)*size.width/target.width-0.5,
                        (pt.y+0.5)*size.height/target.height-0.5};
        const auto x=std::lround(raw.x), y=std::lround(raw.y);
        if (x<0 || y<0 || x>=long(size.width) || y>=long(size.height)) continue;
        if (!mask.empty() && mask[size_t(y)*size.width+x]<128) continue;
        output.points.push_back(raw);
        auto& d=output.descriptors.emplace_back();
        std::memcpy(d.data(),desc.ptr(int(i)),d.size());
        if (thorough) d=rootSift(d);
    }
    return output;
}

std::vector<Match> mutualMatches(const Neighbors& nn,double ratio) {
    if (!(ratio>0 && ratio<1)) throw std::invalid_argument("Expected ratio in (0,1)");
    auto good=[&](const Nearest& n){return n.bestSquared<ratio*ratio*n.nextSquared;};
    std::vector<Match> result;
    for (size_t i=0;i<nn.forward.size();++i) {
        const auto& a=nn.forward[i];
        if (!good(a)) continue;
        const auto& b=nn.reverse.at(a.index);
        if (b.index==i && good(b)) result.push_back({uint32_t(i),a.index});
    }
    return result;
}

Verification verify(const Features& a,const Features& b,std::vector<Match> matches) {
    initVision();
    Verification result;
    // SIFT may emit several orientations at the same location. A physical
    // observation gets only one vote in each view, even across descriptors.
    std::set<std::pair<long,long>> usedA,usedB;
    auto key=[](Pixel p) {return std::pair{std::lround(p.x),std::lround(p.y)};};
    for (const auto& m : matches) {
        const auto p=key(a.points.at(m.first)),q=key(b.points.at(m.second));
        if (usedA.contains(p) || usedB.contains(q)) continue;
        usedA.insert(p);
        usedB.insert(q);
        result.matches.push_back({m.first,m.second});
    }
    if (result.matches.size()<8) return result;
    std::vector<cv::Point2f> first,second;
    for (const auto& pair : result.matches) {
        first.push_back(workingPoint(a,pair.first));
        second.push_back(workingPoint(b,pair.second));
    }
    std::vector<uchar> fm,hm;
    auto f=cv::findFundamentalMat(first,second,cv::USAC_MAGSAC,1.5,0.999,3000,fm);
    auto h=cv::findHomography(first,second,cv::USAC_MAGSAC,3.,hm,3000,0.999);
    for (size_t i=0;i<result.matches.size();++i) {
        auto& pair=result.matches[i];
        pair.fundamental=!f.empty() && fm.at(i)!=0;
        pair.homography=!h.empty() && hm.at(i)!=0;
        result.fundamentalCount+=pair.fundamental;
        result.homographyCount+=pair.homography;
    }
    // A homography can explain a planar patch or pure rotation. Do not infer depth.
    result.supported=result.fundamentalCount>=12 && result.fundamentalCount*4>=result.matches.size();
    result.planarOrRotation=result.homographyCount>=12 &&
        result.homographyCount*5>=result.matches.size()*4;
    return result;
}
}
