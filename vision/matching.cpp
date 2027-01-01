#include <uowrum/matching.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cfloat>
#include <climits>
#include <cmath>
#include <cstring>
#include <set>
#include <stdexcept>

namespace ur {
namespace {
constexpr uint32_t maxSide=1600;
constexpr uint32_t thoroughSide=2400;
void initVision() {
    // Callers work on several photographs and pairs at once. Besides, the thread pool
    // of OpenCV can fail during process teardown with LLVM-MinGW.
    static const bool configured=[] { cv::setNumThreads(1); return true; }();
    (void)configured;
}
// OpenCV's robust estimators throw when a degenerate set of matches leaves no model.
// Such a pair is simply unsupported.
template<class F> cv::Mat estimate(F&& find) {
    try { return find(); }
    catch (const cv::Exception&) { return {}; }
}
cv::Point2f workingPoint(const Features& view,uint32_t index) {
    const auto p=view.points.at(index);
    return {float((p.x+0.5)*view.working.width/view.original.width-0.5),
            float((p.y+0.5)*view.working.height/view.original.height-0.5)};
}
// Fitting thresholds are given for 1600 pixel images.
double unit(const Features& view) {
    return std::max(1.,std::max(view.working.width,view.working.height)/double(maxSide));
}
// Take the strongest points of every cell in turn: contrasty grass or gravel
// must not use up the quota of a dim object.
void spread(std::vector<cv::KeyPoint>& keys,cv::Size size,size_t limit) {
    if (keys.size()<=limit) return;
    constexpr int n=24;
    std::vector<std::vector<size_t>> cells(n*n);
    for (size_t i=0;i<keys.size();++i) {
        const int x=std::min(n-1,int(keys[i].pt.x*n/size.width)),y=std::min(n-1,int(keys[i].pt.y*n/size.height));
        cells[y*n+x].push_back(i);
    }
    std::vector<size_t> chosen;
    for (size_t rank=0;chosen.size()<limit;++rank) for (const auto& cell:cells)
        if (rank<cell.size() && chosen.size()<limit) chosen.push_back(cell[rank]);
    std::ranges::sort(chosen);
    std::vector<cv::KeyPoint> kept;
    for (auto i:chosen) kept.push_back(keys[i]);
    keys=std::move(kept);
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
              MatchProfile profile,const SearchOptions& options) {
    initVision();
    const auto count=uint64_t(size.width)*size.height;
    if (!count || count>64000000 || size.width>32768 || size.height>32768 ||
        rgb.size()!=3*count || (!mask.empty() && mask.size()!=count))
        throw std::invalid_argument("Invalid input to SIFT");
    const bool thorough=profile==MatchProfile::thorough;
    const auto side=options.side?options.side:thorough?thoroughSide:maxSide;
    const double scale=std::min(1.,double(side)/std::max(size.width,size.height));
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
    // The Vulkan matcher accepts at most 8192 descriptors.
    const size_t maxFeatures=options.features ? std::min<size_t>(options.features,8192) : thorough ? 8192 : 3000;
    auto detector=cv::SIFT::create(0,3,thorough ? 0.01 : 0.04,10,1.6,CV_8U,true);
    std::vector<cv::KeyPoint> keys;
    detector->detect(small,keys,region);
    std::stable_sort(keys.begin(),keys.end(),[](const auto& a,const auto& b){
        return a.response>b.response;
    });
    if (thorough) spread(keys,small.size(),maxFeatures);
    else if (keys.size()>maxFeatures) keys.resize(maxFeatures);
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
    const double scale=std::max(unit(a),unit(b));
    auto f=estimate([&]{return cv::findFundamentalMat(first,second,cv::USAC_MAGSAC,1.5*scale,0.999,3000,fm);});
    auto h=estimate([&]{return cv::findHomography(first,second,cv::USAC_MAGSAC,3.*scale,hm,3000,0.999);});
    if (f.rows==3 && f.cols==3) std::copy_n(f.ptr<double>(),9,result.epipolar.begin());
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

Verification guide(const Features& a,const Features& b,Verification first) {
    const cv::Matx33d f(first.epipolar.data());
    if (!first.supported || first.planarOrRotation || first.fundamentalCount<30 || first.fundamentalCount*2<first.matches.size() || f==cv::Matx33d::zeros()) return first;
    const double band=2*std::max(unit(a),unit(b));
    const auto positions=[](const Features& v) {
        std::vector<cv::Point2f> p;
        for (uint32_t i=0;i<v.points.size();++i) p.push_back(workingPoint(v,i));
        return p;
    };
    const auto p=positions(a),q=positions(b);
    constexpr size_t block=16;
    std::vector<float> qx,qy;
    for (const auto& at:q) { qx.push_back(at.x);qy.push_back(at.y); }
    struct Best { int index=-1,distance=INT_MAX,next=INT_MAX; };
    std::vector<Best> forward(p.size()),reverse(q.size());
    // Everything found inside the band agrees with the geometry by construction,
    // so appearance has to be stricter than in the first search.
    constexpr int limit=13000;
    constexpr double unique=.55;
    auto offer=[](Best& best,int index,int distance,cv::Point2f at,const std::vector<cv::Point2f>& points,double apart) {
        // Duplicate orientations of one keypoint are not competitors.
        const auto rival=[&](int other){const auto d=points[other]-at;return d.dot(d)>apart*apart;};
        if (distance<best.distance) {
            if (best.index>=0 && rival(best.index)) best.next=best.distance;
            best.index=index;best.distance=distance;
        } else if (distance<best.next && rival(best.index)) best.next=distance;
    };
    for (size_t i=0;i<p.size();++i) {
        const cv::Vec3d line=f*cv::Vec3d(p[i].x,p[i].y,1);
        const double norm=std::hypot(line[0],line[1]);
        if (!(norm>1e-12)) continue;
        const float x=float(line[0]/norm),y=float(line[1]/norm),z=float(line[2]/norm);
        for (size_t from=0;from<q.size();from+=block) {
            const size_t to=std::min(q.size(),from+block);
            // Nearly all points are far from the line: whole blocks of them are passed over at once.
            float nearest=FLT_MAX;
            if (to-from==block) {
                float away[block];
                for (size_t k=0;k<block;++k) away[k]=std::abs(x*qx[from+k]+y*qy[from+k]+z);
                for (size_t w=block/2;w;w/=2) for (size_t k=0;k<w;++k) away[k]=away[k]<away[k+w]?away[k]:away[k+w];
                nearest=away[0];
            } else nearest=0;
            if (nearest>band) continue;
        for (size_t j=from;j<to;++j) {
            if (std::abs(x*q[j].x+y*q[j].y+z)>band) continue;
            const auto* u=a.descriptors[i].data();
            const auto* v=b.descriptors[j].data();
            int distance=0;
            for (int k=0;k<128;++k) { const int d=int(u[k])-int(v[k]);distance+=d*d; }
            if (distance>limit*2) continue;
            offer(forward[i],int(j),distance,q[j],q,band);
            offer(reverse[j],int(i),distance,p[i],p,band);
        }
        }
    }
    std::vector<Match> matches;
    auto good=[&](const Best& n){return n.index>=0 && n.distance<limit && (n.next==INT_MAX || n.distance<unique*n.next);};
    for (size_t i=0;i<forward.size();++i)
        if (good(forward[i]) && good(reverse[forward[i].index]) && size_t(reverse[forward[i].index].index)==i)
            matches.push_back({uint32_t(i),uint32_t(forward[i].index)});
    for (const auto& m:first.matches) if (m.fundamental) matches.push_back({m.first,m.second});
    auto second=verify(a,b,std::move(matches));
    return second.supported && second.fundamentalCount>first.fundamentalCount?second:first;
}
}
