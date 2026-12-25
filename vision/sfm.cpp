#include "scene.hpp"
#include <algorithm>
#include <numeric>
#include <stdexcept>

namespace ur {
namespace {
using namespace sfm;
cv::Point2d normalized(const Pinhole& k,Pixel p) {
    return {(p.x-k.cx)/k.fx,(p.y-k.cy)/k.fy};
}

bool seed(Scene& s,const Edge& edge) {
    if (edge.links.size()<16 || edge.homographySupport*10>=edge.links.size()*9) return false;
    auto& a=s.cameras[edge.first];
    auto& b=s.cameras[edge.second];
    std::vector<cv::Point2d> x,y;
    for (const auto& link : edge.links) {
        x.push_back(normalized(a.k,link.a.pixel));
        y.push_back(normalized(b.k,link.b.pixel));
    }
    const double tolerance=0.6*std::max(a.limit()/a.k.fx,b.limit()/b.k.fx);
    cv::Mat mask;
    // A dominant homography is not a reliable initial stereo baseline.
    cv::findHomography(x,y,cv::RANSAC,2*tolerance,mask);
    if (!mask.empty() && cv::countNonZero(mask)*10>=int(x.size())*9) return false;
    auto e=cv::findEssentialMat(x,y,M::eye(),cv::RANSAC,0.999,tolerance,mask);
    if (e.empty()) return false;
    const auto count=cv::recoverPose(e,x,y,M::eye(),b.r,b.t,mask);
    if (count<15 || count*3<int(x.size())) return false;
    int parallax=0;
    for (size_t i=0;i<x.size();++i) if (mask.at<uchar>(int(i))) {
        const auto& pair=edge.links[i];
        if (a.ray(pair.a.pixel).dot(b.ray(pair.b.pixel))<std::cos(2.*CV_PI/180.)) ++parallax;
    }
    if (parallax*2<count) return false;
    s.anchor=edge.first;
    s.second=edge.second;
    a.active=b.active=true;
    return true;
}

// Midpoint of the shortest segment between two rays. Reject almost parallel
// rays and intersections behind either camera.
std::optional<V> intersect(const Camera& a,Pixel u,const Camera& b,Pixel v) {
    const auto x=a.ray(u),y=b.ray(v);
    const auto dot=x.dot(y);
    if (std::abs(dot)>std::cos(1.5*CV_PI/180.)) return {};
    const V shift=b.center()-a.center();
    const double t=(x.dot(shift)-dot*y.dot(shift))/(1.-dot*dot);
    const double r=dot*t-y.dot(shift);
    if (t<=0 || r<=0) return {};
    return (a.center()+x*t+b.center()+y*r)*0.5;
}

void extend(Scene& s,MapPoint& point,const Track& track,size_t frame) {
    const auto it=std::find_if(track.begin(),track.end(),[&](auto& o){return o.frame==frame;});
    if (it==track.end()) return;
    const auto& c=s.cameras[frame];
    if (!point.inliers.empty() && c.error(point.xyz,it->pixel)<c.limit()) {
        point.inliers.push_back(*it);
        return;
    }
    // Reconsider a bad two-view hypothesis when a third view arrives.
    for (const auto& other : track) {
        const auto& d=s.cameras[other.frame];
        if (!d.active || other.frame==frame) continue;
        auto x=intersect(c,it->pixel,d,other.pixel);
        if (!x || c.error(*x,it->pixel)>c.limit() || d.error(*x,other.pixel)>d.limit()) continue;
        Track good;
        for (const auto& o : track) {
            const auto& view=s.cameras[o.frame];
            if (view.active && view.error(*x,o.pixel)<=view.limit()) good.push_back(o);
        }
        if (good.size()>point.inliers.size()) point={*x,std::move(good)};
    }
}

struct Ref {size_t track; Pixel pixel;};
bool registerFrame(Scene& scene,size_t frame,const std::vector<Ref>& refs) {
    std::vector<cv::Point3d> points;
    std::vector<cv::Point2d> pixels;
    for (const auto& ref : refs) {
        const auto& point=scene.points[ref.track];
        if (point.inliers.empty()) continue;
        points.emplace_back(point.xyz);
        pixels.emplace_back(ref.pixel.x,ref.pixel.y);
    }
    if (points.size()<10) return false;
    auto& c=scene.cameras[frame];
    const M k(c.k.fx,0,c.k.cx,0,c.k.fy,c.k.cy,0,0,1);
    V rot,trans;
    std::vector<int> indices;
    if (!cv::solvePnPRansac(points,pixels,k,cv::noArray(),rot,trans,false,500,
                            float(c.limit()*1.5),0.999,indices,cv::SOLVEPNP_EPNP) ||
        indices.size()<10 || indices.size()*4<points.size()) return false;
    std::vector<cv::Point3d> good3;
    std::vector<cv::Point2d> good2;
    for (auto i : indices) {
        good3.push_back(points[i]);
        good2.push_back(pixels[i]);
    }
    cv::solvePnPRefineLM(good3,good2,k,cv::noArray(),rot,trans);
    cv::Rodrigues(rot,c.r);
    c.t=trans;
    size_t support=0;
    for (size_t i=0;i<good3.size();++i)
        support+=c.error(V(good3[i]),{good2[i].x,good2[i].y})<c.limit();
    c.active=support>=10 && 2*support>=indices.size();
    return c.active;
}

void prune(Scene& s) {
    for (auto& p : s.points) {
        std::erase_if(p.inliers,[&](const Observation& o){
            auto& c=s.cameras[o.frame];
            return !(c.error(p.xyz,o.pixel)<=c.limit());
        });
        if (p.inliers.size()<2) p.inliers.clear();
    }
}
using References=std::vector<std::vector<Ref>>;
void addFrame(Scene& s,const References& refs,const std::vector<Track>& tracks,size_t frame) {
    for (const auto& ref : refs[frame]) extend(s,s.points[ref.track],tracks[ref.track],frame);
}
SparseModel grow(Scene& s,const References& refs,const std::vector<Track>& tracks,bool refineFocal);
}

SparseModel reconstruct(std::span<const Pinhole> cameras,std::vector<Edge> edges,bool refineFocal) {
    using namespace sfm;
    if (cameras.size()<2 || cameras.size()>500) throw std::invalid_argument("Expected 2 to 500 cameras");
#ifdef __MINGW32__
    cv::setNumThreads(1);
#endif
    for (const auto& k : cameras) k.project({0,0,1});
    for (const auto& edge : edges) {
        if (edge.first>=edge.second || edge.second>=cameras.size())
            throw std::invalid_argument("Invalid pair index");
        for (const auto& link : edge.links)
            if (link.a.frame!=edge.first || link.b.frame!=edge.second)
                throw std::invalid_argument("Observation frame mismatch");
    }
    const auto tracks=buildTracks(edges);
    References refs(cameras.size());
    for (size_t i=0;i<tracks.size();++i) for (const auto& o : tracks[i])
        refs[o.frame].push_back({i,o.pixel});
    auto priority=[](const Edge& e){
        return e.links.size()-std::min(e.homographySupport,e.links.size());
    };
    std::stable_sort(edges.begin(),edges.end(),[&](const auto& a,const auto& b){
        return priority(a)>priority(b);
    });
    SparseModel best;
    size_t coverage=0,attempts=0;
    std::vector<bool> visited(cameras.size());
    for (const auto& edge : edges) {
        if (visited[edge.first] && visited[edge.second]) continue;
        Scene s;
        for (const auto& k : cameras) s.cameras.push_back({k});
        if (!seed(s,edge)) continue;
        s.points.resize(tracks.size());
        addFrame(s,refs,tracks,s.second);
        if (std::count_if(s.points.begin(),s.points.end(),[](auto& p){return !p.inliers.empty();})<15)
            continue;
        auto candidate=grow(s,refs,tracks,refineFocal);
        size_t count=0;
        for (size_t i=0;i<cameras.size();++i) if (candidate.poses[i]) {
            visited[i]=true;
            ++count;
        }
        if (count>coverage || (count==coverage && candidate.points.size()>best.points.size())) {
            coverage=count;
            best=std::move(candidate);
        }
        // Bound repeated BA on fragmented input; independent maps have unrelated scales.
        if (++attempts>=4 || coverage*5>=cameras.size()*4) break;
    }
    if (!coverage) throw std::runtime_error("No reliable seed: insufficient parallax or overlap");
    best.seedAttempts=attempts;
    return best;
}

namespace {
SparseModel grow(Scene& s,const References& refs,const std::vector<Track>& tracks,bool refineFocal) {
    const auto& cameras=s.cameras;
    SparseModel result;
    result.seedA=s.anchor;
    result.seedB=s.second;
    result.trackCount=tracks.size();
    result.adjustments=adjust(s,10);
    size_t registered=2;
    bool pending=false;
    while (registered<cameras.size()) {
        std::vector<std::pair<size_t,size_t>> candidates;
        for (size_t i=0;i<cameras.size();++i) if (!s.cameras[i].active) {
            size_t count=0;
            for (auto& ref : refs[i]) count+=!s.points[ref.track].inliers.empty();
            if (count>=10) candidates.emplace_back(count,i);
        }
        std::sort(candidates.rbegin(),candidates.rend());
        bool progress=false;
        for (auto [count,frame] : candidates) {
            if (!registerFrame(s,frame,refs[frame])) continue;
            addFrame(s,refs,tracks,frame);
            ++registered;
            pending=progress=true;
            break;
        }
        if (!progress && !pending) break;
        if (!progress || registered<8 || registered%6==0) {
            result.adjustments+=adjust(s,5);
            prune(s);
            pending=false;
        }
    }
    result.adjustments+=adjust(s,12);
    prune(s);
    if (refineFocal && registered>=4) {
        result.adjustments+=adjust(s,20,true);
        result.focalScale=std::exp(s.logFocalScale);
        prune(s);
    }
    std::vector<double> errors;
    result.poses.resize(cameras.size());
    for (size_t i=0;i<s.cameras.size();++i) {
        auto& c=s.cameras[i];
        if (!c.active) continue;
        Pose pose{{},{c.t[0],c.t[1],c.t[2]}};
        std::copy_n(c.r.val,9,pose.rotation.begin());
        result.poses[i]=pose;
    }
    for (auto& p : s.points) if (p.inliers.size()>=2) {
        for (const auto& o : p.inliers) errors.push_back(s.cameras[o.frame].error(p.xyz,o.pixel));
        result.points.push_back({{p.xyz[0],p.xyz[1],p.xyz[2]},std::move(p.inliers)});
    }
    if (errors.empty()) throw std::runtime_error("No stable landmarks");
    std::sort(errors.begin(),errors.end());
    result.medianError=errors[errors.size()/2];
    result.p95Error=errors[(errors.size()-1)*95/100];
    return result;
}
}
}
