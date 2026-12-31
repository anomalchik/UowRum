#include "lens.hpp"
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
bool fitsMask(const Scene& s,size_t frame,bool retry=false) {
    if (s.masks.empty()) return true;
    const auto& c=s.cameras[frame];
    const auto [w,h]=c.k.size;
    constexpr auto n=Silhouette::side;
    size_t tested=0,bad=0;
    for (const auto& p : s.points) {
        if (p.inliers.size()<(retry ? 3u : 2u)) continue;
        const auto q=c.r*p.xyz+c.t;
        if (q[2]<=0) continue;
        const double x=c.k.fx*q[0]/q[2]+c.k.cx+0.5,y=c.k.fy*q[1]/q[2]+c.k.cy+0.5;
        if (!(x>=0 && x<w && y>=0 && y<h)) continue;
        ++tested;
        bad+=!s.masks[frame].pixels[size_t(y*n/h)*n+size_t(x*n/w)];
    }
    if (tested<100) return !retry || fitsMask(s,frame);
    return bad*100<=(retry ? 10u : 6u)*tested;
}
bool registerFrame(Scene& scene,size_t frame,const std::vector<Ref>& refs,bool retry=false) {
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
    c.active=support>=10 && 2*support>=indices.size() && fitsMask(scene,frame,retry);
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
SparseModel grow(Scene& s,const References& refs,const std::vector<Track>& tracks,bool refineFocal,
                 const std::vector<Edge>& edges,Progress registration,std::span<const size_t> lenses);

// Opposite sides of an object may carry the same labels and look alike: such pairs agree with each
// other, but not with the way around the object. Groups of photographs grow from the strongest
// pairs, and a pair inside a group has to match the turn already known. Returns the wrong pairs.
std::vector<std::array<size_t,2>> lookalikes(std::span<const Pinhole> cameras,const std::vector<Edge>& edges) {
    struct Turn { size_t first,second; M r; double support; };
    std::vector<Turn> turns;
    for (const auto& e:edges) {
        // The turn between views of a plane is ambiguous.
        if (e.links.size()<12 || e.homographySupport*10>=e.links.size()*8) continue;
        const auto& a=cameras[e.first];
        const auto& b=cameras[e.second];
        std::vector<cv::Point2d> x,y;
        for (const auto& link:e.links) {
            x.push_back(normalized(a,link.a.pixel));
            y.push_back(normalized(b,link.b.pixel));
        }
        cv::Mat mask;
        const auto essential=cv::findEssentialMat(x,y,M::eye(),cv::RANSAC,.999,2/std::min(a.fx,b.fx),mask);
        if (essential.rows!=3) continue;
        M r;
        V t;
        const double count=cv::recoverPose(essential,x,y,M::eye(),r,t,mask);
        // The same few labels support many wrong pairs, so one strong pair outweighs a crowd of weak ones.
        if (count>=8) turns.push_back({e.first,e.second,r,count*count*count});
    }
    std::stable_sort(turns.begin(),turns.end(),[](const auto& a,const auto& b){return a.support>b.support;});
    auto angle=[](const M& r){return std::acos(std::clamp((cv::trace(r)-1)/2,-1.,1.))*180/CV_PI;};
    std::vector<size_t> group(cameras.size());
    std::iota(group.begin(),group.end(),size_t(0));
    std::vector<M> world(cameras.size(),M::eye());
    for (const auto& strong:turns) {
        const auto a=group[strong.first],b=group[strong.second];
        if (a==b) continue;
        std::vector<std::pair<M,double>> votes;
        for (const auto& t:turns) {
            if (group[t.first]==a && group[t.second]==b) votes.push_back({world[t.second].t()*t.r*world[t.first],t.support});
            if (group[t.first]==b && group[t.second]==a) votes.push_back({world[t.first].t()*t.r.t()*world[t.second],t.support});
        }
        double most=0;
        M chosen;
        for (const auto& [r,w]:votes) {
            double sum=0;
            for (const auto& [other,support]:votes) if (angle(other*r.t())<12) sum+=support;
            if (sum>most) { most=sum;chosen=r; }
        }
        for (size_t i=0;i<group.size();++i) if (group[i]==b) { world[i]=world[i]*chosen;group[i]=a; }
    }
    std::vector<std::array<size_t,2>> wrong;
    // Turns add up along a series, so only a gross contradiction counts.
    for (const auto& t:turns) if (group[t.first]==group[t.second] &&
        angle(world[t.second]*world[t.first].t()*t.r.t())>40) wrong.push_back({t.first,t.second});
    std::ranges::sort(wrong);
    return wrong;
}
}

SparseModel reconstruct(std::span<const Pinhole> cameras,std::vector<Edge> edges,bool refineFocal,
                        std::span<const Silhouette> masks,Progress progress,std::span<const size_t> lenses) {
    using namespace sfm;
    if (cameras.size()<2 || cameras.size()>500) throw std::invalid_argument("Expected 2 to 500 cameras");
    if (!masks.empty() && masks.size()!=cameras.size()) throw std::invalid_argument("Mask count mismatch");
    if (!lenses.empty() && lenses.size()!=cameras.size()) throw std::invalid_argument("Lens count mismatch");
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
    const auto wrong=lookalikes(cameras,edges);
    std::erase_if(edges,[&](const Edge& e){return std::ranges::binary_search(wrong,std::array{e.first,e.second});});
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
        if (edge.trackOnly || (visited[edge.first] && visited[edge.second])) continue;
        Scene s;
        s.masks=masks;
        for (const auto& k : cameras) s.cameras.push_back({k});
        if (!seed(s,edge)) continue;
        s.points.resize(tracks.size());
        addFrame(s,refs,tracks,s.second);
        if (!fitsMask(s,s.anchor) || !fitsMask(s,s.second)) continue;
        if (std::count_if(s.points.begin(),s.points.end(),[](auto& p){return !p.inliers.empty();})<15)
            continue;
        auto candidate=grow(s,refs,tracks,refineFocal,edges,progress.range(.05,.92),lenses);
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
    best.rejectedPairs.insert(best.rejectedPairs.end(),wrong.begin(),wrong.end());
    std::ranges::sort(best.rejectedPairs);
    return best;
}

namespace {
// A repeated label can support a pairwise fundamental matrix but contradict the
// recovered cameras. Remove such edges before rebuilding transitive tracks.
void rebuild(Scene& s,const std::vector<Edge>& edges,SparseModel& result,bool refineFocal,std::vector<Track>& used) {
    std::vector<Edge> kept;
    std::vector<std::array<size_t,2>> rejected;
    for (const auto& e : edges) {
        const auto& a=s.cameras[e.first];
        const auto& b=s.cameras[e.second];
        if (!a.active || !b.active) continue;
        size_t supported=0;
        for (const auto& link : e.links) {
            const auto u=link.a.pixel,v=link.b.pixel;
            // Nearly parallel rays provide little evidence against an edge.
            if (a.ray(u).dot(b.ray(v))>std::cos(1.5*CV_PI/180.)) {
                ++supported;
                continue;
            }
            auto p=intersect(a,u,b,v);
            if (p && a.error(*p,u)<=1.5*a.limit() && b.error(*p,v)<=1.5*b.limit()) ++supported;
        }
        if (4*supported<e.links.size()) rejected.push_back({e.first,e.second});
        else kept.push_back(e);
    }
    if (rejected.empty()) return;
    auto tracks=buildTracks(kept);
    Scene trial;
    trial.cameras=s.cameras;
    trial.masks=s.masks;
    trial.anchor=s.anchor;
    trial.second=s.second;
    trial.logFocalScale=s.logFocalScale;
    trial.points.resize(tracks.size());
    for (size_t i=0;i<tracks.size();++i) {
        auto& p=trial.points[i];
        for (const auto& o : tracks[i]) {
            extend(trial,p,tracks[i],o.frame);
            if (!p.inliers.empty()) break; // extend already tested all active views.
        }
    }
    auto supported=[&] {
        std::vector<size_t> counts(trial.cameras.size());
        for (const auto& p : trial.points) for (const auto& o : p.inliers) ++counts[o.frame];
        for (size_t i=0;i<counts.size();++i) if (trial.cameras[i].active && counts[i]<10) return false;
        return true;
    };
    if (!supported()) return;
    const auto steps=adjust(trial,12,refineFocal);
    prune(trial);
    if (!supported()) return;
    for (size_t i=0;i<trial.cameras.size();++i)
        if (trial.cameras[i].active && !fitsMask(trial,i,true)) return;
    result.adjustments+=steps;
    result.trackCount=tracks.size();
    result.rejectedPairs=std::move(rejected);
    s=std::move(trial);
    used=std::move(tracks);
}

// Alternate lens refinement with a fresh look at every match: correspondences near
// the photo border and skipped views often fit only after the distortion is known.
void calibrateScene(Scene& s,const std::vector<Track>& raw,std::span<const size_t> lenses,SparseModel& result) {
    LensFit fit;
    fit.group.assign(lenses.begin(),lenses.end());
    fit.groups.resize(*std::ranges::max_element(lenses)+1);
    fit.offsets.resize(s.cameras.size());
    for (int round=0;round<3;++round) {
        fit.cameras=s.cameras;
        fit.points.clear();
        std::vector<Track> observed;
        std::vector<size_t> ids;
        for (size_t i=0;i<s.points.size();++i) {
            const auto& p=s.points[i];
            if (p.inliers.size()<2) continue;
            auto& track=observed.emplace_back();
            for (const auto& o:raw[i])
                if (std::ranges::any_of(p.inliers,[&](auto& q){return q.frame==o.frame;})) track.push_back(o);
            fit.points.push_back(p.xyz);
            ids.push_back(i);
        }
        const auto report=refineLens(fit,observed,s.anchor);
        result.adjustments+=report.steps;
        s.cameras=fit.cameras;
        const double baseline=cv::norm(s.cameras[s.second].center()-s.cameras[s.anchor].center());
        if (!(baseline>1e-8)) throw std::runtime_error("Unstable lens calibration");
        for (auto& c:s.cameras) { c.t/=baseline;c.strict=round?.5:.75; }
        for (size_t i=0;i<ids.size();++i) s.points[ids[i]].xyz=fit.points[i]/baseline;
        auto tracks=raw;
        std::vector<std::vector<Ref>> refs(s.cameras.size());
        for (size_t i=0;i<tracks.size();++i) for (auto& o:tracks[i]) {
            o.pixel=fit.lens(o.frame).correct(o.pixel);
            refs[o.frame].push_back({i,o.pixel});
        }
        for (size_t i=0;i<tracks.size();++i) {
            auto& p=s.points[i];
            if (!p.inliers.empty()) {
                p.inliers.clear();
                for (const auto& o:tracks[i]) {
                    const auto& c=s.cameras[o.frame];
                    if (c.active && c.error(p.xyz,o.pixel)<=c.limit()) p.inliers.push_back(o);
                }
                if (p.inliers.size()<2) p.inliers.clear();
            }
            if (p.inliers.empty() && round<2) for (const auto& o:tracks[i]) {
                extend(s,p,tracks[i],o.frame);
                if (!p.inliers.empty()) break; // extend already tested all active views.
            }
        }
        if (round<2) for (size_t i=0;i<s.cameras.size();++i)
            if (!s.cameras[i].active && registerFrame(s,i,refs[i],true)) addFrame(s,refs,tracks,i);
    }
    // A pose carried by a handful of matches is worse than a missing one.
    std::vector<size_t> support(s.cameras.size());
    for (const auto& p:s.points) for (const auto& o:p.inliers) ++support[o.frame];
    for (size_t i=0;i<support.size();++i)
        if (i!=s.anchor && i!=s.second && support[i]<12) s.cameras[i].active=false;
    for (auto& p:s.points) {
        std::erase_if(p.inliers,[&](auto& o){return !s.cameras[o.frame].active;});
        if (p.inliers.size()<2) p.inliers.clear();
    }
    for (size_t i=0;i<s.cameras.size();++i) result.lenses.push_back(fit.lens(i));
}
SparseModel grow(Scene& s,const References& refs,const std::vector<Track>& tracks,bool refineFocal,
                 const std::vector<Edge>& edges,Progress registration,std::span<const size_t> lenses) {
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
            registration.count(registered,cameras.size());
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
    const bool calibrating=!lenses.empty() && registered>=5;
    if (calibrating) refineFocal=false;
    if (refineFocal && registered>=4) {
        result.adjustments+=adjust(s,20,true);
        prune(s);
    }
    // Revisit skipped poses once with refined intrinsics and multi-view landmarks.
    if (!s.masks.empty() && registered>=4 && registered<cameras.size()) {
        size_t added=0;
        for (size_t i=0;i<cameras.size();++i) {
            if (cameras[i].active || !registerFrame(s,i,refs[i],true)) continue;
            addFrame(s,refs,tracks,i);
            ++added;
        }
        if (added) {
            registered+=added;
            result.adjustments+=adjust(s,10,refineFocal);
            prune(s);
        }
    }
    std::vector<Track> used=tracks;
    if (!s.masks.empty() && registered*5>=cameras.size()*4) rebuild(s,edges,result,refineFocal,used);
    if (calibrating) calibrateScene(s,used,lenses,result);
    result.focalScale=std::exp(s.logFocalScale);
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
