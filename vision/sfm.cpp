#include "lens.hpp"
#include <algorithm>
#include <numeric>
#include <random>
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
References references(const std::vector<Track>& tracks,size_t cameras) {
    References refs(cameras);
    for (size_t i=0;i<tracks.size();++i) for (const auto& o:tracks[i]) refs[o.frame].push_back({i,o.pixel});
    return refs;
}
void grow(Scene& s,const References& refs,const std::vector<Track>& tracks,SparseModel& result,Progress registration);
SparseModel finish(Scene& s,std::vector<Track> tracks,SparseModel result,bool refineFocal,const std::vector<Edge>& edges,
                   std::span<const size_t> lenses);

// Opposite sides of an object may carry the same labels and look alike: such pairs agree with each
// other, but not with the way around the object. Groups of photographs grow from the strongest
// pairs, and a pair inside a group has to match the turn already known. Returns the wrong pairs.
std::vector<std::array<size_t,2>> lookalikes(std::span<const Pinhole> cameras,const std::vector<Edge>& edges) {
    struct Turn { size_t first,second; M r; double support; };
    struct Flat { size_t first,second; std::vector<cv::Mat> r; };
    std::vector<Turn> turns;
    std::vector<Flat> flats;
    for (const auto& e:edges) {
        if (e.links.size()<12) continue;
        const auto& a=cameras[e.first];
        const auto& b=cameras[e.second];
        std::vector<cv::Point2d> x,y;
        for (const auto& link:e.links) {
            x.push_back(normalized(a,link.a.pixel));
            y.push_back(normalized(b,link.b.pixel));
        }
        cv::Mat mask;
        // The turn between views of a plane is ambiguous: such pairs do not build groups, but all
        // their possible turns can still contradict one.
        if (e.homographySupport*10>=e.links.size()*8) {
            const auto h=cv::findHomography(x,y,cv::RANSAC,3/std::min(a.fx,b.fx));
            if (h.empty()) continue;
            Flat flat{e.first,e.second,{}};
            std::vector<cv::Mat> t,n;
            cv::decomposeHomographyMat(h,M::eye(),flat.r,t,n);
            if (!flat.r.empty()) flats.push_back(std::move(flat));
            continue;
        }
        const auto essential=cv::findEssentialMat(x,y,M::eye(),cv::RANSAC,.999,2/std::min(a.fx,b.fx),mask);
        if (essential.rows!=3) continue;
        M r;
        V t;
        const double count=cv::recoverPose(essential,x,y,M::eye(),r,t,mask);
        // The same few labels support many wrong pairs, so one strong pair outweighs a crowd of weak ones.
        // A label is flat: matches off its plane show that the pair sees the object itself.
        const double solid=count*(1-double(e.homographySupport)/double(e.links.size()));
        if (count>=8) turns.push_back({e.first,e.second,r,solid*solid*solid});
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
    for (const auto& f:flats) if (group[f.first]==group[f.second] &&
        std::ranges::all_of(f.r,[&](const cv::Mat& r){return angle(world[f.second]*world[f.first].t()*M(r).t())>40;}))
        wrong.push_back({f.first,f.second});
    std::ranges::sort(wrong);
    return wrong;
}

// Two groups of views without a single reliable pair between them can still share dozens of right
// matches, scattered over many weak pairs. One similarity has to explain all of them at once.
struct Joint { M turn; double scale; V shift; };
std::optional<Joint> joint(const Scene& a,const Scene& b,const std::vector<Edge>& links) {
    struct Ray { V u,v,from,to; double f; size_t pair; };
    struct Bridge { size_t a,b,begin,end; std::vector<cv::Point2d> x,y; };
    std::vector<Ray> rays;
    std::vector<Bridge> bridges;
    for (const auto& e:links) {
        const bool straight=a.cameras[e.first].active && b.cameras[e.second].active;
        if (!straight && !(a.cameras[e.second].active && b.cameras[e.first].active)) continue;
        const auto i=straight?e.first:e.second,j=straight?e.second:e.first;
        if (a.cameras[j].active) continue;
        const auto& p=a.cameras[i];
        const auto& q=b.cameras[j];
        Bridge bridge{i,j,rays.size(),0,{},{}};
        for (const auto& link:e.links) {
            const auto x=straight?link.a.pixel:link.b.pixel,y=straight?link.b.pixel:link.a.pixel;
            bridge.x.push_back(normalized(p.k,x));
            bridge.y.push_back(normalized(q.k,y));
            rays.push_back({p.ray(x),q.ray(y),p.center(),q.center(),p.k.fx,bridges.size()});
        }
        bridge.end=rays.size();
        bridges.push_back(std::move(bridge));
    }
    constexpr double behind=1e3;
    // Distance to the epipolar line in both views, pixels.
    auto errors=[](const Ray& r,const Joint& g) {
        const V v=g.turn*r.v,base=g.turn*r.to*g.scale+g.shift-r.from;
        const V n=base.cross(r.u),m=base.cross(v),w=r.u.cross(v);
        if (m.dot(w)<=0 || n.dot(w)<=0) return std::array{behind,behind};
        return std::array{n.dot(v)/std::max(cv::norm(n),1e-12)*r.f,m.dot(r.u)/std::max(cv::norm(m),1e-12)*r.f};
    };
    auto fits=[&](const Ray& r,const Joint& g,double limit) {
        const auto e=errors(r,g);
        return std::max(std::abs(e[0]),std::abs(e[1]))<limit;
    };
    auto moved=[](const Joint& g,const cv::Vec<double,7>& d) {
        M r;
        cv::Rodrigues(V(d[0],d[1],d[2]),r);
        return Joint{r*g.turn,g.scale*std::exp(d[3]),g.shift+V(d[4],d[5],d[6])};
    };
    using Normal=cv::Matx<double,7,7>;
    auto refine=[&](Joint g,double limit,Normal& h) {
        std::vector<const Ray*> used;
        for (const auto& r:rays) if (fits(r,g,limit)) used.push_back(&r);
        for (int step=0;step<12;++step) {
            h=Normal::zeros();
            cv::Vec<double,7> right{};
            for (const auto* r:used) {
                const auto e=errors(*r,g);
                if (e[0]==behind) continue;
                std::array<cv::Vec<double,7>,2> d;
                bool valid=true;
                for (int i=0;i<7;++i) {
                    cv::Vec<double,7> s{};
                    s[i]=1e-5;
                    const auto up=errors(*r,moved(g,s)),down=errors(*r,moved(g,-s));
                    valid&=up[0]!=behind && down[0]!=behind;
                    for (int c=0;c<2;++c) d[c][i]=(up[c]-down[c])/2e-5;
                }
                if (!valid) continue;
                for (int c=0;c<2;++c) {
                    const double w=1/std::sqrt(1+e[c]*e[c]/9);
                    h+=w*d[c]*d[c].t();
                    right-=w*e[c]*d[c];
                }
            }
            auto damped=h;
            for (int i=0;i<7;++i) damped(i,i)*=1.0001;
            cv::Vec<double,7> d;
            if (!cv::solve(damped,right,d,cv::DECOMP_SVD)) break;
            // Keep the linear step within its range.
            const double largest=std::max(cv::norm(V(d[0],d[1],d[2])),std::abs(d[3]));
            if (!std::isfinite(largest)) break;
            if (largest>.2) d*=.2/largest;
            g=moved(g,d);
            if (largest<1e-7) break;
        }
        return g;
    };
    struct Answer { Joint g; size_t support,pairs; double deviation; };
    std::vector<Answer> answers;
    std::mt19937 engine(17);
    for (size_t k=0;k<bridges.size();++k) {
        const auto& bridge=bridges[k];
        const auto size=bridge.x.size();
        if (size<8 || rays.size()-size<2) continue;
        std::vector<M> tried;
        std::vector<size_t> order(size);
        std::iota(order.begin(),order.end(),size_t(0));
        for (int trial=0;trial<4;++trial) {
            std::ranges::shuffle(order,engine);
            std::vector<cv::Point2d> x,y;
            for (auto i:order) { x.push_back(bridge.x[i]);y.push_back(bridge.y[i]); }
            cv::Mat mask;
            const auto essential=cv::findEssentialMat(x,y,M::eye(),cv::RANSAC,.999,4/a.cameras[bridge.a].k.fx,mask);
            if (essential.rows!=3) continue;
            M r;
            V t;
            if (cv::recoverPose(essential,x,y,M::eye(),r,t,mask)<6) continue;
            if (std::ranges::any_of(tried,[&](const M& m){return cv::trace(m*r.t())>2.9995;})) continue;
            tried.push_back(r);
            const M turn=a.cameras[bridge.a].r.t()*r.t()*b.cameras[bridge.b].r;
            // With the turn known, every match is one linear equation for the scale and the shift.
            std::vector<cv::Vec4d> rows(rays.size());
            std::vector<double> right(rays.size());
            for (size_t i=0;i<rays.size();++i) {
                const V n=cv::normalize(rays[i].u.cross(turn*rays[i].v));
                rows[i]={n.dot(turn*rays[i].to),n[0],n[1],n[2]};
                right[i]=n.dot(rays[i].from);
            }
            std::vector<size_t> own;
            for (size_t i=0;i<size;++i) if (mask.at<uchar>(int(i))) own.push_back(bridge.begin+order[i]);
            size_t most=0;
            Joint chosen{};
            for (int draw=0;draw<400;++draw) {
                std::array<size_t,4> pick;
                pick[0]=own[engine()%own.size()];
                pick[1]=own[engine()%own.size()];
                for (int i=2;i<4;++i) {
                    pick[i]=engine()%(rays.size()-size);
                    if (pick[i]>=bridge.begin) pick[i]+=size;
                }
                if (pick[0]==pick[1] || pick[2]==pick[3]) continue;
                cv::Matx44d m;
                cv::Vec4d c,z;
                for (int i=0;i<4;++i) { c[i]=right[pick[i]];for (int j=0;j<4;++j) m(i,j)=rows[pick[i]][j]; }
                if (!cv::solve(m,c,z,cv::DECOMP_LU) || !(z[0]>1e-6 && z[0]<1e6)) continue;
                const Joint g{turn,z[0],{z[1],z[2],z[3]}};
                std::vector<size_t> counts(bridges.size());
                for (const auto& r:rays) counts[r.pair]+=fits(r,g,12);
                size_t sum=0;
                for (auto n:counts) sum+=std::min<size_t>(n,30);
                if (sum>most) { most=sum;chosen=g; }
            }
            if (!most) continue;
            Normal h;
            for (double limit:{20.,12.,8.,6.,6.}) chosen=refine(chosen,limit,h);
            std::vector<size_t> counts(bridges.size());
            for (const auto& r:rays) counts[r.pair]+=fits(r,chosen,6);
            const auto support=std::accumulate(counts.begin(),counts.end(),size_t(0));
            const double variance=h.inv(cv::DECOMP_SVD)(3,3);
            answers.push_back({chosen,support,size_t(std::ranges::count_if(counts,[](auto n){return n>=3;})),
                               variance>0?2*std::sqrt(variance):1.});
        }
    }
    if (answers.empty()) return {};
    const auto best=*std::ranges::max_element(answers,{},&Answer::support);
    size_t rival=0;
    for (const auto& other:answers) if (cv::trace(other.g.turn*best.g.turn.t())<1+2*std::cos(10*CV_PI/180))
        rival=std::max(rival,other.support);
    // Tried on 126 random splits of three series: no grossly wrong answer passes these limits.
    if (best.support<45 || best.support*10<rival*17 || best.pairs<3 || !(best.deviation<.05)) return {};
    return best.g;
}

bool join(Scene& s,const Scene& other,const std::vector<Edge>& strong,const std::vector<Edge>& weak,
          std::vector<Track>& tracks,SparseModel& result) {
    auto links=weak;
    links.insert(links.end(),strong.begin(),strong.end());
    const auto g=joint(s,other,links);
    if (!g) return false;
    Scene trial;
    trial.cameras=s.cameras;
    trial.masks=s.masks;
    trial.anchor=s.anchor;
    trial.second=s.second;
    trial.logFocalScale=s.logFocalScale;
    std::vector<bool> added(s.cameras.size());
    for (size_t i=0;i<added.size();++i) if (other.cameras[i].active && !s.cameras[i].active) {
        auto& c=trial.cameras[i];
        added[i]=c.active=true;
        c.r=other.cameras[i].r*g->turn.t();
        c.t=other.cameras[i].t*g->scale-c.r*g->shift;
    }
    // Matches of a weak pair count only when they agree with the joined views.
    auto edges=strong;
    for (auto e:weak) {
        const auto& a=trial.cameras[e.first];
        const auto& b=trial.cameras[e.second];
        if (!a.active || !b.active) continue;
        std::erase_if(e.links,[&](const Correspondence& link) {
            const auto p=intersect(a,link.a.pixel,b,link.b.pixel);
            return !p || a.error(*p,link.a.pixel)>a.limit() || b.error(*p,link.b.pixel)>b.limit();
        });
        if (e.links.size()>=3) edges.push_back(std::move(e));
    }
    auto merged=buildTracks(edges);
    trial.points.resize(merged.size());
    for (size_t i=0;i<merged.size();++i) for (const auto& o:merged[i]) {
        extend(trial,trial.points[i],merged[i],o.frame);
        if (!trial.points[i].inliers.empty()) break; // extend already tested all active views.
    }
    size_t steps=0;
    for (int round=0;round<2;++round) { steps+=adjust(trial,12);prune(trial); }
    std::vector<size_t> counts(added.size());
    size_t shared=0;
    for (const auto& p:trial.points) {
        bool from=false,to=false;
        for (const auto& o:p.inliers) { ++counts[o.frame];(added[o.frame]?to:from)=true; }
        shared+=from && to;
    }
    if (shared<20) return false;
    for (size_t i=0;i<counts.size();++i) {
        if (trial.cameras[i].active && counts[i]<10) return false;
        if (added[i] && !fitsMask(trial,i)) return false;
    }
    result.adjustments+=steps;
    result.trackCount=merged.size();
    s=std::move(trial);
    tracks=std::move(merged);
    return true;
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
    std::vector<Edge> weak;
    std::ranges::copy_if(edges,std::back_inserter(weak),&Edge::weak);
    std::erase_if(edges,[](const Edge& e){return e.weak;});
    const auto wrong=lookalikes(cameras,edges);
    std::erase_if(edges,[&](const Edge& e){return std::ranges::binary_search(wrong,std::array{e.first,e.second});});
    const auto tracks=buildTracks(edges);
    const auto refs=references(tracks,cameras.size());
    auto priority=[](const Edge& e){
        return e.links.size()-std::min(e.homographySupport,e.links.size());
    };
    std::stable_sort(edges.begin(),edges.end(),[&](const auto& a,const auto& b){
        return priority(a)>priority(b);
    });
    struct Group { Scene scene; SparseModel model; size_t views,points; };
    std::vector<Group> groups;
    size_t best=0,coverage=0,attempts=0;
    std::vector<bool> visited(cameras.size());
    for (const auto& edge : edges) {
        if (edge.trackOnly || (visited[edge.first] && visited[edge.second])) continue;
        // Bound repeated BA on fragmented input. Past that only separate groups are worth the time.
        if ((attempts>=4 || coverage*5>=cameras.size()*4) && (attempts>=8 || visited[edge.first] || visited[edge.second])) continue;
        Scene s;
        s.masks=masks;
        for (const auto& k : cameras) s.cameras.push_back({k});
        if (!seed(s,edge)) continue;
        s.points.resize(tracks.size());
        addFrame(s,refs,tracks,s.second);
        if (!fitsMask(s,s.anchor) || !fitsMask(s,s.second)) continue;
        if (std::count_if(s.points.begin(),s.points.end(),[](auto& p){return !p.inliers.empty();})<15)
            continue;
        Group group{std::move(s),{},0,0};
        grow(group.scene,refs,tracks,group.model,progress.range(.05,.92));
        for (size_t i=0;i<cameras.size();++i) if (group.scene.cameras[i].active) {
            visited[i]=true;
            ++group.views;
        }
        group.points=size_t(std::ranges::count_if(group.scene.points,[](const auto& p){return !p.inliers.empty();}));
        if (group.views>coverage || (group.views==coverage && group.points>groups[best].points)) {
            coverage=group.views;
            best=groups.size();
        }
        groups.push_back(std::move(group));
        ++attempts;
    }
    if (!coverage) throw std::runtime_error("No reliable seed: insufficient parallax or overlap");
    auto main=std::move(groups[best]);
    groups.erase(groups.begin()+best);
    std::ranges::stable_sort(groups,std::greater{},&Group::views);
    auto joined=tracks;
    for (bool progressed=true;progressed;) {
        progressed=false;
        for (const auto& other:groups) {
            bool fresh=false;
            for (size_t i=0;i<cameras.size();++i) fresh|=other.scene.cameras[i].active && !main.scene.cameras[i].active;
            if (!fresh || !join(main.scene,other.scene,edges,weak,joined,main.model)) continue;
            grow(main.scene,references(joined,cameras.size()),joined,main.model,progress.range(.05,.92));
            progressed=true;
        }
    }
    auto result=finish(main.scene,std::move(joined),std::move(main.model),refineFocal,edges,lenses);
    result.seedAttempts=attempts;
    result.rejectedPairs.insert(result.rejectedPairs.end(),wrong.begin(),wrong.end());
    std::ranges::sort(result.rejectedPairs);
    return result;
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
void grow(Scene& s,const References& refs,const std::vector<Track>& tracks,SparseModel& result,Progress registration) {
    const auto& cameras=s.cameras;
    result.seedA=s.anchor;
    result.seedB=s.second;
    result.trackCount=tracks.size();
    result.adjustments+=adjust(s,10);
    size_t registered=size_t(std::ranges::count_if(cameras,&Camera::active));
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
}
SparseModel finish(Scene& s,std::vector<Track> tracks,SparseModel result,bool refineFocal,const std::vector<Edge>& edges,
                   std::span<const size_t> lenses) {
    const auto& cameras=s.cameras;
    const auto refs=references(tracks,cameras.size());
    size_t registered=size_t(std::ranges::count_if(cameras,&Camera::active));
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
    auto used=std::move(tracks);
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
