#include <uowrum/tracker.hpp>
#include "follow.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <optional>

namespace ur {
using namespace follower;
namespace {
using V=cv::Vec3d;
using M=cv::Matx33d;
constexpr int features=260;
constexpr size_t most=130; // keyframes

M turn(const V& w) {
    M r;
    cv::Rodrigues(w,r);
    return r;
}
double angle(const V& a,const V& b) { return std::atan2(cv::norm(a.cross(b)),a.dot(b)); }
double median(std::vector<double> v) {
    std::ranges::nth_element(v,v.begin()+ptrdiff_t(v.size()/2));
    return v[v.size()/2];
}
}

struct Tracker::Data {
    struct Sight { size_t key;P at;double weight{}; };
    struct Point { V x;bool good{};std::vector<Sight> seen; };
    struct Marks { bool ready{};std::vector<cv::KeyPoint> spots;cv::Mat words; };
    struct Key { M r;V c;Pyramid image;Marks marks; };
    struct Track { size_t point;P at; };
    double f{};
    P middle;
    std::vector<Point> points;
    std::vector<Key> keys;
    std::vector<Track> tracks;
    Pyramid last;
    M r=M::eye(),fix=M::eye(); // fix: correction of the slowly drifting sensor
    V c,target,gaze; // gaze: direction from the first camera to the chosen spot
    bool aimed{},lost{},measured{};
    size_t turnstile{},attempt{};

    V ray(P p) const { return cv::normalize(V((p.x-middle.x)/f,(p.y-middle.y)/f,1)); }
    std::optional<P> project(const V& x,const M& rotation,const V& centre) const {
        const V y=rotation.t()*(x-centre);
        if (y[2]<.02) return {};
        return P(float(middle.x+f*y[0]/y[2]),float(middle.y+f*y[1]/y[2]));
    }

    // Pose from the tracked points; the sensor holds the rotation. Returns the number of agreeing points.
    size_t locate(const M& sensor) {
        const double prior=measured?f*2:f*100;
        const M start=r;
        const V origin=c;
        for (int step=0;step<12;++step) {
            cv::Matx66d h=cv::Matx66d::zeros();
            cv::Vec6d g=cv::Vec6d::all(0);
            for (const auto& t:tracks) {
                const auto& p=points[t.point];
                const V y=r.t()*(p.x-c);
                if (y[2]<.02) continue;
                const double ex=middle.x+f*y[0]/y[2]-t.at.x,ey=middle.y+f*y[1]/y[2]-t.at.y,e=std::hypot(ex,ey);
                // Wide at first, then strict: false tracks must not pull the pose.
                const double width=step<4?12:3,q=e/(3*width);
                const double weight=(measured && !p.good?.05:1)*(q<1?(1-q*q)*(1-q*q):0);
                if (weight==0) continue;
                // y moves by y x w for a turn r*exp(w), by -r'*dc for a shift.
                const cv::Matx23d d(f/y[2],0,-f*y[0]/(y[2]*y[2]),0,f/y[2],-f*y[1]/(y[2]*y[2]));
                const M cross(0,-y[2],y[1],y[2],0,-y[0],-y[1],y[0],0);
                const cv::Matx23d a=d*cross,b=d*r.t()*-1.;
                const cv::Matx<double,2,6> j(a(0,0),a(0,1),a(0,2),b(0,0),b(0,1),b(0,2),a(1,0),a(1,1),a(1,2),b(1,0),b(1,1),b(1,2));
                h+=weight*(j.t()*j);
                g+=weight*(j.t()*cv::Vec2d(ex,ey));
            }
            V away;
            cv::Rodrigues(sensor.t()*r,away);
            for (int k=0;k<3;++k) { h(k,k)+=prior*prior;g[k]+=prior*prior*away[k];h(k+3,k+3)+=1e-3*f*f; }
            const cv::Vec6d s=h.solve(-g,cv::DECOMP_CHOLESKY);
            r=r*turn(V(s[0],s[1],s[2]));
            c+=V(s[3],s[4],s[5]);
            if (cv::norm(s)<1e-6) break;
        }
        size_t agree=0;
        for (const auto& t:tracks) {
            const auto p=project(points[t.point].x,r,c);
            agree+=p && cv::norm(*p-t.at)<(measured?4:25);
        }
        if (cv::norm(c)>1e3 || !std::isfinite(cv::norm(c))) { r=start;c=origin;return 0; }
        return agree;
    }

    // Points seen before: from the keyframe with the closest direction.
    void recall(const Pyramid& image,size_t limit) {
        std::vector<char> busy(points.size());
        for (const auto& t:tracks) busy[t.point]=1;
        for (size_t n=0;n<points.size() && limit;++n) {
            const size_t i=(turnstile+n)%points.size();
            const auto& p=points[i];
            if (busy[i] || !p.good) continue;
            const auto at=project(p.x,r,c);
            if (!at || !inside(image[0],*at,half+3)) continue;
            const Sight* best=nullptr;
            double closest=.3;
            for (const auto& s:p.seen) {
                const auto& k=keys[s.key];
                const double a=angle(p.x-k.c,p.x-c),ratio=cv::norm(p.x-k.c)/cv::norm(p.x-c);
                if (a<closest && ratio>.75 && ratio<1.33) { closest=a;best=&s; }
            }
            if (!best) continue;
            // The picture must not be turned around the optical axis.
            const M relative=keys[best->key].r.t()*r;
            if (std::abs(std::atan2(relative(1,0),relative(0,0)))>.3) continue;
            --limit;
            P found=*at;
            if (follow(keys[best->key].image,best->at,image,found) && cv::norm(found-*at)<(lost?60:15)) tracks.push_back({i,found});
            if (!limit) turnstile=i+1;
        }
    }

    // Known rotations make positions a linear problem: every ray must pass through its point.
    // Points are eliminated; the remaining system has the solution with the least residual per size.
    void adjust() {
        const size_t n=keys.size();
        if (n<2) return;
        struct Term { size_t key;M a; };
        std::vector<Term> terms;
        for (int round=0;round<(n<6?8:1);++round) {
            cv::Mat s=cv::Mat::zeros(int(3*n-3),int(3*n-3),CV_64F);
            auto add=[&](size_t i,size_t j,const M& m) {
                if (!i || !j) return;
                for (int a=0;a<3;++a) {
                    double* row=s.ptr<double>(int(3*i-3)+a)+3*j-3;
                    for (int b=0;b<3;++b) row[b]+=m(a,b);
                }
            };
            std::vector<M> inverse(points.size());
            for (size_t i=0;i<points.size();++i) {
                auto& p=points[i];
                if (p.seen.size()<2) continue; // also those whose keyframes are gone
                terms.clear();
                M h=M::zeros();
                for (auto& sight:p.seen) {
                    const auto& k=keys[sight.key];
                    const V d=k.r*ray(sight.at),offset=p.x-k.c;
                    const double depth=std::max(.05,offset.dot(d)),e=cv::norm(offset-d*offset.dot(d))/depth*f;
                    const bool blind=round==0 && !measured;
                    sight.weight=(blind?1:1/(depth*depth))*(blind || e<1.5?1:e<12?1.5/e:.01);
                    terms.push_back({sight.key,(M::eye()-M(d*d.t()))*sight.weight});
                    h+=terms.back().a;
                }
                // Nearly parallel rays: the point stays far along them instead of being undefined.
                h+=M::eye()*(1e-9*cv::trace(h));
                inverse[i]=h.inv();
                for (const auto& a:terms) {
                    add(a.key,a.key,a.a);
                    const M left=a.a*inverse[i]*-1.;
                    for (const auto& b:terms) if (b.key>=a.key) add(a.key,b.key,left*b.a);
                }
            }
            cv::completeSymm(s);
            const double small=1e-9*cv::trace(s)[0]/double(s.rows);
            for (int k=0;k<s.rows;++k) s.at<double>(k,k)+=small;
            cv::Mat x(s.rows,1,CV_64F),factor;
            for (size_t i=1;i<n;++i) for (int k=0;k<3;++k) x.at<double>(int(3*i-3)+k)=keys[i].c[k]-keys[0].c[k];
            const double size=std::max(1e-9,cv::norm(x));
            if (!cv::invert(s,factor,cv::DECOMP_CHOLESKY)) return;
            for (int step=0;step<(n<6?20:2);++step) { x=factor*x;x/=cv::norm(x); }
            x*=size;
            for (int sign:{1,-1}) {
                for (size_t i=1;i<n;++i) for (int k=0;k<3;++k) keys[i].c[k]=keys[0].c[k]+sign*x.at<double>(int(3*i-3)+k);
                size_t front=0,behind=0;
                for (size_t i=0;i<points.size();++i) {
                    auto& p=points[i];
                    if (p.seen.size()<2) continue;
                    V sum;
                    for (const auto& sight:p.seen) {
                        const auto& k=keys[sight.key];
                        const V d=k.r*ray(sight.at);
                        sum+=sight.weight*(k.c-d*d.dot(k.c));
                    }
                    const V position=inverse[i]*sum;
                    const auto& k=keys[p.seen.front().key];
                    ((position-k.c).dot(k.r*ray(p.seen.front().at))>0?front:behind)++;
                    p.x=position;
                }
                if (front>=behind) break;
            }
        }
        size_t good=0;
        for (auto& p:points) {
            p.good=false;
            if (p.seen.size()<2) continue;
            double wide=0,worst=0;
            const V first=p.x-keys[p.seen.front().key].c;
            for (const auto& s:p.seen) {
                wide=std::max(wide,angle(first,p.x-keys[s.key].c));
                worst=std::max(worst,angle(p.x-keys[s.key].c,keys[s.key].r*ray(s.at)));
            }
            p.good=wide>.025 && worst*f<5;
            good+=p.good;
        }
        if (good>=20) settle();
    }

    // The object is one unit in front of the first camera: this gives the map its size.
    void settle() {
        const auto& first=keys[0];
        std::vector<std::pair<double,double>> near;
        for (const auto& p:points) if (p.good && p.seen.front().key==0) {
            const V y=p.x-first.c;
            if (y.dot(gaze)>0) near.push_back({angle(y,gaze),y.dot(gaze)});
        }
        if (near.size()<8) return;
        std::ranges::sort(near);
        const size_t close=size_t(std::ranges::lower_bound(near,.12,{},&std::pair<double,double>::first)-near.begin());
        near.resize(std::min(near.size(),std::max<size_t>(8,close)));
        std::vector<double> depth;
        for (const auto& v:near) depth.push_back(v.second);
        const double scale=1/median(depth);
        const V base=first.c;
        for (auto& p:points) p.x=base+(p.x-base)*scale;
        for (auto& k:keys) k.c=base+(k.c-base)*scale;
        measured=true;
        // The chosen spot is on the surface. Walking around, people keep the middle of the object in
        // the middle of the picture: the axes of the cameras tell how deep it is behind the spot.
        double h=2,sum=0;
        for (const auto& k:keys) {
            const V d=k.r*V(0,0,1);
            const double miss=cv::norm(d*d.dot(k.c)-k.c);
            if (miss>.35) continue;
            h+=1-gaze.dot(d)*gaze.dot(d);
            sum+=gaze.dot(k.c-d*d.dot(k.c));
        }
        target=gaze*std::clamp(sum/h,0.,.6);
    }

    // The time of adjust grows with the keyframes: the one with the closest neighbour is given up.
    void thin() {
        size_t worst=0;
        double least=1e30;
        // The first one holds the size, the last ones hold the current tracks.
        for (size_t i=1;i+4<keys.size();++i) for (size_t j=0;j<keys.size();++j) if (i!=j) {
            const double away=cv::norm(keys[i].c-keys[j].c)/std::max(.1,cv::norm(keys[i].c-target))+angle(keys[i].r*V(0,0,1),keys[j].r*V(0,0,1));
            if (away<least) { least=away;worst=i; }
        }
        if (!worst) return;
        keys.erase(keys.begin()+ptrdiff_t(worst));
        for (auto& p:points) {
            std::erase_if(p.seen,[&](const Sight& s){return s.key==worst;});
            for (auto& s:p.seen) s.key-=s.key>worst;
        }
    }

    void remember(const Pyramid& image) {
        if (measured && keys.size()>=most) thin();
        const size_t id=keys.size();
        keys.push_back({r,c,image,{}});
        cv::Mat mask(image[0].size(),CV_8U,cv::Scalar(255));
        std::vector<std::pair<P,double>> known;
        for (const auto& t:tracks) {
            points[t.point].seen.push_back({id,t.at});
            cv::circle(mask,t.at,12,0,-1);
            known.push_back({t.at,(r.t()*(points[t.point].x-c))[2]});
        }
        adjust();
        c=keys[id].c;
        if (tracks.size()<features) {
            std::vector<P> fresh;
            cv::goodFeaturesToTrack(image[0],fresh,int(features-tracks.size()),.005,12,mask,5);
            known.clear();
            for (const auto& t:tracks) known.push_back({t.at,(r.t()*(points[t.point].x-c))[2]});
            for (P p:fresh) {
                if (!inside(image[0],p,half+3)) continue;
                double depth=1,best=1e30;
                for (const auto& [at,z]:known) if (z>.05 && cv::norm(at-p)<best) { best=cv::norm(at-p);depth=z; }
                const V d=ray(p);
                tracks.push_back({points.size(),p});
                points.push_back({c+r*d*(depth/d[2]),false,{{id,p}}});
            }
        }
    }

    // Typical shift of the points since the last keyframe that a turn of the camera cannot explain.
    double parallax() const {
        const auto& key=keys.back();
        std::vector<double> shift;
        for (const auto& t:tracks) {
            const auto& seen=points[t.point].seen;
            const auto sight=std::ranges::find(seen,keys.size()-1,&Sight::key);
            if (sight!=seen.end()) shift.push_back(f*angle(r*ray(t.at),key.r*ray(sight->at)));
        }
        return shift.size()<20?1e9:median(shift);
    }

    void start(const Pyramid& image,const M& sensor,P spot) {
        points.clear();keys.clear();tracks.clear();
        fix=M::eye();
        r=sensor;
        gaze=r*ray(spot);
        c=-gaze;
        target={};
        lost=measured=false;
        aimed=true;
        remember(image);
        if (tracks.size()<20) aimed=false; // nothing to hold on to
    }

    static void describe(const Pyramid& image,Marks& marks) {
        if (marks.ready) return;
        cv::SIFT::create(1200,3,.015)->detectAndCompute(image[0],{},marks.spots,marks.words);
        marks.ready=true;
    }

    // Patches are recognised only from nearly the same side. Descriptors stand a larger change of the
    // view; the sensor knows the rotation, so that two of them already give the position.
    bool recognise(const Pyramid& image,const M& guess,const std::vector<size_t>& order) {
        Marks now;
        describe(image,now);
        if (now.spots.size()<20) return false;
        struct Pair { V x;P at;size_t key;P was; };
        std::vector<Pair> pairs;
        // The closest direction first, then the others in turn.
        std::vector<size_t> tried{order[0]};
        for (size_t n=0;n<2 && order.size()>1;++n) {
            const size_t k=order[1+attempt++%(order.size()-1)];
            if (std::ranges::find(tried,k)==tried.end()) tried.push_back(k);
        }
        size_t most=0;
        V place;
        size_t from=0;
        std::vector<Pair> chosen;
        for (const size_t k:tried) {
            auto& key=keys[k];
            describe(key.image,key.marks);
            if (key.marks.spots.size()<20) continue;
            std::vector<std::pair<P,double>> known;
            for (const auto& p:points) if (p.good) for (const auto& s:p.seen) if (s.key==k) known.push_back({s.at,(key.r.t()*(p.x-key.c))[2]});
            if (known.size()<10) continue;
            std::vector<std::vector<cv::DMatch>> matches;
            cv::BFMatcher(cv::NORM_L2).knnMatch(now.words,key.marks.words,matches,2);
            pairs.clear();
            for (const auto& m:matches) {
                if (m.size()<2 || m[0].distance>.75f*m[1].distance) continue;
                const P was=key.marks.spots[size_t(m[0].trainIdx)].pt,at=now.spots[size_t(m[0].queryIdx)].pt;
                double depth=0,best=25;
                for (const auto& [q,z]:known) if (cv::norm(q-was)<best) { best=cv::norm(q-was);depth=z; }
                if (depth<.05 || !inside(image[0],at,half+3)) continue;
                const V d=ray(was);
                pairs.push_back({key.c+key.r*d*(depth/d[2]),at,k,was});
            }
            if (pairs.size()<10) continue;
            // x-c is parallel to the ray of the point.
            auto solve=[&](auto begin,auto end) {
                M h=M::zeros();
                V g;
                for (auto i=begin;i!=end;++i) { const V d=guess*ray((*i)->at);const M a=M::eye()-M(d*d.t());h+=a;g+=a*(*i)->x; }
                h+=M::eye()*1e-9;
                return V(h.inv()*g);
            };
            auto agreeing=[&](const V& centre,double wide) {
                std::vector<const Pair*> out;
                for (const auto& p:pairs) { const auto q=project(p.x,guess,centre);if (q && cv::norm(*q-p.at)<wide) out.push_back(&p); }
                return out;
            };
            cv::RNG random(uint64_t(attempt)+1);
            std::vector<const Pair*> best;
            for (int step=0;step<300;++step) {
                const Pair* two[2]={&pairs[size_t(random.uniform(0,int(pairs.size())))],&pairs[size_t(random.uniform(0,int(pairs.size())))]};
                if (cv::norm(two[0]->at-two[1]->at)<40) continue;
                auto found=agreeing(solve(two,two+2),14);
                if (found.size()>best.size()) best=std::move(found);
            }
            if (best.size()<9) continue;
            V centre=solve(best.begin(),best.end());
            best=agreeing(centre,14);
            if (best.size()<10 || best.size()*3<pairs.size() || best.size()<=most) continue;
            most=best.size();place=solve(best.begin(),best.end());from=k;
            chosen.clear();
            for (const auto* p:best) chosen.push_back(*p);
        }
        if (!most) return false;
        // The matches themselves are followed on: old patches do not fit this view.
        const size_t before=points.size();
        tracks.clear();
        r=guess;c=place;
        for (const auto& p:chosen) {
            tracks.push_back({points.size(),p.at});
            points.push_back({p.x,true,{{from,p.was}}});
        }
        const size_t agree=locate(guess);
        V away;
        cv::Rodrigues(guess.t()*r,away);
        if (agree<9 || agree*2<chosen.size() || cv::norm(away)>.15) { tracks.clear();points.resize(before);return false; }
        std::erase_if(tracks,[&](const Track& t){const auto p=project(points[t.point].x,r,c);return !p || cv::norm(*p-t.at)>=4;});
        recall(image,100);
        locate(guess);
        return true;
    }

    void next(const Pyramid& image,const M& sensor) {
        const M before=r,guess=fix*sensor;
        const V origin=c;
        r=guess;
        if (!lost) {
            std::vector<Track> kept;
            for (const auto& t:tracks) {
                const auto was=project(points[t.point].x,before,c),is=project(points[t.point].x,r,c);
                if (!was || !is) continue;
                P at=t.at+*is-*was,back=t.at;
                if (follow(last,t.at,image,at) && follow(image,at,last,back) && cv::norm(back-t.at)<1) kept.push_back({t.point,at});
            }
            tracks=std::move(kept);
            size_t agree=locate(guess);
            if (measured && agree>=12) { recall(image,60);agree=locate(guess); }
            // A hand cannot jump, and the sensor does not lie that much.
            V away;
            cv::Rodrigues(guess.t()*r,away);
            lost=agree<12 || (measured && (cv::norm(away)>.08 || cv::norm(c-origin)>.4*cv::norm(origin-target)));
            if (lost) c=origin;
        }
        if (lost) {
            // The sensor still knows where the phone looks: try the keyframes with this direction.
            if (!measured) { aimed=false;return; }
            std::vector<size_t> order(keys.size());
            std::iota(order.begin(),order.end(),size_t(0));
            auto away=[&](size_t k){return angle(keys[k].r*V(0,0,1),guess*V(0,0,1));};
            std::ranges::sort(order,{},away);
            for (size_t k=0;lost && k<std::min<size_t>(3,order.size()) && away(order[k])<.5;++k) for (bool centred:{true,false}) {
                // Most likely the phone still points at the object.
                const V place=keys[order[k]].c;
                r=guess;
                c=centred?target-guess*V(0,0,1)*cv::norm(place-target):place;
                tracks.clear();
                recall(image,150);
                if (tracks.size()<20 || locate(guess)<std::max<size_t>(15,tracks.size()/3)) continue;
                std::erase_if(tracks,[&](const Track& t){const auto p=project(points[t.point].x,r,c);return !p || cv::norm(*p-t.at)>=4;});
                recall(image,100);
                const size_t agree=locate(guess);
                lost=agree<30 || agree*3<tracks.size()*2;
                if (!lost) break;
            }
            if (lost) {
                tracks.clear();r=guess;c=origin;
                if (!recognise(image,guess,order)) { tracks.clear();r=guess;c=origin;return; }
                lost=false;
            }
        }
        if (measured) {
            fix=r*sensor.t();
            // Not yet measured points are allowed to disagree more.
            std::erase_if(tracks,[&](const Track& t) {
                const auto p=project(points[t.point].x,r,c);
                return !p || cv::norm(*p-t.at)>(points[t.point].good?4:20);
            });
        }
        if (parallax()>14 || tracks.size()<features/2) {
            if (keys.size()>1 || parallax()>14) remember(image);
        }
    }
};

Tracker::Tracker():data(std::make_unique<Data>()) {}
Tracker::~Tracker()=default;

TrackState Tracker::frame(const uint8_t* gray,int width,int height,double focal,const std::array<double,9>& rotation,bool aim,double x,double y) {
    auto& d=*data;
    d.f=focal*width;
    d.middle={float(width-1)/2,float(height-1)/2};
    const auto image=pyramid(cv::Mat(height,width,CV_8U,const_cast<uint8_t*>(gray)).clone());
    // The camera looks along Z with Y down, the phone has Y up and Z towards the user.
    const M sensor=M(rotation.data())*M(1,0,0,0,-1,0,0,0,-1);
    if (aim) d.start(image,sensor,P(float(x*width-.5),float(y*height-.5)));
    else if (d.aimed) d.next(image,sensor);
    d.last=image;
    TrackState out;
    out.aimed=d.aimed;
    out.tracking=d.aimed && !d.lost;
    out.points=d.tracks.size();
    for (int k=0;k<3;++k) { out.camera[size_t(k)]=d.c[k];out.target[size_t(k)]=d.target[k]; }
    for (int k=0;k<9;++k) out.rotation[size_t(k)]=d.r.val[k];
    return out;
}
}
