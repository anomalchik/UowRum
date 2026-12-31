#include <uowrum/spinner.hpp>
#include "follow.hpp"
#include <opencv2/calib3d.hpp>
#include <numbers>
#include <optional>

namespace ur {
using namespace follower;
namespace {
using V=cv::Vec3d;
using M=cv::Matx33d;
constexpr size_t features=220;
constexpr double circle=2*std::numbers::pi;

M about(double a) { return M(std::cos(a),-std::sin(a),0,std::sin(a),std::cos(a),0,0,0,1); }
double quantile(std::vector<double> v,double q) {
    const auto at=v.begin()+ptrdiff_t(q*double(v.size()-1));
    std::ranges::nth_element(v,at);
    return *at;
}
}

// The unit of length is the distance from the camera to the axis along the view. The origin is on
// the axis; the camera stands at c and sees the point about(angle)*x.
struct Spinner::Data {
    struct Sight { size_t key;P at; };
    struct Point { V x,guess;std::vector<Sight> seen; };
    struct Key { double angle;Pyramid image; };
    struct Track { size_t point;P at,from; };
    double f{};
    P middle;
    M r=M::eye();
    V c;
    double aside{},above{}; // where the axis is, from the centre of the picture
    std::vector<Point> points;
    std::vector<Key> keys;
    std::vector<Track> tracks;
    Pyramid last,first;
    bool started{},lost{},full{};
    double angle{},speed{},rate{},shift{},scale=1; // speed, rate: per picture, momentary and usual
    int missed{};
    size_t turnstile{};

    void stand() { c=r*V(aside,above,-1); }
    V ray(P p) const { return {(p.x-middle.x)/f,(p.y-middle.y)/f,1}; }
    V view(const V& x,double a) const { return r.t()*(about(a)*x-c); }
    std::optional<P> project(const V& x,double a) const {
        const V y=view(x,a);
        if (y[2]<.05) return {};
        return P(float(middle.x+f*y[0]/y[2]),float(middle.y+f*y[1]/y[2]));
    }
    V place(P p,double depth,double a) const { return about(-a)*(c+r*ray(p)*depth); }

    // Residual and its derivatives: by the angle, by the position of the axis, by the point.
    struct Term { cv::Vec2d e,angle;cv::Matx22d axis;cv::Matx23d point;double weight; };
    std::optional<Term> term(const V& x,double a,P at,double width) const {
        const V turned=about(a)*x,y=r.t()*(turned-c);
        if (y[2]<.05) return {};
        const cv::Matx23d d(f/y[2],0,-f*y[0]/(y[2]*y[2]),0,f/y[2],-f*y[1]/(y[2]*y[2]));
        const cv::Matx23d world=d*r.t();
        Term t;
        t.e={middle.x+f*y[0]/y[2]-at.x,middle.y+f*y[1]/y[2]-at.y};
        t.angle=world*V(-turned[1],turned[0],0);
        t.axis={-d(0,0),-d(0,1),-d(1,0),-d(1,1)};
        t.point=world*about(a);
        const double q=cv::norm(t.e)/(3*width);
        t.weight=q<1?(1-q*q)*(1-q*q):0;
        return t;
    }

    size_t agreeing(double a,double limit) const {
        size_t n=0;
        for (const auto& t:tracks) {
            const auto p=project(points[t.point].x,a);
            n+=p && cv::norm(*p-t.at)<limit;
        }
        return n;
    }
    double solve(double a) const {
        for (int step=0;step<15;++step) {
            double h=1e-6,g=0;
            for (const auto& t:tracks) if (const auto e=term(points[t.point].x,a,t.at,step<6?10:3)) {
                h+=e->weight*e->angle.dot(e->angle);
                g+=e->weight*e->angle.dot(e->e);
            }
            const double move=std::clamp(-g/h,-.1,.1);
            a+=move;
            if (std::abs(move)<1e-6) break;
        }
        return a;
    }

    // Angles of the keyframes, position of the axis and points together; points are eliminated.
    void adjust() {
        const size_t n=keys.size()+1;
        double damping=1e-3;
        auto cost=[&] {
            double sum=0;
            for (const auto& p:points) if (p.seen.size()>1) {
                for (const auto& s:p.seen) {
                    const auto t=term(p.x,keys[s.key].angle,s.at,1e9);
                    // Tukey with a constant tail
                    const double q=t?cv::norm(t->e)/9:1;
                    sum+=q<1?1-std::pow(1-q*q,3):1;
                }
            }
            return sum;
        };
        double before=cost();
        for (int round=0;round<(keys.size()<8?15:3);++round) {
            cv::Mat s=cv::Mat::zeros(int(n),int(n),CV_64F),g=cv::Mat::zeros(int(n),1,CV_64F);
            struct Link { int at;V w; };
            std::vector<M> inverse(points.size());
            std::vector<V> rest(points.size());
            std::vector<std::vector<Link>> links(points.size());
            for (size_t i=0;i<points.size();++i) {
                const auto& p=points[i];
                if (p.seen.size()<2) continue;
                // A weak wish to stay on the front side keeps short arcs from collapsing.
                M h=M::eye()*30.;
                V b=(p.x-p.guess)*30.;
                V shared[2]{};
                for (const auto& sight:p.seen) {
                    const auto t=term(p.x,keys[sight.key].angle,sight.at,3);
                    if (!t || t->weight==0) continue;
                    h+=t->weight*(t->point.t()*t->point);
                    b+=t->weight*(t->point.t()*t->e);
                    for (int k=0;k<2;++k) {
                        const cv::Vec2d column(t->axis(0,k),t->axis(1,k));
                        shared[k]+=t->weight*(t->point.t()*column);
                        g.at<double>(k)+=t->weight*column.dot(t->e);
                        for (int l=0;l<2;++l) s.at<double>(k,l)+=t->weight*column.dot(cv::Vec2d(t->axis(0,l),t->axis(1,l)));
                    }
                    if (!sight.key) continue;
                    const int at=int(sight.key)+1;
                    s.at<double>(at,at)+=t->weight*t->angle.dot(t->angle);
                    g.at<double>(at)+=t->weight*t->angle.dot(t->e);
                    for (int k=0;k<2;++k) {
                        const double v=t->weight*t->angle.dot(cv::Vec2d(t->axis(0,k),t->axis(1,k)));
                        s.at<double>(at,k)+=v;s.at<double>(k,at)+=v;
                    }
                    links[i].push_back({at,t->weight*(t->point.t()*t->angle)});
                }
                for (int k=0;k<2;++k) links[i].push_back({k,shared[k]});
                for (int k=0;k<3;++k) h(k,k)*=1+damping;
                inverse[i]=h.inv();
                rest[i]=b;
                for (const auto& a:links[i]) {
                    const V left=inverse[i].t()*a.w;
                    g.at<double>(a.at)-=left.dot(b);
                    for (const auto& c:links[i]) s.at<double>(a.at,c.at)-=left.dot(c.w);
                }
            }
            // The object is roughly in the middle; seen from the side the height of the origin is free.
            for (int k=0;k<2;++k) {
                const double weight=k?3000:30;
                s.at<double>(k,k)+=weight;
                g.at<double>(k)+=weight*(k?above:aside);
            }
            for (int k=0;k<s.rows;++k) s.at<double>(k,k)=s.at<double>(k,k)*(1+damping)+1e-6;
            cv::Mat x;
            if (!cv::solve(s,-g,x,cv::DECOMP_CHOLESKY)) return;
            const auto oldKeys=[&]{std::vector<double> v;for (const auto& k:keys) v.push_back(k.angle);return v;}();
            std::vector<V> oldPoints;
            for (const auto& p:points) oldPoints.push_back(p.x);
            const double oldAside=aside,oldAbove=above;
            aside+=x.at<double>(0);above+=x.at<double>(1);
            stand();
            for (size_t k=1;k<keys.size();++k) keys[k].angle+=x.at<double>(int(k)+1);
            for (size_t i=0;i<points.size();++i) if (points[i].seen.size()>1) {
                V b=rest[i];
                for (const auto& l:links[i]) b+=l.w*x.at<double>(l.at);
                points[i].x-=inverse[i]*b;
            }
            const double after=cost();
            if (after<before) {
                const bool enough=before-after<1e-4*before;
                before=after;
                damping/=10;
                if (enough) break;
            } else {
                aside=oldAside;above=oldAbove;
                stand();
                for (size_t k=0;k<keys.size();++k) keys[k].angle=oldKeys[k];
                for (size_t i=0;i<points.size();++i) points[i].x=oldPoints[i];
                damping*=20;
            }
        }
    }

    void detect(const Pyramid& image,const cv::Mat& mask,size_t count,std::vector<P>& out) const {
        cv::goodFeaturesToTrack(image[0],out,int(count),.005,10,mask,5);
        std::erase_if(out,[&](P p){return !inside(image[0],p,half+3);});
    }

    void remember(const Pyramid& image) {
        const size_t id=keys.size();
        keys.push_back({angle,image});
        for (const auto& t:tracks) points[t.point].seen.push_back({id,t.at});
        adjust();
        angle=keys[id].angle;
        if (tracks.size()>=features || tracks.size()<8) return;
        // New points only among those that turn.
        std::vector<P> known;
        for (const auto& t:tracks) known.push_back(t.at);
        std::vector<cv::Point2f> hull;
        cv::convexHull(known,hull);
        std::vector<cv::Point> corners(hull.begin(),hull.end());
        cv::Mat mask=cv::Mat::zeros(image[0].size(),CV_8U);
        cv::fillConvexPoly(mask,corners,255);
        cv::dilate(mask,mask,cv::getStructuringElement(cv::MORPH_ELLIPSE,{31,31}));
        for (P p:known) cv::circle(mask,p,10,0,-1);
        std::vector<P> fresh;
        detect(image,mask,features-tracks.size(),fresh);
        const size_t old=tracks.size();
        for (P p:fresh) {
            double depth=.8,best=1e30;
            for (size_t i=0;i<old;++i) {
                const double z=view(points[tracks[i].point].x,angle)[2],d=cv::norm(tracks[i].at-p);
                if (d<best && z>.2) { best=d;depth=z; }
            }
            tracks.push_back({points.size(),p,p});
            const V x=place(p,depth,angle);
            points.push_back({x,x,{{id,p}}});
        }
    }

    // Watches the whole picture until a part of it starts to move.
    void wait(const Pyramid& image) {
        if (tracks.size()<features/2) {
            std::vector<P> found;
            detect(image,{},2*features,found);
            tracks.clear();
            for (P p:found) tracks.push_back({0,p,p});
            first=image;
            return;
        }
        std::vector<Track> moved,all;
        for (auto t:tracks) {
            if (!follow(last,t.at,image,t.at)) continue;
            all.push_back(t);
            if (cv::norm(t.at-t.from)>3) moved.push_back(t);
        }
        tracks=std::move(all);
        if (moved.size()<20) return;
        started=true;
        points.clear();keys.clear();
        aside=above=0;
        stand();
        keys.push_back({0,first});
        for (auto& t:moved) {
            const V x=place(t.from,.8,0);
            t.point=points.size();
            points.push_back({x,x,{{0,t.from}}});
        }
        tracks=std::move(moved);
        angle=solve(0);
        remember(image);
    }

    // Looks for the points of a keyframe where they would be at the angle found, then corrects it.
    bool recall(size_t key,const Pyramid& image,double& found,size_t share) {
        const double guess=found;
        std::vector<Track> seen;
        for (size_t i=0;i<points.size();++i) for (const auto& s:points[i].seen) if (s.key==key && points[i].seen.size()>1) {
            const auto expected=project(points[i].x,guess),was=project(points[i].x,keys[key].angle);
            if (!expected || !was) continue;
            P at=s.at+*expected-*was,back;
            if (!follow(keys[key].image,s.at,image,at)) continue;
            back=s.at;
            if (follow(image,at,keys[key].image,back) && cv::norm(back-s.at)<1) seen.push_back({i,at,s.at});
        }
        const auto before=tracks;
        tracks=std::move(seen);
        found=solve(guess);
        size_t known=0;
        for (const auto& p:points) known+=p.seen.size()>1 && std::ranges::any_of(p.seen,[&](const Sight& s){return s.key==key;});
        const size_t good=agreeing(found,3);
        const bool sure=good>=20 && good*share>=known && good*3>=tracks.size()*2 && std::abs(found-guess)<.15;
        if (!sure) tracks=before;
        return sure;
    }

    void next(const Pyramid& image) {
        shift=0;
        if (!lost) {
            const double guess=angle+speed;
            std::vector<Track> kept;
            std::vector<double> moves;
            for (const auto& t:tracks) {
                const auto was=project(points[t.point].x,angle),is=project(points[t.point].x,guess);
                if (!was || !is) continue;
                P at=t.at+*is-*was,back=t.at;
                // A stop or a jerk makes the guess wrong.
                bool ok=follow(last,t.at,image,at);
                if (!ok) { at=t.at;ok=follow(last,t.at,image,at); }
                if (!ok || !follow(image,at,last,back) || cv::norm(back-t.at)>1) continue;
                moves.push_back(cv::norm(at-t.at));
                kept.push_back({t.point,at,t.from});
            }
            tracks=std::move(kept);
            const double now=solve(angle+speed);
            const size_t agree=agreeing(now,6);
            lost=tracks.size()<12 || agree*2<tracks.size() || std::abs(now-angle)>.5;
            if (!lost) {
                speed=std::clamp(now-angle,-.1,.1);
                rate=.9*rate+.1*speed;
                missed=0;
                angle=now;
                shift=quantile(moves,.9)/image[0].cols;
                std::erase_if(tracks,[&](const Track& t) {
                    const auto& p=points[t.point];
                    const auto here=project(p.x,angle),start=project(p.x,keys[p.seen.front().key].angle);
                    if (!here || cv::norm(*here-t.at)>(p.seen.size()>2?4:8)) return true;
                    // Belongs to the background.
                    return start && cv::norm(*here-*start)>5 && cv::norm(t.at-t.from)<1.5;
                });
            }
        }
        if (lost) {
            speed=0;
            ++missed;
            // It stands where it was, goes on at the usual speed, or has come to a side already known.
            const double ahead=angle+std::clamp(rate*missed,-.35,.35);
            auto closest=[&](double a){return size_t(std::ranges::min_element(keys,{},[&](const Key& k){return std::abs(k.angle-a);})-keys.begin());};
            auto attempt=[&](size_t key,double guess) {
                if (!lost || !recall(key,image,guess,8)) return;
                full|=std::abs(guess-angle)>circle/2;
                angle=guess;
                lost=false;
            };
            attempt(closest(angle),angle);
            for (double more:{0.,.12,-.12}) attempt(closest(ahead+more),ahead+more);
            for (int k=0;k<3;++k) { const size_t key=turnstile++%keys.size();attempt(key,keys[key].angle); }
            if (lost) return;
        }
        if (!full && std::abs(angle)>circle*.8) {
            const double sign=angle<0?-1:1;
            for (size_t key=0;key<std::min<size_t>(3,keys.size()) && !full;++key) {
                const auto before=tracks;
                double found=keys[key].angle;
                if (recall(key,image,found,3)) {
                    // Seeing the beginning again tells the exact size of the turn.
                    scale=(circle*sign+found)/angle;
                    full=true;
                }
                tracks=before;
            }
            full|=std::abs(angle)>circle*1.25;
        }
        if (keys.size()<200 && (std::abs(angle-keys.back().angle)>.07 || (tracks.size()<features/3 && std::abs(angle-keys.back().angle)>.015))) remember(image);
    }
};

Spinner::Spinner():data(std::make_unique<Data>()) {}
Spinner::~Spinner()=default;

SpinState Spinner::frame(const uint8_t* gray,int width,int height,double focal,const std::array<double,9>& rotation) {
    auto& d=*data;
    d.f=focal*width;
    d.middle={float(width-1)/2,float(height-1)/2};
    const auto image=pyramid(cv::Mat(height,width,CV_8U,const_cast<uint8_t*>(gray)).clone());
    if (d.started) d.next(image);
    else {
        d.r=M(rotation.data())*M(1,0,0,0,-1,0,0,0,-1);
        d.wait(image);
    }
    d.last=image;
    return {d.started,d.started && !d.lost,d.full,d.angle*d.scale,d.shift};
}
}
