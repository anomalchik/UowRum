#include "lens.hpp"
#include <algorithm>

namespace ur::sfm {
namespace {
double radial(const LensFit::Group& g,double d) { return 1+d*(g.k1+g.k2*d); }
// Huber threshold: two pixels of a 12 megapixel photograph.
double noise(const Camera& c) { return 2*std::max(1.,std::max(c.k.size.width,c.k.size.height)/4096.); }
}
bool LensFit::valid() const {
    for (const auto& g:groups)
        if (!(std::abs(g.common)<=.1 && std::abs(g.k1)<=.5 && std::abs(g.k2)<=.5)) return false;
    for (size_t i=0;i<cameras.size();++i) {
        const auto& k=cameras[i].k;
        const auto [common,k1,k2]=groups[group[i]];
        if (!(std::abs(offsets[i])<=.075)) return false;
        const double x=std::max(k.cx,k.size.width-1-k.cx)/k.fx;
        const double y=std::max(k.cy,k.size.height-1-k.cy)/k.fy;
        // Minimum derivative of r*(1+k1*r^2+k2*r^4) up to the corner.
        double d=x*x+y*y;
        if (k2>0) d=std::clamp(-.3*k1/k2,0.,d);
        if (!(1+3*k1*d+5*k2*d*d>.25)) return false;
    }
    return true;
}
double lensCost(const LensFit& s,std::span<const Track> tracks,std::vector<double>* errors) {
    double sum=0;
    for (const auto& g:s.groups) sum+=400*g.common*g.common+100*(g.k1*g.k1+g.k2*g.k2);
    for (double f:s.offsets) sum+=10000*f*f;
    for (size_t i=0;i<tracks.size();++i) for (const auto& o:tracks[i]) {
        const auto& c=s.cameras[o.frame];
        const V v=c.r*s.points[i]+c.t;
        if (!(v[2]>1e-8)) return std::numeric_limits<double>::infinity();
        const double x=v[0]/v[2],y=v[1]/v[2],r=x*x+y*y,d=radial(s.groups[s.group[o.frame]],r);
        const double e=std::hypot(c.k.fx*x*d+c.k.cx-o.pixel.x,c.k.fy*y*d+c.k.cy-o.pixel.y);
        if (errors) errors->push_back(e);
        const double h=noise(c);
        sum+=e<=h?e*e:h*(2*e-h);
    }
    return sum;
}
namespace {
struct Block {
    M inverse;
    V rhs{};
    std::vector<std::pair<int,V>> cross;
};
// Each observation touches seven camera variables and three of its lens.
// Retain the shared columns when eliminating the landmark.
bool update(LensFit& s,std::span<const Track> tracks,size_t anchor,double lambda) {
    const int shared=int(s.cameras.size())*7,n=shared+3*int(s.groups.size());
    cv::Mat H=cv::Mat::zeros(n,n,CV_64F),b=cv::Mat::zeros(n,1,CV_64F);
    auto prior=[&](int i,double w,double value){ H.at<double>(i,i)=w;b.at<double>(i)=-w*value; };
    for (int i=0;i<int(s.groups.size());++i) {
        prior(shared+3*i,400,s.groups[i].common);
        prior(shared+3*i+1,100,s.groups[i].k1);
        prior(shared+3*i+2,100,s.groups[i].k2);
    }
    for (int i=0;i<shared/7;++i) {
        prior(i*7+6,10000,s.offsets[i]);
        // Fixed poses have no Jacobian columns. Pin their zero increments
        // so a partially registered series still has a solvable system.
        if (size_t(i)==anchor || !s.cameras[i].active)
            for (int j=0;j<6;++j) prior(i*7+j,1,0);
    }
    std::vector<Block> blocks(tracks.size());
    for (size_t i=0;i<tracks.size();++i) {
        auto& block=blocks[i];
        M h=M::zeros();
        std::vector<std::pair<size_t,size_t>> lenses; // Lens and the start of its three columns.
        auto columns=[&](size_t lens) {
            for (auto [id,at]:lenses) if (id==lens) return at;
            const size_t at=block.cross.size();
            for (int j=0;j<3;++j) block.cross.emplace_back(shared+3*int(lens)+j,V{});
            lenses.emplace_back(lens,at);
            return at;
        };
        for (const auto& o:tracks[i]) {
            const auto& c=s.cameras[o.frame];
            const auto& k=c.k;
            const auto lens=s.group[o.frame];
            const auto& own=s.groups[lens];
            const size_t common=columns(lens);
            const V v=c.r*s.points[i]+c.t;
            const double z=v[2],x=v[0]/z,y=v[1]/z,d=x*x+y*y;
            const double a=radial(own,d),g=2*own.k1+4*own.k2*d;
            const cv::Vec2d q(k.fx*x,k.fy*y);
            const cv::Vec2d e=cv::Vec2d(o.pixel.x-k.cx,o.pixel.y-k.cy)-a*q;
            const double w=std::min(1.,noise(c)/std::max(1e-12,cv::norm(e)));
            const auto D=cv::Matx22d(k.fx*(a+g*x*x),k.fx*g*x*y,k.fy*g*x*y,k.fy*(a+g*y*y))*
                         cv::Matx23d(1,0,-x,0,1,-y)*(1./z);
            const auto jp=D*c.r;
            h+=w*(jp.t()*jp);
            block.rhs+=w*(jp.t()*e);
            const auto pose=D*cv::Matx<double,3,6>{0,z,-v[1],1,0,0,-z,0,v[0],0,1,0,v[1],-v[0],0,0,0,1};
            std::array<cv::Vec2d,10> j{};
            if (o.frame!=anchor) for (int l=0;l<6;++l) j[l]={pose(0,l),pose(1,l)};
            j[6]=j[7]=a*q;j[8]=d*q;j[9]=d*d*q;
            auto col=[&](int l){return l<7?int(o.frame)*7+l:shared+3*int(lens)+l-7;};
            for (int l=0;l<10;++l) {
                const int u=col(l);
                b.at<double>(u)+=w*j[l].dot(e);
                auto row=H.ptr<double>(u);
                for (int m=0;m<10;++m) row[col(m)]+=w*j[l].dot(j[m]);
                row[u]+=lambda*w*j[l].dot(j[l]);
                const V cross=w*(jp.t()*j[l]);
                if (l<7) block.cross.emplace_back(u,cross);
                else block.cross[common+l-7].second+=cross;
            }
        }
        for (int j=0;j<3;++j) h(j,j)+=lambda*(1+h(j,j));
        block.inverse=h.inv(cv::DECOMP_CHOLESKY);
        for (const auto& [u,a]:block.cross) {
            const V left=block.inverse*a;
            b.at<double>(u)-=left.dot(block.rhs);
            auto row=H.ptr<double>(u);
            for (const auto& [v,d]:block.cross) row[v]-=left.dot(d);
        }
    }
    cv::Mat delta;
    if (!cv::solve(H,b,delta,cv::DECOMP_CHOLESKY) || !cv::checkRange(delta)) return false;
    auto dx=delta.ptr<double>();
    for (size_t i=0;i<s.groups.size();++i) {
        auto& g=s.groups[i];
        const auto p=dx+shared+3*i;
        g.common+=p[0];g.k1+=p[1];g.k2+=p[2];
    }
    for (size_t i=0;i<s.cameras.size();++i) {
        auto& c=s.cameras[i];
        const auto p=dx+i*7;
        s.offsets[i]+=p[6];
        const double scale=std::exp(dx[shared+3*s.group[i]]+p[6]);
        c.k.fx*=scale;c.k.fy*=scale;
        M dr;
        cv::Rodrigues(V(p),dr);
        c.r=dr*c.r;c.t=dr*c.t+V(p+3);
    }
    for (size_t i=0;i<blocks.size();++i) {
        auto& block=blocks[i];
        for (const auto& [u,a]:block.cross) block.rhs-=dx[u]*a;
        s.points[i]+=block.inverse*block.rhs;
    }
    return s.valid();
}
}
LensReport refineLens(LensFit& s,std::span<const Track> tracks,size_t anchor,int iterations) {
    double previous=lensCost(s,tracks),lambda=1e-4;
    LensReport report{previous,previous,0};
    for (int i=0;i<iterations;++i) {
        auto trial=s;
        if (update(trial,tracks,anchor,lambda)) {
            const double next=lensCost(trial,tracks);
            if (next<previous) {
                s=std::move(trial);++report.steps;
                const double improvement=previous-next;
                previous=next;
                if (improvement<1e-7*previous) break;
                lambda=std::max(1e-9,lambda*.25);
                continue;
            }
        }
        lambda*=10;
    }
    report.after=previous;
    return report;
}
}
