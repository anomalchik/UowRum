#include "scene.hpp"
#include <algorithm>

namespace ur::sfm {
namespace {
using Cross=cv::Matx<double,6,3>;
using Twist=cv::Vec<double,6>;
struct PointBlock {
    M inverse{};
    V rhs{};
    V focalCross{};
    std::vector<std::pair<int,Cross>> cross;
};

// Huber loss in original pixels, evaluated on exactly the same observations
// before and after a trial step. Never accept a step behind a camera.
constexpr double focalPrior=400.; // log-scale standard deviation 0.05 at 1 px noise
double cost(const Scene& s) {
    double sum=focalPrior*s.logFocalScale*s.logFocalScale;
    for (const auto& p : s.points) for (const auto& o : p.inliers) {
        const auto& c=s.cameras[o.frame];
        const auto e=c.error(p.xyz,o.pixel),h=c.limit()*0.4;
        sum+=e<h ? e*e : h*(2*e-h);
    }
    return sum;
}

bool step(Scene& s,const std::vector<int>& index,int dim,double lambda,bool refineFocal) {
    cv::Mat system=cv::Mat::zeros(dim,dim,CV_64F);
    cv::Mat rhs=cv::Mat::zeros(dim,1,CV_64F);
    const int f=dim-1;
    if (refineFocal) {
        system.at<double>(f,f)=focalPrior;
        rhs.at<double>(f)=-focalPrior*s.logFocalScale;
    }
    std::vector<PointBlock> blocks(s.points.size());
    for (size_t id=0;id<s.points.size();++id) {
        const auto& p=s.points[id];
        if (p.inliers.empty()) continue;
        auto& block=blocks[id];
        M pointH=M::zeros();
        for (const auto& o : p.inliers) {
            const auto& c=s.cameras[o.frame];
            const V v=c.r*p.xyz+c.t;
            const double x=v[0],y=v[1],z=v[2];
            const double u=c.k.fx/z,w=c.k.fy/z;
            const cv::Vec2d residual(o.pixel.x-c.k.cx-u*x,o.pixel.y-c.k.cy-w*y);
            const double weight=std::min(1.,0.4*c.limit()/std::max(1e-12,cv::norm(residual)));
            const cv::Matx23d projection(u,0,-u*x/z,0,w,-w*y/z);
            const auto jp=projection*c.r;
            pointH+=weight*(jp.t()*jp);
            block.rhs+=weight*(jp.t()*residual);
            // A single log focal scale shared by all views, including the anchor.
            const cv::Vec2d jf(u*x,w*y);
            if (refineFocal) {
                system.at<double>(f,f)+=(1.+lambda)*weight*jf.dot(jf);
                rhs.at<double>(f)+=weight*jf.dot(residual);
                block.focalCross+=weight*(jp.t()*jf);
            }
            const auto offset=index[o.frame];
            if (offset<0) continue;
            // Left perturbation of world-to-camera pose: [-[v]x | I].
            const auto jc=projection*cv::Matx<double,3,6>{
                0,z,-y,1,0,0, -z,0,x,0,1,0, y,-x,0,0,0,1};
            const auto cc=weight*(jc.t()*jc);
            const auto cr=weight*(jc.t()*residual);
            if (refineFocal) {
                const auto cf=weight*(jc.t()*jf);
                for (int i=0;i<6;++i) {
                    system.at<double>(offset+i,f)+=cf[i];
                    system.at<double>(f,offset+i)+=cf[i];
                }
            }
            block.cross.emplace_back(offset,weight*(jc.t()*jp));
            for (int i=0;i<6;++i) {
                rhs.at<double>(offset+i)+=cr[i];
                auto row=system.ptr<double>(offset+i)+offset;
                for (int j=0;j<6;++j) row[j]+=cc(i,j);
                row[i]+=lambda*cc(i,i);
            }
        }
        for (int i=0;i<3;++i) pointH(i,i)+=lambda*(1.+pointH(i,i));
        block.inverse=pointH.inv(cv::DECOMP_CHOLESKY);
        // Eliminate the 3D point before solving the smaller camera system.
        if (refineFocal) {
            const auto left=block.inverse*block.focalCross;
            rhs.at<double>(f)-=left.dot(block.rhs);
            system.at<double>(f,f)-=left.dot(block.focalCross);
            for (const auto& [i,a] : block.cross) {
                const auto correction=a*left;
                for (int u=0;u<6;++u) {
                    system.at<double>(i+u,f)-=correction[u];
                    system.at<double>(f,i+u)-=correction[u];
                }
            }
        }
        for (const auto& [i,a] : block.cross) {
            const Cross left=a*block.inverse;
            const auto delta=left*block.rhs;
            for (int u=0;u<6;++u) rhs.at<double>(i+u)-=delta[u];
            for (const auto& [j,b] : block.cross) {
                const auto correction=left*b.t();
                for (int u=0;u<6;++u) {
                    auto row=system.ptr<double>(i+u)+j;
                    for (int v=0;v<6;++v) row[v]-=correction(u,v);
                }
            }
        }
    }
    cv::Mat delta;
    if (!cv::solve(system,rhs,delta,cv::DECOMP_CHOLESKY) || !cv::checkRange(delta)) return false;
    const auto* data=delta.ptr<double>();
    if (refineFocal) {
        s.logFocalScale+=data[f];
        const double scale=std::exp(s.logFocalScale);
        if (!(scale>=0.9 && scale<=1.1)) return false;
        for (auto& c : s.cameras) {
            c.k.fx*=std::exp(data[f]);
            c.k.fy*=std::exp(data[f]);
        }
    }
    for (size_t i=0;i<s.cameras.size();++i) {
        if (index[i]<0) continue;
        auto& c=s.cameras[i];
        M rotation;
        cv::Rodrigues(V(data+index[i]),rotation);
        c.r=rotation*c.r;
        c.t=rotation*c.t+V(data+index[i]+3);
    }
    // First camera is the origin. Fix the remaining scale gauge by restoring
    // the unit seed baseline after each joint update.
    const double baseline=cv::norm(s.cameras[s.second].t);
    if (!(baseline>1e-8)) return false;
    for (auto& c : s.cameras) c.t/=baseline;
    for (size_t id=0;id<s.points.size();++id) {
        auto& p=s.points[id];
        if (p.inliers.empty()) continue;
        auto& block=blocks[id];
        if (refineFocal) block.rhs-=block.focalCross*data[f];
        for (const auto& [offset,a] : block.cross)
            block.rhs-=a.t()*Twist(data+offset);
        p.xyz=(p.xyz+block.inverse*block.rhs)/baseline;
    }
    return true;
}
}

size_t adjust(Scene& scene,int iterations,bool refineFocal) {
    int dim=0;
    std::vector<int> index(scene.cameras.size(),-1);
    for (size_t i=0;i<index.size();++i) {
        if (i==scene.anchor || !scene.cameras[i].active) continue;
        index[i]=dim;
        dim+=6;
    }
    double previous=cost(scene),lambda=0.0001;
    size_t accepted=0;
    for (int k=0;k<iterations && previous>1e-12;++k) {
        auto trial=scene;
        if (step(trial,index,dim+int(refineFocal),lambda,refineFocal)) {
            const double next=cost(trial);
            if (next<previous) {
                scene=std::move(trial);
                ++accepted;
                if (previous-next<previous*1e-6) break;
                previous=next;
                lambda=std::max(1e-9,lambda/3);
                continue;
            }
        }
        lambda*=10;
    }
    return accepted;
}
}
