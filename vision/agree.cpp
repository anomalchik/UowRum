#include "agree.hpp"
#include "surface.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>

namespace ur::sfm {
void separate(std::vector<float>& depth,const cv::Mat& rgb) {
    const int w=rgb.cols,h=rgb.rows;
    const int step=std::max(1,int(std::lround(std::max(w,h)/1600.))),border=6,reach=10;
    const cv::Mat z(h,w,CV_32F,depth.data());
    cv::Mat low,high,distance;
    cv::erode(z,low,{});cv::dilate(z,high,{});
    cv::Mat smooth(h,w,CV_8U);
    for (size_t u=0;u<depth.size();++u) smooth.data[u]=low.ptr<float>()[u]>0 && high.ptr<float>()[u]<1.02f*low.ptr<float>()[u];
    cv::distanceTransform(smooth,distance,cv::DIST_L2,3);
    std::vector<uint8_t> wrong(depth.size());
    surface::parallel(depth.size(),[&](size_t u) {
        if (!(depth[u]>0) || distance.ptr<float>()[u]>border*step) return;
        const int x=int(u%w),y=int(u/w);
        const auto& own=rgb.at<cv::Vec3b>(y,x);
        // Likeness to the same side, to its part away from the edge, and to what lies behind.
        std::array<float,3> like{};
        std::array<int,3> count{};
        for (int b=-reach;b<=reach;++b) for (int a=-reach;a<=reach;++a) {
            const int px=x+a*step,py=y+b*step;
            if ((!a && !b) || px<0 || py<0 || px>=w || py>=h) continue;
            const size_t at=size_t(py)*w+px;
            const float other=depth[at];
            if (other>0 && other<.98f*depth[u]) continue; // something in front of both
            const auto& c=rgb.at<cv::Vec3b>(py,px);
            const int dr=c[0]-own[0],dg=c[1]-own[1],db=c[2]-own[2];
            const float k=std::exp(-float(dr*dr+dg*dg+db*db)/600);
            const bool behind=!(other>0) || other>1.02f*depth[u];
            const int kind=behind?2:0;
            like[kind]+=k;++count[kind];
            if (!behind && distance.ptr<float>()[at]>border*step) { like[1]+=k;++count[1]; }
        }
        if (count[2]*10<count[0]+count[2]) return;
        // Wrong pixels support each other, so prefer the inside of the subject. Thin bars have none.
        const int same=count[1]>=8;
        const float inside=like[same]/std::max(1,count[same]),outside=like[2]/count[2];
        wrong[u]=outside>.2f && outside>2.5f*inside;
    });
    for (size_t u=0;u<depth.size();++u) if (wrong[u]) depth[u]=0;
}
void agree(const std::vector<Camera>& cams,const std::vector<std::vector<size_t>>& neighbours,const DepthStore& maps,
           int rounds,const std::function<void(double)>& progress) {
    // Both maps see the same place, whichever of them chose the other.
    auto around=neighbours;
    for (size_t i=0;i<neighbours.size();++i) for (auto j:neighbours[i]) around[j].push_back(i);
    size_t total=0,done=0;
    for (auto& list:around) {
        std::ranges::sort(list);
        list.erase(std::ranges::unique(list).begin(),list.end());
        total+=rounds*!list.empty();
    }
    for (int round=0;round<rounds;++round) {
        for (size_t i=0;i<around.size();++i) {
            if (around[i].empty()) continue;
            const auto& a=cams[i];
            const auto [w,h]=a.k.size;
            auto z=maps.load(i);
            cv::Mat shift(int(h),int(w),CV_32F,cv::Scalar(0)),weight(int(h),int(w),CV_32F);
            for (size_t u=0;u<z.size();++u) weight.ptr<float>()[u]=z[u]>0?1.f:0.f; // The map votes for itself.
            for (auto j:around[i]) {
                const auto other=maps.load(j);
                const auto& b=cams[j];
                const M r=b.r*a.r.t();
                const V t=b.t-r*a.t;
                const auto width=b.k.size.width,height=b.k.size.height;
                surface::parallel(z.size(),[&](size_t u) {
                    if (!(z[u]>0)) return;
                    const double d=z[u];
                    const V q=r*V((double(u%w)-a.k.cx)*d/a.k.fx,(double(u/w)-a.k.cy)*d/a.k.fy,d)+t;
                    if (!(q[2]>0)) return;
                    const double x=b.k.fx*q[0]/q[2]+b.k.cx,y=b.k.fy*q[1]/q[2]+b.k.cy;
                    if (!(x>=0 && y>=0 && x<width-1. && y<height-1.)) return;
                    const auto l=size_t(x),top=size_t(y);
                    const float* p=other.data()+top*width+l;
                    const float near=std::min({p[0],p[1],p[width],p[width+1]}),far=std::max({p[0],p[1],p[width],p[width+1]});
                    if (!(near>0) || far>1.01f*near) return;
                    const double s=x-l,v=y-top;
                    const double seen=(1-v)*((1-s)*p[0]+s*p[1])+v*((1-s)*p[width]+s*p[width+1]);
                    const double step=seen/q[2]-1;
                    if (std::abs(step)>.012) return;
                    const float k=float(std::exp(-step*step/(.006*.006)));
                    shift.ptr<float>()[u]+=float(k*step);
                    weight.ptr<float>()[u]+=k;
                });
            }
            // Only the smooth part of the difference is trusted; finer relief belongs to the map itself.
            const double sigma=std::max(w,h)/320.;
            cv::GaussianBlur(shift,shift,{},sigma);
            cv::GaussianBlur(weight,weight,{},sigma);
            for (size_t u=0;u<z.size();++u) if (z[u]>0)
                z[u]*=1+shift.ptr<float>()[u]/std::max(weight.ptr<float>()[u],1e-6f);
            maps.store(i,z);
            if (progress) progress(double(++done)/total);
        }
        maps.commit();
    }
}
}
