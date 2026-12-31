#pragma once
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

// Following small patches from one picture to another; shared by the trackers of the capture screen.
namespace ur::follower {
using P=cv::Point2f;
using Pyramid=std::vector<cv::Mat>;
constexpr int half=5,levels=4;

inline Pyramid pyramid(const cv::Mat& image) {
    Pyramid out{image};
    while (int(out.size())<levels) {
        cv::Mat small;
        cv::pyrDown(out.back(),small);
        out.push_back(small);
    }
    return out;
}
inline bool inside(const cv::Mat& m,P p,float edge) { return p.x>=edge && p.y>=edge && p.x<m.cols-1-edge && p.y<m.rows-1-edge; }

struct Patch {
    static constexpr int side=2*half+1,area=side*side;
    float v[area];
    float mean{},spread{};
    Patch(const cv::Mat& m,P p) {
        const int x0=int(std::floor(p.x)),y0=int(std::floor(p.y));
        const float a=p.x-float(x0),b=p.y-float(y0);
        int k=0;
        for (int y=-half;y<=half;++y) {
            const uint8_t* r=m.ptr(y0+y)+x0;
            const uint8_t* s=m.ptr(y0+y+1)+x0;
            for (int x=-half;x<=half;++x) v[k++]=(1-b)*((1-a)*r[x]+a*r[x+1])+b*((1-a)*s[x]+a*s[x+1]);
        }
        for (float f:v) mean+=f;
        mean/=area;
        for (float f:v) spread+=(f-mean)*(f-mean);
        spread=std::sqrt(spread);
    }
};

// Moves q, the guess in b, to the place that looks like p in a. Brightness may change.
inline bool follow(const Pyramid& a,P p,const Pyramid& b,P& q) {
    P at=q;
    float likeness=0;
    for (int level=levels-1;level>=0;--level) {
        const float scale=1.f/float(1<<level);
        const P from=p*scale;
        P to=at*scale;
        const auto& source=a[size_t(level)];
        const auto& target=b[size_t(level)];
        if (!inside(source,from,half+2) || !inside(target,to,half+2)) {
            if (level) continue;
            return false;
        }
        const Patch patch(source,from),left(source,from-P(1,0)),right(source,from+P(1,0)),up(source,from-P(0,1)),down(source,from+P(0,1));
        float gx[Patch::area],gy[Patch::area],xx=0,xy=0,yy=0,mx=0,my=0;
        for (int k=0;k<Patch::area;++k) { gx[k]=(right.v[k]-left.v[k])/2;gy[k]=(down.v[k]-up.v[k])/2;mx+=gx[k];my+=gy[k]; }
        mx/=Patch::area;my/=Patch::area;
        for (int k=0;k<Patch::area;++k) { gx[k]-=mx;gy[k]-=my;xx+=gx[k]*gx[k];xy+=gx[k]*gy[k];yy+=gy[k]*gy[k]; }
        const float det=xx*yy-xy*xy;
        if (det<1e-3f*(xx+yy)*(xx+yy) || xx+yy<Patch::area) {
            if (level) continue;
            return false;
        }
        for (int step=0;step<12;++step) {
            const Patch now(target,to);
            const float gain=now.spread>1e-3f?patch.spread/now.spread:1;
            float ex=0,ey=0;
            for (int k=0;k<Patch::area;++k) {
                const float e=patch.v[k]-patch.mean-gain*(now.v[k]-now.mean);
                ex+=e*gx[k];ey+=e*gy[k];
            }
            const P move((yy*ex-xy*ey)/det,(xx*ey-xy*ex)/det);
            to+=move;
            if (!inside(target,to,half+2)) {
                if (level) break;
                return false;
            }
            if (move.dot(move)<4e-4f) break;
        }
        if (!inside(target,to,half+2)) continue;
        if (!level) {
            const Patch now(target,to);
            for (int k=0;k<Patch::area;++k) likeness+=(patch.v[k]-patch.mean)*(now.v[k]-now.mean);
            likeness/=std::max(1e-3f,patch.spread*now.spread);
        }
        at=to*(1/scale);
    }
    if (likeness<.8f) return false;
    q=at;
    return true;
}
}
