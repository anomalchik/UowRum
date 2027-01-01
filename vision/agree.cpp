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
    static const auto likeness=[] {
        std::vector<float> values(3*255*255+1);
        for (size_t i=0;i<values.size();++i) values[i]=std::exp(-float(i)/600);
        return values;
    }();
    surface::parallel(depth.size(),[&](size_t u) {
        if (!(depth[u]>0) || distance.ptr<float>()[u]>border*step) return;
        const int x=int(u%w),y=int(u/w);
        const auto& own=rgb.at<cv::Vec3b>(y,x);
        // Most pixels beside a small step have almost nothing behind them, and a true edge looks different there.
        const float front=.98f*depth[u],far=1.02f*depth[u];
        const int left=std::max(-reach,-(x/step)),right=std::min(reach,(w-1-x)/step);
        const int top=std::max(-reach,-(y/step)),bottom=std::min(reach,(h-1-y)/step);
        const auto alike=[&](size_t at) {
            const auto& c=rgb.at<cv::Vec3b>(int(at/w),int(at%w));
            const int dr=c[0]-own[0],dg=c[1]-own[1],db=c[2]-own[2];
            return likeness[size_t(dr*dr+dg*dg+db*db)];
        };
        int all=-1,back=0;
        for (int b=top;b<=bottom;++b) {
            const float* row=depth.data()+u+ptrdiff_t(b)*step*w;
            for (int a=left;a<=right;++a) {
                const float other=row[a*step];
                const int empty=!(other>0),behind=empty|int(other>far);
                all+=empty|int(other>=front);
                back+=behind;
            }
        }
        if (back*10<all) return;
        float outside=0;
        for (int b=top;b<=bottom;++b) for (int a=left;a<=right;++a) {
            const size_t at=u+ptrdiff_t(b)*step*w+a*step;
            if (!(depth[at]>0) || depth[at]>far) outside+=alike(at);
        }
        outside/=back;
        if (!(outside>.2f)) return;
        // Likeness to the same side and to its part away from the edge.
        std::array<float,2> like{};
        std::array<int,2> count{};
        for (int b=top;b<=bottom;++b) for (int a=left;a<=right;++a) {
            const size_t at=u+ptrdiff_t(b)*step*w+a*step;
            if (at==u || !(depth[at]>=front && depth[at]<=far)) continue;
            const float k=alike(at);
            like[0]+=k;++count[0];
            if (distance.ptr<float>()[at]>border*step) { like[1]+=k;++count[1]; }
        }
        // Wrong pixels support each other, so prefer the inside of the subject. Thin bars have none.
        const int same=count[1]>=8;
        wrong[u]=outside>2.5f*like[same]/std::max(1,count[same]);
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
    RecentMaps recent(maps.load);
    for (int round=0;round<rounds;++round) {
        for (size_t i=0;i<around.size();++i) {
            if (around[i].empty()) continue;
            const auto& a=cams[i];
            const auto [w,h]=a.k.size;
            auto z=*recent.get(i);
            // Only the smooth part of the difference is trusted; finer relief belongs to the map itself.
            // A smooth field needs no more than a few samples per sigma.
            const double sigma=std::max(w,h)/320.;
            const size_t step=std::max<size_t>(1,size_t(std::lround(sigma/2.5)));
            const size_t columns=(w+step-1)/step,lines=(h+step-1)/step;
            cv::Mat shift(int(lines),int(columns),CV_32F,cv::Scalar(0)),weight(int(lines),int(columns),CV_32F);
            for (size_t y=0;y<lines;++y) for (size_t x=0;x<columns;++x)
                weight.ptr<float>()[y*columns+x]=z[y*step*w+x*step]>0?1.f:0.f; // The map votes for itself.
            for (size_t first=0;first<around[i].size();first+=4) {
                struct Other { RecentMaps::Map map;const Camera* b;M r;V t; };
                std::vector<Other> others;
                for (size_t k=first;k<std::min(first+4,around[i].size());++k) {
                    const auto& b=cams[around[i][k]];
                    const M r=b.r*a.r.t();
                    others.push_back({recent.get(around[i][k]),&b,r,b.t-r*a.t});
                }
                surface::parallel(lines,[&](size_t line) {
                    for (size_t column=0;column<columns;++column) {
                        const double d=z[line*step*w+column*step];
                        if (!(d>0)) continue;
                        const V p((double(column*step)-a.k.cx)*d/a.k.fx,(double(line*step)-a.k.cy)*d/a.k.fy,d);
                        const size_t u=line*columns+column;
                        for (const auto& [map,b,r,t]:others) {
                            const auto width=b->k.size.width,height=b->k.size.height;
                            const V q=r*p+t;
                            if (!(q[2]>0)) continue;
                            const double x=b->k.fx*q[0]/q[2]+b->k.cx,y=b->k.fy*q[1]/q[2]+b->k.cy;
                            if (!(x>=0 && y>=0 && x<width-1. && y<height-1.)) continue;
                            const auto l=size_t(x),top=size_t(y);
                            const float* o=map->data()+top*width+l;
                            const float near=std::min({o[0],o[1],o[width],o[width+1]}),far=std::max({o[0],o[1],o[width],o[width+1]});
                            if (!(near>0) || far>1.01f*near) continue;
                            const double s=x-l,v=y-top;
                            const double seen=(1-v)*((1-s)*o[0]+s*o[1])+v*((1-s)*o[width]+s*o[width+1]);
                            const double apart=seen/q[2]-1;
                            if (std::abs(apart)>.012) continue;
                            const float k=float(std::exp(-apart*apart/(.006*.006)));
                            shift.ptr<float>()[u]+=float(k*apart);
                            weight.ptr<float>()[u]+=k;
                        }
                    }
                },16);
            }
            cv::GaussianBlur(shift,shift,{},sigma/step);
            cv::GaussianBlur(weight,weight,{},sigma/step);
            surface::parallel(h,[&](size_t y) {
                const size_t top=y/step,low=std::min(top+1,lines-1);
                const float v=float(y%step)/step;
                for (size_t x=0;x<w;++x) if (auto& d=z[y*w+x];d>0) {
                    const size_t l=x/step,r=std::min(l+1,columns-1);
                    const float s=float(x%step)/step;
                    const auto at=[&](const cv::Mat& m) {
                        const float *up=m.ptr<float>()+top*columns,*down=m.ptr<float>()+low*columns;
                        return (1-v)*((1-s)*up[l]+s*up[r])+v*((1-s)*down[l]+s*down[r]);
                    };
                    d*=1+at(shift)/std::max(at(weight),1e-6f);
                }
            },16);
            maps.store(i,z);
            if (progress) progress(double(++done)/total);
        }
        maps.commit();
        recent.clear();
    }
}
}
