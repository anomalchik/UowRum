#include "refine.hpp"
#include <uowrum/io.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>

namespace ur::surface {
namespace {
using namespace sfm;
constexpr size_t seenLimit=16,sourceLimit=5;
constexpr int planes=13,radius=4,samples=(2*radius+1)*(2*radius+1);
struct Photo {
    cv::Mat gray;
    Pinhole k;
};
struct Seen { float score{}; uint32_t view{}; };
using Patch=std::array<float,samples>;

// Zero mean and unit length, or false when the patch leaves the photo or its mask.
bool sample(const Photo& photo,V q,V du,V dv,Patch& patch,float& contrast) {
    if (!(q[2]>0)) return false;
    const auto& k=photo.k;
    const double iz=1/q[2],x=q[0]*iz,y=q[1]*iz;
    const float ux=float(k.fx*iz*(du[0]-x*du[2])),uy=float(k.fy*iz*(du[1]-y*du[2]));
    const float vx=float(k.fx*iz*(dv[0]-x*dv[2])),vy=float(k.fy*iz*(dv[1]-y*dv[2]));
    const float cx=float(k.fx*x+k.cx),cy=float(k.fy*y+k.cy);
    const float ex=radius*(std::abs(ux)+std::abs(vx)),ey=radius*(std::abs(uy)+std::abs(vy));
    const auto& g=photo.gray;
    if (!(cx-ex>=0 && cy-ey>=0 && cx+ex<g.cols-1.01f && cy+ey<g.rows-1.01f)) return false;
    float sum=0,square=0;
    int i=0;
    for (int b=-radius;b<=radius;++b) for (int a=-radius;a<=radius;++a) {
        const float u=cx+a*ux+b*vx,v=cy+a*uy+b*vy;
        const int l=int(u),t=int(v);
        const float s=u-l,r=v-t;
        const uint8_t* p=g.data+t*g.step+l;
        const uint8_t* n=p+g.step;
        if (!p[0] || !p[1] || !n[0] || !n[1]) return false;
        const float value=(1-r)*((1-s)*p[0]+s*p[1])+r*((1-s)*n[0]+s*n[1]);
        patch[i++]=value;sum+=value;square+=value*value;
    }
    const float mean=sum/samples,variance=std::max(0.f,square-sum*mean);
    contrast=std::sqrt(variance/samples);
    // The constant keeps sensor noise on a flat area from looking like texture.
    const float scale=1/std::sqrt(variance+samples*2.f);
    for (auto& value:patch) value=(value-mean)*scale;
    return true;
}
}

Refiner makeRefiner(const Project& project,const std::vector<Camera>& cams,const std::vector<size_t>& maps,
                    std::function<std::vector<float>(size_t)> depths,bool masks,double step,uint32_t side,Progress progress) {
    auto pyramid=std::make_shared<std::array<std::vector<Photo>,2>>();
    for (auto& level:*pyramid) level.resize(cams.size());
    size_t loaded=0;
    for (auto i:maps) {
        const auto& view=project.views[i];
        auto image=loadImage(view,masks);
        const cv::Size raw(int(view.size.width),int(view.size.height));
        cv::Mat gray;
        cv::cvtColor(cv::Mat(raw,CV_8UC3,image.rgb.data()),gray,cv::COLOR_RGB2GRAY);
        const double full=std::min(1.,double(side)/std::max(raw.width,raw.height));
        for (int level=0;level<2;++level) {
            const double scale=full*(level?1.:.5);
            const Size size{uint32_t(std::lround(raw.width*scale)),uint32_t(std::lround(raw.height*scale))};
            auto& out=(*pyramid)[level][i];
            out.k=cams[i].k.resized(size);
            const cv::Size target(int(size.width),int(size.height));
            cv::resize(gray,out.gray,target,0,0,cv::INTER_AREA);
            cv::max(out.gray,1,out.gray);
            if (masks) {
                cv::Mat mask;
                cv::resize(cv::Mat(raw,CV_8U,image.mask.data()),mask,target,0,0,cv::INTER_AREA);
                out.gray.setTo(0,mask<200);
            }
        }
        progress.range(0,.3).count(++loaded,maps.size());
    }
    return [=,&cams,&maps](const std::vector<Vertex>& vertices,const std::vector<V>& normals,double range,bool fine,
                          double fraction,std::vector<float>& offset,std::vector<float>& trust) {
        const size_t count=vertices.size();
        std::vector<std::array<Seen,seenLimit>> seen(count);
        for (auto i:maps) {
            const auto z=depths(i);
            const auto& c=cams[i];
            const auto& k=c.k;
            parallel(count,[&](size_t j) {
                const V p=c.r*(vertices[j].p*step)+c.t;
                if (!(p[2]>0)) return;
                const double x=k.fx*p[0]/p[2]+k.cx+.5,y=k.fy*p[1]/p[2]+k.cy+.5;
                if (!(x>=1 && y>=1 && x+1<k.size.width && y+1<k.size.height)) return;
                const double facing=-(c.r*normals[j]).dot(p)/cv::norm(p);
                if (facing<=.35) return;
                // A pixel without its own depth is still usable next to a measured one.
                double error=1;
                for (int b=-1;b<=1;++b) for (int a=-1;a<=1;++a)
                    error=std::min(error,std::abs(z[size_t(y+b)*k.size.width+size_t(x+a)]/p[2]-1.));
                if (error>=.01) return;
                const float score=float(facing*facing*k.fx/p[2]);
                auto& list=seen[j];
                auto worst=std::min_element(list.begin(),list.end(),[](auto a,auto b){return a.score<b.score;});
                if (score>worst->score) *worst={score,uint32_t(i)};
            });
        }
        offset.assign(count,0);trust.assign(count,0);
        const auto& photos=(*pyramid)[fine?1:0];
        parallel(count,[&](size_t j) {
            auto list=seen[j];
            std::sort(list.begin(),list.end(),[](auto a,auto b){return a.score>b.score;});
            if (!(list[1].score>0)) return;
            const V p=vertices[j].p*step,n=normals[j];
            const V ray=cv::normalize(cams[list[0].view].center()-p);
            struct Source { float weight; uint32_t view; };
            std::array<Source,seenLimit> sources{};
            size_t used=0;
            for (size_t l=1;l<seenLimit && list[l].score>0;++l) {
                const V other=cv::normalize(cams[list[l].view].center()-p);
                const double angle=std::acos(std::clamp(ray.dot(other),-1.,1.))*180/CV_PI;
                const double w=std::min(angle/12,1.)*std::clamp((55-angle)/25,0.,1.)*list[l].score/list[0].score;
                if (w>.05) sources[used++]={float(w),list[l].view};
            }
            std::sort(sources.begin(),sources.begin()+used,[](auto a,auto b){return a.weight>b.weight;});
            used=std::min(used,sourceLimit);
            if (!used) return;
            const auto& first=photos[list[0].view];
            const double pixel=(cams[list[0].view].r*p+cams[list[0].view].t)[2]/first.k.fx;
            const V across=cv::normalize(std::abs(n[0])<.7?n.cross(V(1,0,0)):n.cross(V(0,1,0)));
            const V du=across*pixel,dv=n.cross(across)*pixel;
            std::array<Patch,planes> reference;
            float contrast=0;
            auto project=[&](uint32_t view,int plane,Patch& patch,float& c) {
                const auto& cam=cams[view];
                const double shift=range*step*vertices[j].scale*(plane-planes/2)/(planes/2);
                return sample(photos[view],cam.r*(p+n*shift)+cam.t,cam.r*du,cam.r*dv,patch,c);
            };
            for (int l=0;l<planes;++l) {
                float c;
                if (!project(list[0].view,l,reference[l],c)) return;
                if (l==planes/2) contrast=c;
            }
            std::array<float,planes> total{};
            float weight=0;
            for (size_t s=0;s<used;++s) {
                std::array<float,planes> ncc;
                Patch patch;
                float c;
                bool valid=true;
                for (int l=0;l<planes && valid;++l) {
                    if ((valid=project(sources[s].view,l,patch,c))) {
                        float dot=0;
                        for (int a=0;a<samples;++a) dot+=patch[a]*reference[l][a];
                        ncc[l]=dot;
                    }
                }
                if (!valid) continue;
                weight+=sources[s].weight;
                // Saturate bad matches: an occluder or a highlight must not outvote the rest.
                for (int l=0;l<planes;++l)
                    total[l]+=sources[s].weight*std::exp(-(1-ncc[l])*(1-ncc[l])/.125f);
            }
            if (!(weight>.15f)) return;
            const auto peak=int(std::max_element(total.begin(),total.end())-total.begin());
            if (peak==0 || peak==planes-1) return;
            const float a=total[peak-1],b=total[peak],c=total[peak+1],bend=a-2*b+c;
            const float shift=bend<0?std::clamp(.5f*(a-c)/bend,-.5f,.5f):0;
            float mean=0;
            for (float t:total) mean+=t/planes;
            const float quality=b/weight,sharp=(b-mean)/weight;
            offset[j]=float(range*vertices[j].scale*(peak+shift-planes/2)/(planes/2));
            trust[j]=std::clamp((quality-.25f)/.45f,0.f,1.f)*std::clamp((sharp-.001f)/.03f,0.f,1.f)*
                     std::clamp((contrast-6.f)/8.f,0.f,1.f)*std::min(1.f,weight/.8f);
        });
        progress(.3+.7*fraction);
    };
}
}
