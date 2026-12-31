#pragma once
// A textured box on a textured floor, seen by a moving camera.
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <cstdio>
#include <cstdlib>
using V=cv::Vec3d;
using M=cv::Matx33d;

constexpr int width=480,height=640;
constexpr double focal=.75;
inline void check(bool ok,const char* what) {
    if (!ok) { std::fprintf(stderr,"%s\n",what);std::exit(1); }
}
inline cv::Mat texture(cv::RNG& rng) {
    cv::Mat out(400,400,CV_32F,cv::Scalar(120));
    for (int cells:{8,25,80}) {
        cv::Mat noise(cells,cells,CV_32F),large;
        rng.fill(noise,cv::RNG::UNIFORM,-45,45);
        cv::resize(noise,large,out.size(),0,0,cv::INTER_CUBIC);
        out+=large;
    }
    cv::Mat image;
    out.convertTo(image,CV_8U);
    return image;
}
struct Face { V corner,a,b;cv::Mat image; };
struct Scene {
    std::vector<Face> faces;
    Scene() {
        cv::RNG rng(7);
        auto add=[&](V corner,V a,V b){faces.push_back({corner,a,b,texture(rng)});};
        add({-2,-2,-.25},{4,0,0},{0,4,0});
        // A box; the normal a x b looks outside.
        const double x=.22,y=.15,z=.25;
        add({-x,-y,-z},{2*x,0,0},{0,0,2*z});
        add({x,-y,-z},{0,2*y,0},{0,0,2*z});
        add({x,y,-z},{-2*x,0,0},{0,0,2*z});
        add({-x,y,-z},{0,-2*y,0},{0,0,2*z});
        add({-x,-y,z},{2*x,0,0},{0,2*y,0});
    }
    // turn: rotation of the box on the floor.
    cv::Mat draw(const M& r,const V& c,double light,cv::RNG& rng,const M& turn=M::eye()) const {
        const M k(focal*width,0,(width-1)/2.,0,focal*width,(height-1)/2.,0,0,1);
        cv::Mat out(height,width,CV_8U,cv::Scalar(90));
        for (size_t i=0;i<faces.size();++i) {
            Face f=faces[i];
            if (i) { f.corner=turn*f.corner;f.a=turn*f.a;f.b=turn*f.b; }
            const V n=f.a.cross(f.b);
            if (n.dot(c-f.corner)<=0) continue;
            const V a=f.a/400.,b=f.b/400.,o=f.corner-c;
            const M h=k*r.t()*M(a[0],b[0],o[0],a[1],b[1],o[1],a[2],b[2],o[2]);
            cv::Mat layer,mask;
            cv::warpPerspective(f.image,layer,h,out.size(),cv::INTER_AREA);
            cv::warpPerspective(cv::Mat(f.image.size(),CV_8U,cv::Scalar(255)),mask,h,out.size(),cv::INTER_NEAREST);
            // Above the horizon a ray meets the plane behind the camera.
            const V up=r.t()*n;
            for (int y=0;y<height;++y) for (int x=0;x<width;++x)
                if (up[0]*(x-(width-1)/2.)+up[1]*(y-(height-1)/2.)+up[2]*focal*width>=0) mask.at<uint8_t>(y,x)=0;
            layer.copyTo(out,mask);
        }
        cv::Mat noise(out.size(),CV_16S),sum;
        rng.fill(noise,cv::RNG::NORMAL,0,3);
        out.convertTo(sum,CV_16S,light);
        sum+=noise;
        sum.convertTo(out,CV_8U);
        return out;
    }
};
inline M look(const V& c,const V& at,double roll) {
    const V z=cv::normalize(at-c),x=cv::normalize(z.cross(V(0,0,1))),y=z.cross(x);
    M turn;
    cv::Rodrigues(V(0,0,roll),turn);
    return M(x[0],y[0],z[0],x[1],y[1],z[1],x[2],y[2],z[2])*turn;
}
