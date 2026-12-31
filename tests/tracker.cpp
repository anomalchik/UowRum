#include <uowrum/tracker.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <chrono>
#include <cstdio>
#include <cstdlib>
using V=cv::Vec3d;
using M=cv::Matx33d;

namespace {
constexpr int width=480,height=640;
constexpr double focal=.75;
void check(bool ok,const char* what) {
    if (!ok) { std::fprintf(stderr,"%s\n",what);std::exit(1); }
}
cv::Mat texture(cv::RNG& rng) {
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
    cv::Mat draw(const M& r,const V& c,double light,cv::RNG& rng) const {
        const M k(focal*width,0,(width-1)/2.,0,focal*width,(height-1)/2.,0,0,1);
        cv::Mat out(height,width,CV_8U,cv::Scalar(90));
        for (const auto& f:faces) {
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
M look(const V& c,const V& at,double roll) {
    const V z=cv::normalize(at-c),x=cv::normalize(z.cross(V(0,0,1))),y=z.cross(x);
    M turn;
    cv::Rodrigues(V(0,0,roll),turn);
    return M(x[0],y[0],z[0],x[1],y[1],z[1],x[2],y[2],z[2])*turn;
}

// skip: a phone does not manage to process every picture.
void walk(const Scene& scene,int skip) {
    cv::RNG rng(3);
    ur::Tracker tracker;
    const int frames=750,blind=430;
    double worstPixels=0,worstAngle=0,milliseconds=0,longest=0,scale=0;
    int lost=0,last=0,seen=0;
    V anchor;
    for (int i=0;i<frames;i+=skip) {
        // A turn and a bit around the box, higher and lower, with the shake of a hand.
        const double t=double(i)/600,around=2*CV_PI*t,up=.45+.3*std::sin(9*t),far=1+.12*std::sin(14*t);
        const V c(far*std::cos(up)*std::cos(around),far*std::cos(up)*std::sin(around),far*std::sin(up));
        const V at(.03*std::sin(31*t),.03*std::cos(23*t),.03*std::sin(17*t));
        const M r=look(c,at,.05*std::sin(12*t));
        // The sensor has its own north, drifts and trembles.
        M drift,noise;
        cv::Rodrigues(V(0,0,1+.06*t),drift);
        cv::Rodrigues(V(rng.gaussian(.001),rng.gaussian(.001),rng.gaussian(.001)),noise);
        const M sensor=drift*r*noise*M(1,0,0,0,-1,0,0,0,-1);
        std::array<double,9> rotation;
        std::copy(sensor.val,sensor.val+9,rotation.begin());
        cv::Mat image=scene.draw(r,c,1+.2*std::sin(11*t),rng);
        const bool dark=i>=blind && i<blind+12;
        if (dark) image.setTo(40); // a finger on the lens
        const auto began=std::chrono::steady_clock::now();
        const auto s=tracker.frame(image.data,width,height,focal,rotation,i==0);
        const double spent=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count();
        milliseconds+=spent;
        longest=std::max(longest,spent);
        check(s.aimed,"The object was forgotten");
        if (i==0) {
            // The chosen spot: the first surface on the axis.
            const V d=r*V(0,0,1);
            double best=1e9;
            for (const auto& f:scene.faces) {
                const V n=f.a.cross(f.b);
                const double depth=n.dot(f.corner-c)/n.dot(d);
                const V p=c+d*depth-f.corner;
                const double u=p.dot(f.a)/f.a.dot(f.a),v=p.dot(f.b)/f.b.dot(f.b);
                if (depth>0 && u>=0 && u<=1 && v>=0 && v<=1) best=std::min(best,depth);
            }
            scale=best;
            anchor=c+d*best;
        }
        if (dark) continue;
        if (!s.tracking) { ++lost;last=i;continue; }
        if (i<75) continue;
        ++seen;
        // The origin of the map is the chosen spot.
        const M er(s.rotation.data());
        const V ec(s.camera.data());
        auto place=[&](const M& rot,const V& p) { const V y=rot.t()*p;return cv::Point2d(focal*width*y[0]/y[2],focal*width*y[1]/y[2]); };
        const double pixels=cv::norm(place(er,-ec)-place(r,anchor-c));
        const V side=er.t()*cv::normalize(ec),real=r.t()*cv::normalize(c-anchor);
        const double angle=std::acos(std::min(1.,side.dot(real)))*180/CV_PI;
        const double worst=worstPixels;
        worstPixels=std::max(worstPixels,pixels);
        // Side of the object in the axes of the map: north of the sensor at the beginning.
        M north;
        cv::Rodrigues(V(0,0,1),north);
        const V where=cv::normalize(ec),truth=north*cv::normalize(c-anchor);
        worstAngle=std::max(worstAngle,std::acos(std::min(1.,where.dot(truth)))*180/CV_PI);
        if (i%75==0 || pixels>std::max(15.,worst)) std::printf("%d: %.1f px, %.2f deg, side %.2f deg, distance %.3f of %.3f, %zu points\n",i,pixels,angle,
            std::acos(std::min(1.,where.dot(truth)))*180/CV_PI,cv::norm(ec),cv::norm(c-anchor)/scale,s.points);
    }
    std::printf("worst %.1f px, %.2f deg, lost %d (until %d), seen %d, %.1f ms per frame, longest %.1f\n",worstPixels,worstAngle,lost,last,seen,milliseconds*skip/frames,longest);
    check(lost<20,"Tracking is lost for long");
    check(worstPixels<12,"The mark slides from the object");
    check(worstAngle<3.5,"Wrong side of the object");
}
}

int main() {
    const Scene scene;
    walk(scene,1);
    walk(scene,3);
}
