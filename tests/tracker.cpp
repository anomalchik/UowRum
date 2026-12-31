#include <uowrum/tracker.hpp>
#include "scene.hpp"
#include <chrono>

namespace {
// skip: a phone does not manage to process every picture.
// real: the user first stands with a trembling hand, sensors are late, the focal length is not
// exact, every photograph interrupts the video.
// x, y: where the object is touched, shares of the picture.
void walk(const Scene& scene,int skip,bool real,double x=.5,double y=.5) {
    cv::RNG rng(3);
    ur::Tracker tracker;
    const int frames=750,blind=430;
    double worstPixels=0,worstAngle=0,milliseconds=0,longest=0,scale=0;
    int lost=0,last=0,seen=0;
    V anchor;
    for (int i=0;i<frames;i+=skip) {
        // A turn and a bit around the box, higher and lower, with the shake of a hand.
        auto pose=[&](double frame) {
            const double rest=real?90:0,t=std::max(0.,frame-rest)/600,s=frame/30,shake=real?1:0;
            const double around=2*CV_PI*t,up=.45+.3*std::sin(9*t),far=1+.12*std::sin(14*t);
            const V c(far*std::cos(up)*std::cos(around)+shake*.006*std::sin(5*s),far*std::cos(up)*std::sin(around)+shake*.008*std::sin(3.7*s+1),
                      far*std::sin(up)+shake*.006*std::sin(4.3*s));
            const V at(.03*std::sin(31*t)+shake*.02*std::sin(6*s),.03*std::cos(23*t)+shake*.02*std::sin(7.1*s),.03*std::sin(17*t)+shake*.02*std::sin(5.3*s));
            return std::pair{look(c,at,.05*std::sin(12*t)),c};
        };
        const double t=double(i)/600;
        const auto [r,c]=pose(i);
        const M late=real?pose(i-.5).first:r; // 17 ms
        // The sensor has its own north, drifts and trembles.
        M drift,noise;
        cv::Rodrigues(V(0,0,1+.06*t),drift);
        cv::Rodrigues(V(rng.gaussian(.001),rng.gaussian(.001),rng.gaussian(.001)),noise);
        const M sensor=drift*late*noise*M(1,0,0,0,-1,0,0,0,-1);
        std::array<double,9> rotation;
        std::copy(sensor.val,sensor.val+9,rotation.begin());
        if (real && i%60>=45) continue;
        cv::Mat image=scene.draw(r,c,1+.2*std::sin(11*t),rng);
        const bool dark=i>=blind && i<blind+12;
        if (dark) image.setTo(40); // a finger on the lens
        const auto began=std::chrono::steady_clock::now();
        const auto s=tracker.frame(image.data,width,height,real?focal*1.04:focal,rotation,i==0,x,y);
        const double spent=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count();
        milliseconds+=spent;
        longest=std::max(longest,spent);
        check(s.aimed,"The object was forgotten");
        if (i==0) {
            // The chosen spot: the first surface on the ray of the finger.
            const V d=r*cv::normalize(V((x-.5)/focal,(y-.5)*height/width/focal,1));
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
        if (i%75==0 || pixels>std::max(15.,worst*1.3)) std::printf("%d: %.1f px, %.2f deg, side %.2f deg, distance %.3f of %.3f, %zu points\n",i,pixels,angle,
            std::acos(std::min(1.,where.dot(truth)))*180/CV_PI,cv::norm(ec),cv::norm(c-anchor)/scale,s.points);
    }
    std::printf("worst %.1f px, %.2f deg, lost %d (until %d), seen %d, %.1f ms per frame, longest %.1f\n",worstPixels,worstAngle,lost,last,seen,milliseconds*skip/frames,longest);
    check(lost<20,"Tracking is lost for long");
    check(worstPixels<12,"The mark slides from the object");
    check(worstAngle<(real?8:3.5),"Wrong side of the object");
}
}

int main() {
    const Scene scene;
    walk(scene,1,false);
    walk(scene,3,false);
    walk(scene,1,true);
    walk(scene,2,true);
    walk(scene,1,false,.6,.43);
}
