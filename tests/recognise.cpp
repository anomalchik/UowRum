#include <uowrum/tracker.hpp>
#include "scene.hpp"

// The phone looks away and comes back to the object from a side that was never seen.
int main() {
    const Scene scene;
    cv::RNG rng(5);
    ur::Tracker tracker;
    V anchor;
    int found=-1,right=0,wrong=0;
    for (int i=0;i<330;++i) {
        const bool back=i>=200;
        const double around=.5+(back?.1:.5*i/200),up=back?.95:.42+.05*std::sin(i*.05);
        const V c(std::cos(up)*std::cos(around),std::cos(up)*std::sin(around),std::sin(up)+.002*(i%7));
        const M r=look(c,{.01*std::sin(i*.1),0,0},0);
        const M sensor=r*M(1,0,0,0,-1,0,0,0,-1);
        std::array<double,9> rotation;
        std::copy(sensor.val,sensor.val+9,rotation.begin());
        cv::Mat image=scene.draw(r,c,1,rng);
        if (i>=180 && i<200) image.setTo(40);
        const auto s=tracker.frame(image.data,width,height,focal,rotation,i==0,.5,.5);
        if (i==0) {
            // The spot is on the first surface in the middle of the picture.
            double best=1e9;
            const V d=r*V(0,0,1);
            for (const auto& f:scene.faces) {
                const V n=f.a.cross(f.b);
                const double depth=n.dot(f.corner-c)/n.dot(d);
                const V p=c+d*depth-f.corner;
                const double u=p.dot(f.a)/f.a.dot(f.a),v=p.dot(f.b)/f.b.dot(f.b);
                if (depth>0 && u>=0 && u<=1 && v>=0 && v<=1) best=std::min(best,depth);
            }
            anchor=c+d*best;
        }
        if (i==199) check(!s.tracking,"A covered lens is not noticed");
        if (!back || !s.tracking) continue;
        if (found<0) found=i-200;
        const M er(s.rotation.data());
        auto place=[&](const M& rot,const V& p) { const V y=rot.t()*p;return cv::Point2d(focal*width*y[0]/y[2],focal*width*y[1]/y[2]); };
        (cv::norm(place(er,-V(s.camera.data()))-place(r,anchor-c))<20?right:wrong)++;
    }
    std::printf("found after %d frames, right %d, wrong %d\n",found,right,wrong);
    check(found>=0 && found<30,"The object is not recognised from another side");
    check(wrong*20<right,"The object is found in a wrong place");
}
