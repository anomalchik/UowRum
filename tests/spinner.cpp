#include <uowrum/spinner.hpp>
#include "scene.hpp"
#include <chrono>

namespace {
// height: of the camera; way: direction of the table; skip: only every n-th picture is processed.
void spin(const Scene& scene,double height,int way,int skip) {
    cv::RNG rng(5);
    ur::Spinner spinner;
    const V c(std::cos(height),0,std::sin(height));
    // The table is not exactly in the middle of the picture.
    const M r=look(c,V(0,.06,-.05),.02);
    const M sensor=r*M(1,0,0,0,-1,0,0,0,-1);
    std::array<double,9> rotation;
    std::copy(sensor.val,sensor.val+9,rotation.begin());
    double real=0,began=0,worst=0,closed=0,final=0,milliseconds=0,longest=0;
    int lost=0,pictures=0;
    bool started=false,full=false;
    for (int i=0;i<1000;++i) {
        // By hand: it stands, turns unevenly, stops and goes back a little.
        const double t=i/30.;
        double speed=i<20?0:.32+.2*std::sin(1.7*t);
        if (i>300 && i<345) speed=0;
        if (i>500 && i<530) speed=-.2;
        real+=way*speed/30;
        if (i%skip) continue;
        M turn;
        cv::Rodrigues(V(0,0,real),turn);
        cv::Mat image=scene.draw(r,c,1+.1*std::sin(t),rng,turn);
        const bool hand=i>650 && i<665;
        if (hand) image(cv::Rect(0,0,width,::height)).setTo(70);
        const auto start=std::chrono::steady_clock::now();
        const auto s=spinner.frame(image.data,width,::height,focal,rotation);
        const double spent=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
        milliseconds+=spent;
        longest=std::max(longest,spent);
        ++pictures;
        if (i<20) check(!s.started,"Started without motion");
        if (!s.started || hand) continue;
        if (!s.tracking) { ++lost;continue; }
        if (!started) { started=true;began=real-s.angle; }
        const double error=std::remainder(s.angle-(real-began),2*CV_PI)*180/CV_PI;
        if (i%100==0) std::printf("%d: %.1f of %.1f\n",i,s.angle*180/CV_PI,(real-began)*180/CV_PI);
        if (s.full && !full) { full=true;closed=std::abs(real)*180/CV_PI; }
        if (full) final=std::max(final,std::abs(error));
        else worst=std::max(worst,std::abs(error)/std::max(20.,std::abs(real-began)*180/CV_PI));
    }
    std::printf("height %.2f way %d skip %d: error %.1f%%, whole turn seen at %.0f, then %.2f deg, lost %d, %.1f ms, longest %.1f\n",
        height,way,skip,100*worst,closed,final,lost,milliseconds/pictures,longest);
    check(started,"The turn was not noticed");
    check(worst<.12,"Wrong angle");
    check(full && closed>345 && closed<375,"The whole turn was not recognized");
    check(final<4,"Wrong angle after the whole turn");
    check(lost<20,"Lost for long");
}
}

int main() {
    const Scene scene;
    spin(scene,.35,1,1);
    spin(scene,.8,-1,1);
    spin(scene,.5,1,3);
}
