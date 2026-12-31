// Maps of a ribbed panel lie apart by smooth errors: they must meet and keep the ribs.
#include "../vision/agree.hpp"
#include <cmath>
#include <iostream>
using namespace ur;
using namespace ur::sfm;

double panel(double x,double y) { return 4+.1*x+.02*y+.006*std::sin(60*x); }

// A plate and thin bars in front of a blurred meadow; their depth has spread four pixels too far.
bool borders() {
    cv::Mat rgb(240,320,CV_8UC3);
    std::vector<float> depth(240*320);
    auto solid=[](int x,int y){return (x>=60 && x<160 && y>=60 && y<180) || (x>=200 && x<290 && x%12<4 && y>=60 && y<180);};
    for (int y=0;y<240;++y) for (int x=0;x<320;++x) {
        const int noise=(x*7+y*13)%9-4;
        rgb.at<cv::Vec3b>(y,x)=solid(x,y)?cv::Vec3b(uint8_t(70+noise),uint8_t(75+noise),uint8_t(95+noise)):
                                          cv::Vec3b(uint8_t(120+x/20),uint8_t(160+y/20),uint8_t(60+noise));
        bool spread=false;
        for (int k=-4;k<=4 && !spread;++k) spread=solid(x+k,y) || solid(x,y+k);
        if (spread && !(x>=196 && !solid(x,y))) depth[y*320+x]=4;
    }
    const auto before=depth;
    separate(depth,rgb);
    size_t halo=0,cleared=0,body=0,kept=0;
    for (int y=0;y<240;++y) for (int x=0;x<320;++x) if (before[y*320+x]>0) {
        if (solid(x,y)) { ++body;kept+=depth[y*320+x]>0; } else { ++halo;cleared+=!(depth[y*320+x]>0); }
    }
    std::cout<<"halo "<<cleared<<" / "<<halo<<", subject "<<kept<<" / "<<body<<'\n';
    return halo>500 && cleared*10>=halo*9 && kept*100>=body*99;
}

int main() {
    if (!borders()) { std::cerr<<"Border pixels misjudged\n"; return 1; }
    std::vector<Camera> cams(4);
    std::vector<std::vector<size_t>> neighbours;
    std::vector<std::vector<float>> maps,truth;
    for (size_t i=0;i<cams.size();++i) {
        auto& c=cams[i];
        c.k.size={640,480};
        c.k.fx=c.k.fy=900;c.k.cx=319.5;c.k.cy=239.5;
        c.t={.4*(double(i)-1.5),0,0};
        c.active=true;
        std::vector<float> exact(640*480),z;
        for (size_t u=0;u<exact.size();++u) {
            const double a=(double(u%640)-c.k.cx)/c.k.fx,b=(double(u/640)-c.k.cy)/c.k.fy;
            double d=4;
            for (int k=0;k<40;++k) d=panel(a*d-c.t[0],b*d-c.t[1]);
            exact[u]=float(d);
        }
        z=exact;
        for (size_t u=0;u<z.size();++u) z[u]*=float(1+.002*std::sin(u%640/90.+2*i)*std::cos(u/640/70.+i));
        z[5]=0;
        truth.push_back(exact);maps.push_back(z);
        neighbours.push_back(i?std::vector<size_t>{i-1}:std::vector<size_t>{});
    }
    // Disagreement around the common mean, and what is left of the ribs along a row.
    auto measure=[&] {
        double apart=0,ribs=0,wanted=0;
        size_t count=0;
        for (size_t i=0;i<cams.size();++i) for (size_t y=100;y<380;y+=4) for (size_t x=200;x<440;++x) {
            const size_t u=y*640+x;
            const double e=maps[i][u]/truth[i][u]-1;
            apart+=e*e;++count;
            const double fine=maps[i][u]-.5*(maps[i][u-12]+maps[i][u+12]),real=truth[i][u]-.5*(truth[i][u-12]+truth[i][u+12]);
            ribs+=fine*real;wanted+=real*real;
        }
        return std::pair{std::sqrt(apart/count),ribs/wanted};
    };
    const auto before=measure();
    auto next=maps;
    agree(cams,neighbours,{[&](size_t i){return maps[i];},[&](size_t i,const auto& z){next[i]=z;},[&]{maps=next;}});
    const auto after=measure();
    std::cout<<"error "<<before.first<<" -> "<<after.first<<", ribs "<<after.second<<'\n';
    if (after.first>.65*before.first) { std::cerr<<"Maps stay apart\n"; return 1; }
    if (std::abs(after.second-1)>.05) { std::cerr<<"Relief changed\n"; return 1; }
    if (maps[0][5]!=0) { std::cerr<<"Empty pixel filled\n"; return 1; }
}
