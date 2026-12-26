#include <uowrum/io.hpp>
#include <uowrum/sfm.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <fstream>

namespace ur {
namespace {
cv::Mat image(const View& v,cv::Size size) {
    auto pixels=loadImage(v,false);
    cv::Mat result;
    cv::resize(cv::Mat(v.size.height,v.size.width,CV_8UC3,pixels.rgb.data()),result,size,0,0,cv::INTER_AREA);
    cv::GaussianBlur(result,result,{3,3},.7);
    return result;
}
struct Shift { int x{},y{},bias{}; };
// Sample only the border: the object is expected to remain near the centre.
Shift registerFrame(const cv::Mat& ref,const cv::Mat& frame) {
    const int h=ref.rows,w=ref.cols,step=std::max(1,std::min(h,w)/100);
    double best=1e9;
    Shift shift;
    for (int y=-4;y<=4;++y) for (int x=-4;x<=4;++x) {
        std::vector<int> delta;
        for (int j=5;j<h-5;j+=step) for (int i=5;i<w-5;i+=step) {
            if (i>w/8 && i<7*w/8 && j>h/8 && j<7*h/8) continue;
            delta.push_back(int(ref.at<cv::Vec3b>(j,i)[1])-frame.at<cv::Vec3b>(j+y,i+x)[1]);
        }
        auto mid=delta.begin()+delta.size()/2;
        std::nth_element(delta.begin(),mid,delta.end());
        double loss=0;
        for (int d:delta) loss+=std::min(32,std::abs(d-*mid));
        loss=loss/delta.size()+.01*(x*x+y*y);
        if (loss<best) {best=loss;shift={x,y,*mid};}
    }
    if (best>14 || std::abs(shift.bias)>40) throw std::runtime_error("Unstable background or exposure");
    return shift;
}
cv::Mat translate(const cv::Mat& src,int x,int y) {
    cv::Mat dst;
    cv::warpAffine(src,dst,cv::Matx23d(1,0,x,0,1,y),src.size(),cv::INTER_NEAREST);
    return dst;
}
}
Project subtractBackground(Project project,const fs::path& output,const std::optional<fs::path>& empty,Progress progress) {
    if (project.mode!=Mode::turntable || project.views.size()<3 || fs::exists(output))
        throw std::invalid_argument("Expected a turntable series and a new destination");
    const auto raw=project.views.front().size;
    for (auto& v:project.views) if (v.size!=raw) throw std::invalid_argument("Mixed frame dimensions");
    const double scale=std::min(1.,1600./std::max(raw.width,raw.height));
    const cv::Size size(int(raw.width*scale),int(raw.height*scale));
    if (std::min(size.width,size.height)<64) throw std::invalid_argument("Image too small");
    auto base=project.views.front();
    if (empty) base.photo=*empty;
    cv::Mat ref=image(base,size);
    std::vector<cv::Mat> samples;
    const auto n=std::min<size_t>(9,project.views.size());
    if (!empty) for (size_t i=0;i<n;++i) {
        auto f=image(project.views[i*(project.views.size()-1)/(n-1)],size);
        auto [x,y,bias]=registerFrame(ref,f);
        samples.push_back(translate(f+cv::Scalar::all(bias),-x,-y));
        progress(.2*(i+1)/n);
    }
    cv::Mat uncertain(size,CV_8U,cv::Scalar(0));
    if (!empty) for (int j=0;j<size.height;++j) for (int i=0;i<size.width;++i) {
        for (int c=0;c<3;++c) {
            std::array<int,9> values{};
            for (size_t a=0;a<n;++a) values[a]=samples[a].at<cv::Vec3b>(j,i)[c];
            std::sort(values.begin(),values.begin()+n);
            ref.at<cv::Vec3b>(j,i)[c]=values[n/2];
            if (values[3*n/4]-values[n/4]>22) uncertain.at<uint8_t>(j,i)=255;
        }
    }
    samples.clear();
    const auto dest=fs::absolute(output);
    if (!fs::create_directories(dest)) throw std::runtime_error("Destination exists");
    std::ofstream log(dest/"background.csv");
    log.exceptions(std::ios::badbit|std::ios::failbit);
    log<<"frame,dx,dy,bias,foreground,uncertain\n";
    for (size_t i=0;i<project.views.size();++i) {
        auto& v=project.views[i];
        auto f=image(v,size);
        auto [x,y,bias]=registerFrame(ref,f);
        cv::Mat diff,mask;
        cv::absdiff(translate(f+cv::Scalar::all(bias),-x,-y),ref,diff);
        cv::inRange(diff,cv::Scalar::all(0),cv::Scalar::all(22),mask);
        cv::bitwise_not(mask,mask);
        mask|=uncertain;
        mask.rowRange(0,5).setTo(0); mask.rowRange(size.height-5,size.height).setTo(0);
        mask.colRange(0,5).setTo(0); mask.colRange(size.width-5,size.width).setTo(0);
        cv::morphologyEx(mask,mask,cv::MORPH_CLOSE,cv::getStructuringElement(cv::MORPH_ELLIPSE,{7,7}));
        cv::morphologyEx(mask,mask,cv::MORPH_OPEN,cv::getStructuringElement(cv::MORPH_ELLIPSE,{3,3}));
        cv::Mat unknown=uncertain.clone();
        if (!empty) {
            // Preserve enclosed stationary regions (including the rotation axis)
            // but explicitly mark them for review instead of labelling them certain.
            std::vector<std::vector<cv::Point>> contours;
            cv::findContours(mask,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
            auto filled=mask.clone();
            cv::drawContours(filled,contours,-1,cv::Scalar(255),cv::FILLED);
            unknown|=filled-mask;
            mask=filled;
        }
        const int count=cv::countNonZero(mask);
        if (count<size.area()/500 || count>size.area()*.92)
            throw std::runtime_error("Unreliable foreground; supply an empty frame or import masks");
        auto save=[&](const cv::Mat& m,const char* prefix) {
            cv::Mat full;
            cv::resize(translate(m,x,y),full,{int(raw.width),int(raw.height)},0,0,cv::INTER_NEAREST);
            auto file=dest/(prefix+std::to_string(i+1)+".png");
            writePng(file,raw,{full.data,full.total()},1);
            return file;
        };
        v.mask=save(mask,"mask-");
        if (!empty) save(unknown,"uncertain-");
        log<<i+1<<','<<x<<','<<y<<','<<bias<<','<<count<<','<<cv::countNonZero(unknown)<<'\n';
        progress(.2+.8*(i+1)/project.views.size());
    }
    log.close();
    saveProject(project,dest/"project");
    return project;
}
}
