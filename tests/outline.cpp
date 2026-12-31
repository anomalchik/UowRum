#include <uowrum/outline.hpp>
#include <opencv2/imgproc.hpp>
#include <iostream>
#include <stdexcept>

// Share of common area of the found and of the true object.
static double overlap(const cv::Mat& truth,const std::vector<ur::Spot>& found) {
    std::vector<cv::Point> line;
    for (auto p:found) line.emplace_back(int(p[0]*float(truth.cols)),int(p[1]*float(truth.rows)));
    if (line.size()<3) return 0;
    cv::Mat mask=cv::Mat::zeros(truth.size(),CV_8U);
    cv::fillPoly(mask,std::vector{line},255);
    return double(cv::countNonZero(mask&truth))/cv::countNonZero(mask|truth);
}

int main() {
    const int w=240,h=320;
    cv::RNG rng(5);
    // A checkered vase on a table in front of a striped curtain.
    cv::Mat image(h,w,CV_8UC3),truth=cv::Mat::zeros(h,w,CV_8U);
    cv::ellipse(truth,{120,170},{45,70},0,0,360,255,-1);
    cv::rectangle(truth,{105,80},{135,130},255,-1);
    for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
        cv::Vec3d c=y>220?cv::Vec3d(150,110,80):x/14%2?cv::Vec3d(170,170,160):cv::Vec3d(130,135,120);
        if (truth.at<uint8_t>(y,x)) c=(x/10+y/10)%2?cv::Vec3d(40,60,150):cv::Vec3d(30,30,60);
        for (int k=0;k<3;++k) image.at<cv::Vec3b>(y,x)[k]=cv::saturate_cast<uint8_t>(c[k]+rng.gaussian(8));
    }
    auto find=[&](const std::vector<ur::Spot>& path){return overlap(truth,ur::outlineObject(image.data,w,h,path));};
    const double circled=find({{.35f,.2f},{.65f,.2f},{.78f,.5f},{.65f,.82f},{.35f,.82f},{.22f,.5f}}),touched=find({{.5f,.53f}});
    std::cout<<"overlap: circled "<<circled<<", touched "<<touched<<'\n';
    // A thin leg between a dark floor and a bright wall: a line along it.
    cv::Mat scene(h,w,CV_8UC3),leg=cv::Mat::zeros(h,w,CV_8U);
    cv::line(leg,{70,90},{110,240},255,11);
    for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
        cv::Vec3d c=x<y/2+10?cv::Vec3d(50,45,45):(x/9+y/9)%2?cv::Vec3d(190,190,185):cv::Vec3d(120,140,150);
        if (leg.at<uint8_t>(y,x)) c=cv::Vec3d(170,110,50);
        for (int k=0;k<3;++k) scene.at<cv::Vec3b>(y,x)[k]=cv::saturate_cast<uint8_t>(c[k]+rng.gaussian(8));
    }
    const double stroked=overlap(leg,ur::outlineObject(scene.data,w,h,{{75/240.f,110/320.f},{90/240.f,165/320.f},{105/240.f,222/320.f}}));
    std::cout<<"stroked "<<stroked<<'\n';
    if (stroked<.75) throw std::runtime_error("Outline of a thin object");
    // Nothing differs from the surroundings: the line of the user stays.
    const cv::Mat flat(h,w,CV_8UC3,cv::Scalar(90,90,90));
    const auto same=ur::outlineObject(flat.data,w,h,{{.3f,.3f},{.7f,.3f},{.7f,.7f},{.3f,.7f}});
    cv::Mat square=cv::Mat::zeros(h,w,CV_8U);
    cv::rectangle(square,cv::Rect(72,96,96,128),255,-1);
    const double kept=overlap(square,same);
    std::cout<<"flat "<<kept<<'\n';
    if (circled<.9 || touched<.85 || kept<.9) throw std::runtime_error("Object outline");
    if (!ur::outlineObject(image.data,w,h,{}).empty() || !ur::outlineObject(image.data,w,h,{{.5f,.5f},{.5f,.5f},{.5f,.5f}}).empty())
        throw std::runtime_error("Outline of nothing");
    // The whole picture.
    ur::outlineObject(image.data,w,h,{{0,0},{1,0},{1,1},{0,1}});
}
