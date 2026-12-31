#include <uowrum/outline.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace ur {
std::vector<Spot> outlineObject(const uint8_t* rgb,int width,int height,const std::vector<Spot>& path) {
    if (path.empty() || width<32 || height<32) return {};
    const cv::Mat image(height,width,CV_8UC3,const_cast<uint8_t*>(rgb));
    std::vector<cv::Point> line;
    for (const auto& p:path) line.emplace_back(std::clamp(int(p[0]*float(width)),0,width-1),std::clamp(int(p[1]*float(height)),0,height-1));
    // The object never leaves the region.
    cv::Mat region=cv::Mat::zeros(image.size(),CV_8U),core=region.clone(),depth;
    cv::Point seed=line[0];
    // A line that returns to its beginning goes around the object, another one goes along it.
    double length=0;
    for (size_t i=1;i<line.size();++i) length+=cv::norm(line[i]-line[i-1]);
    const bool drawn=line.size()>1,circled=line.size()>2 && std::abs(cv::contourArea(line))>.02*length*length;
    if (drawn && length<4) return {};
    auto stroke=[&](double thick) {
        cv::Mat out=cv::Mat::zeros(image.size(),CV_8U);
        cv::polylines(out,std::vector{line},false,1,std::max(1,int(thick*width)));
        return out;
    };
    if (circled) {
        cv::fillPoly(region,std::vector{line},1);
        // Zero around the picture: otherwise a region at its edge would have no border there.
        cv::Mat framed;
        cv::copyMakeBorder(region,framed,1,1,1,1,cv::BORDER_CONSTANT,0);
        cv::distanceTransform(framed,depth,cv::DIST_L2,3);
        double most;
        cv::minMaxLoc(depth,nullptr,&most,nullptr,&seed);
        if (most<4) return {};
        core=depth(cv::Rect(1,1,width,height))>.6*most;
        seed-=cv::Point(1,1);
    } else if (drawn) {
        region=stroke(.3);
        core=stroke(.0125);
    } else {
        cv::circle(region,seed,int(.4*width),1,-1);
        // The finger is wider than a thin object: only colours like the one in the middle.
        cv::Mat smooth,lab,disc=cv::Mat::zeros(image.size(),CV_8U);
        cv::GaussianBlur(image,smooth,{},1);
        cv::cvtColor(smooth,lab,cv::COLOR_RGB2Lab);
        cv::circle(core,seed,3,1,-1);
        const auto middle=cv::mean(lab,core);
        cv::circle(disc,seed,int(.06*width),1,-1);
        for (int y=0;y<height;++y) for (int x=0;x<width;++x) if (disc.at<uint8_t>(y,x)) {
            const auto p=lab.at<cv::Vec3b>(y,x);
            if (std::hypot((p[0]-middle[0])/2,p[1]-middle[1],p[2]-middle[2])<16) core.at<uint8_t>(y,x)=1;
        }
    }
    // Colours of the background are taken near the object, not from the whole room.
    cv::Rect box=cv::boundingRect(region);
    const int margin=std::max(box.width,box.height)/4;
    box=cv::Rect(box.x-margin,box.y-margin,box.width+2*margin,box.height+2*margin)&cv::Rect(0,0,width,height);
    cv::Mat label(image.size(),CV_8U,cv::Scalar(cv::GC_BGD));
    label.setTo(cv::GC_PR_FGD,region);
    if (!circled) {
        label.setTo(cv::GC_PR_BGD,region);
        cv::Mat near=cv::Mat::zeros(image.size(),CV_8U);
        if (drawn) near=stroke(.1);
        else cv::circle(near,seed,int(.24*width),1,-1);
        label.setTo(cv::GC_PR_FGD,near);
    }
    label.setTo(cv::GC_FGD,core);
    cv::Mat object=region.clone();
    if (cv::countNonZero(label(box)==cv::GC_BGD)>50) {
        cv::Mat part=label(box).clone(),back,front;
        cv::theRNG().state=1;
        cv::grabCut(image(box).clone(),part,{},back,front,4,cv::GC_INIT_WITH_MASK);
        object.setTo(0);
        cv::Mat(part&1).copyTo(object(box));
        const bool thin=drawn && !circled;
        const auto fill=cv::getStructuringElement(cv::MORPH_ELLIPSE,thin?cv::Size(5,5):cv::Size(7,7));
        cv::morphologyEx(object,object,cv::MORPH_CLOSE,fill);
        cv::morphologyEx(object,object,cv::MORPH_OPEN,thin?cv::getStructuringElement(cv::MORPH_ELLIPSE,{3,3}):fill);
        if (!circled) object|=core;
        // Colours alike inside and outside: the finger knows better.
        if (circled && cv::countNonZero(object)<.25*cv::countNonZero(region)) object=region.clone();
    }
    std::vector<std::vector<cv::Point>> borders;
    cv::findContours(object,borders,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_NONE);
    const std::vector<cv::Point>* best=nullptr;
    double most=0;
    for (const auto& b:borders) {
        const double size=cv::contourArea(b)+(cv::pointPolygonTest(b,cv::Point2f(seed),false)>=0?1e9:0);
        if (size>most) { most=size;best=&b; }
    }
    if (!best || cv::contourArea(*best)<100) return {};
    std::vector<Spot> out;
    const size_t step=std::max<size_t>(1,best->size()/120);
    for (size_t i=0;i<best->size();i+=step)
        out.push_back({(float((*best)[i].x)+.5f)/float(width),(float((*best)[i].y)+.5f)/float(height)});
    return out;
}
}
