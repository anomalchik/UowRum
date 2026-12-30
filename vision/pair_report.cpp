#include <uowrum/pair_report.hpp>
#include <uowrum/io.hpp>
#include <uowrum/gpu_match.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <stdexcept>

namespace ur {
namespace {
struct Prepared {
    Features features;
    cv::Mat image;
    Orientation orientation;
    cv::Point display(Pixel p) const {
        const auto pixel=orientation.toDisplay(p);
        const auto s=orientation.displaySize();
        return {int(std::lround((pixel.x+0.5)*image.cols/s.width-0.5)),
                int(std::lround((pixel.y+0.5)*image.rows/s.height-0.5))};
    }
};
Prepared prepare(const View& view,bool useMask) {
    auto input=loadImage(view,useMask);
    auto features=sift(view.size,input.rgb,input.mask);
    const auto orientation=view.orientation();
    const auto size=orientation.displaySize();
    const double scale=std::min(1.,800./std::max(size.width,size.height));
    const int w=std::max(1,int(std::lround(view.size.width*scale)));
    const int h=std::max(1,int(std::lround(view.size.height*scale)));
    cv::Mat rgb(int(view.size.height),int(view.size.width),CV_8UC3,input.rgb.data());
    cv::Mat thumb;
    cv::resize(rgb,thumb,{w,h},0,0,cv::INTER_AREA);
    if (useMask) {
        cv::Mat mask(rgb.rows,rgb.cols,CV_8UC1,input.mask.data()),small;
        cv::resize(mask,small,{w,h},0,0,cv::INTER_NEAREST_EXACT);
        cv::Mat dark;
        thumb.convertTo(dark,-1,0.25);
        dark.copyTo(thumb,small<128);
    }
    Orientation reduced{{uint32_t(w),uint32_t(h)},orientation.tag};
    auto display=reduced.displaySize();
    cv::Mat image(int(display.height),int(display.width),CV_8UC3);
    for (int y=0;y<h;++y) for (int x=0;x<w;++x) {
        const auto p=reduced.toDisplay({double(x),double(y)});
        image.at<cv::Vec3b>(int(p.y),int(p.x))=thumb.at<cv::Vec3b>(y,x);
    }
    return {std::move(features),std::move(image),orientation};
}
void draw(const Prepared& left,const Prepared& right,const Verification& geometry,
          const fs::path& file) {
    constexpr int gap=12;
    const int split=left.image.cols+gap;
    const int height=std::max(left.image.rows,right.image.rows);
    cv::Mat canvas(height,split+right.image.cols,CV_8UC3,cv::Scalar(15,20,28));
    left.image.copyTo(canvas(cv::Rect(0,0,left.image.cols,left.image.rows)));
    right.image.copyTo(canvas(cv::Rect(split,0,right.image.cols,right.image.rows)));
    auto points=canvas.clone();
    const bool useH=geometry.planarOrRotation;
    const auto count=useH ? geometry.homographyCount : geometry.fundamentalCount;
    const size_t stride=std::max<size_t>(1,(count+39)/40);
    size_t n=0;
    for (const auto& m : geometry.matches) {
        if (!(useH ? m.homography : m.fundamental) || n++%stride) continue;
        auto p=left.display(left.features.points[m.first]);
        auto q=right.display(right.features.points[m.second])+cv::Point(split,0);
        const cv::Scalar color=useH ? cv::Scalar(255,186,40) : cv::Scalar(50,248,190);
        cv::line(canvas,p,q,color,1,cv::LINE_AA);
        for (auto loc : {p,q}) {
            cv::circle(points,loc,4,cv::Scalar(10,20,25),-1,cv::LINE_AA);
            cv::circle(points,loc,3,color,-1,cv::LINE_AA);
        }
    }
    cv::addWeighted(canvas,0.55,points,0.45,0,canvas);
    cv::Mat rgba;
    cv::cvtColor(canvas,rgba,cv::COLOR_RGB2RGBA);
    std::vector<uint32_t> pixels(rgba.total());
    std::memcpy(pixels.data(),rgba.data,pixels.size()*sizeof(uint32_t));
    writePreview(file,{uint32_t(canvas.cols),uint32_t(height)},pixels);
}
}

PairReport analyzePair(const Project& project,size_t first,size_t second,bool useMasks,
                       const fs::path& output) {
    if (first==second || first>=project.views.size() || second>=project.views.size())
        throw std::invalid_argument("Expected two distinct frame numbers within the project");
    if (fs::exists(output)) throw std::runtime_error("Choose a new result directory");
    const auto left=prepare(project.views[first],useMasks);
    const auto right=prepare(project.views[second],useMasks);
    const auto& a=left.features;
    const auto& b=right.features;
    auto nn=nearestGpu(a.descriptors,b.descriptors);
    auto geometry=verify(a,b,mutualMatches(nn));
    if (!fs::create_directories(output)) throw std::runtime_error("Output directory exists");
    std::ofstream csv(output/"matches.csv",std::ios::binary);
    csv.exceptions(std::ios::failbit|std::ios::badbit);
    csv<<"frame1,frame2,id1,id2,x1,y1,x2,y2,f_inlier,h_inlier\n"<<std::setprecision(12);
    for (const auto& m : geometry.matches) {
        const auto p=a.points[m.first],q=b.points[m.second];
        csv<<first+1<<','<<second+1<<','<<m.first<<','<<m.second<<','
           <<p.x<<','<<p.y<<','<<q.x<<','<<q.y<<','<<m.fundamental<<','<<m.homography<<'\n';
    }
    csv.close();
    draw(left,right,geometry,output/"matches.png");
    return {a.points.size(),b.points.size(),std::move(geometry)};
}

SeriesReport analyzeSeries(const Project& project,PairOptions options,bool useMasks,
                           const fs::path& output,MatchProfile profile,Progress progress,const SearchOptions& search) {
    const auto count=project.views.size();
    if (count<2 || count>500) throw std::invalid_argument("Expected 2 to 500 frames");
    if (options.closedLoop && !options.window)
        throw std::invalid_argument("Full enumeration already includes the seam");
    if (fs::exists(output)) throw std::runtime_error("Choose a new result directory");
    std::vector<Features> views;
    views.reserve(count);
    for (const auto& view : project.views) {
        auto input=loadImage(view,useMasks);
        views.push_back(sift(view.size,input.rgb,input.mask,profile,search));
        progress(.4*views.size()/count);
    }
    if (!fs::create_directories(output)) throw std::runtime_error("Output directory exists");
    std::ofstream summary(output/"pairs.csv",std::ios::binary);
    std::ofstream observations(output/"observations.csv",std::ios::binary);
    summary.exceptions(std::ios::badbit|std::ios::failbit);
    observations.exceptions(std::ios::badbit|std::ios::failbit);
    summary<<"frame1,frame2,features1,features2,mutual,f_inliers,h_inliers,status\n";
    observations<<"frame1,frame2,id1,id2,x1,y1,x2,y2,f_inlier,h_inlier\n"<<std::setprecision(12);
    SeriesReport report;
    const auto total=progress.notify?visitPairs(count,options,[](CandidatePair){return true;}):0;
    const auto matching=progress.range(.4,1);
    size_t processed=0;
    withMatcher([&](const MatchFunction& match){
        report.pairs=visitPairs(count,options,[&](CandidatePair pair){
            const auto i=pair.first,j=pair.second;
            const auto& a=views[i];
            const auto& b=views[j];
            const double ratio=search.ratio>0 ? search.ratio : profile==MatchProfile::thorough ? 0.84 : 0.78;
            auto g=verify(a,b,mutualMatches(match(a.descriptors,b.descriptors),ratio));
            if (profile==MatchProfile::thorough && search.guided) g=guide(a,b,std::move(g));
            if (g.planarOrRotation) ++report.planar;
            else if (g.supported) ++report.epipolar;
            else ++report.insufficient;
            summary<<i+1<<','<<j+1<<','<<a.points.size()<<','<<b.points.size()<<','
                   <<g.matches.size()<<','<<g.fundamentalCount<<','<<g.homographyCount<<','
                   <<(g.planarOrRotation ? "PLANAR_OR_ROTATION" :
                      g.supported ? "EPIPOLAR_SUPPORT" : "INSUFFICIENT_SUPPORT")<<'\n';
            for (const auto& m : g.matches) {
                if (!m.fundamental && !m.homography) continue;
                const auto p=a.points[m.first],q=b.points[m.second];
                observations<<i+1<<','<<j+1<<','<<m.first<<','<<m.second<<','
                            <<p.x<<','<<p.y<<','<<q.x<<','<<q.y<<','
                            <<m.fundamental<<','<<m.homography<<'\n';
            }
            matching.count(++processed,total);
            return true;
        });
    });
    observations.close();
    summary.close();
    return report;
}
}
