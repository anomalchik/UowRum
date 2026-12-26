#include <uowrum/segment.hpp>
#include <uowrum/io.hpp>
#include <opencv2/imgproc.hpp>
#include <net.h>
#include <gpu.h>
#include <fstream>

namespace ur {
namespace {
constexpr int side=1024;
// EXIF orientation: the network expects an upright photo.
cv::Mat upright(const cv::Mat& src,int orientation) {
    cv::Mat dst=src;
    if (orientation>=5) cv::transpose(src,dst);
    if (orientation==2 || orientation==6) {cv::Mat t;cv::flip(dst,t,1);return t;}
    if (orientation==4 || orientation==8) {cv::Mat t;cv::flip(dst,t,0);return t;}
    if (orientation==3 || orientation==7) {cv::Mat t;cv::flip(dst,t,-1);return t;}
    return dst;
}
cv::Mat restore(const cv::Mat& src,int orientation) {
    cv::Mat dst=src;
    if (orientation==2 || orientation==6) cv::flip(src,dst,1);
    if (orientation==4 || orientation==8) cv::flip(src,dst,0);
    if (orientation==3 || orientation==7) cv::flip(src,dst,-1);
    if (orientation>=5) {cv::Mat t;cv::transpose(dst,t);return t;}
    return dst;
}
}
struct Segmenter::Impl {
    std::vector<uint32_t> storage; // ncnn references weights in place and needs aligned memory
    ncnn::Net net;
};
Segmenter::Segmenter(const fs::path& model):impl(std::make_unique<Impl>()) {
    std::ifstream file(model,std::ios::binary);
    char magic[4]{};
    unsigned char bytes[4]{};
    if (!file.read(magic,4) || std::string_view(magic,4)!="UWN1" || !file.read(reinterpret_cast<char*>(bytes),4))
        throw std::runtime_error("Invalid network file");
    const uint64_t size=fs::file_size(model),graph=bytes[0]|bytes[1]<<8|bytes[2]<<16|uint32_t(bytes[3])<<24;
    if (graph<2 || graph>1000000 || graph+8>=size || size>1000000000) throw std::runtime_error("Invalid network size");
    std::string param(graph,0);
    file.read(param.data(),std::streamsize(graph));
    const auto weights=size-8-graph;
    impl->storage.resize((weights+3)/4);
    if (!file.read(reinterpret_cast<char*>(impl->storage.data()),std::streamsize(weights)) || param.back()!=0)
        throw std::runtime_error("Incomplete network file");
    impl->net.opt.use_vulkan_compute=ncnn::get_gpu_count()>0;
    if (impl->net.load_param_mem(param.c_str()) ||
        impl->net.load_model(reinterpret_cast<const unsigned char*>(impl->storage.data()))==0)
        throw std::runtime_error("Cannot load network");
}
Segmenter::~Segmenter()=default;
std::vector<uint8_t> Segmenter::mask(Size size,std::span<const uint8_t> rgb,int orientation) {
    if (!size.width || !size.height || rgb.size()!=size_t(3)*size.width*size.height)
        throw std::invalid_argument("Invalid photo");
    const cv::Mat raw(int(size.height),int(size.width),CV_8UC3,const_cast<uint8_t*>(rgb.data()));
    const auto photo=upright(raw,orientation);
    // Normalized score of one region, resized to the region.
    auto infer=[&](const cv::Rect& region,bool mirror) {
        cv::Mat small;
        cv::resize(photo(region),small,{side,side},0,0,cv::INTER_AREA);
        if (mirror) {cv::Mat t;cv::flip(small,t,1);small=t;}
        auto input=ncnn::Mat::from_pixels(small.data,ncnn::Mat::PIXEL_RGB,side,side);
        const float mean[3]{127.5f,127.5f,127.5f},scale[3]{1/255.f,1/255.f,1/255.f};
        input.substract_mean_normalize(mean,scale);
        auto run=impl->net.create_extractor();
        ncnn::Mat output;
        if (run.input("in0",input) || run.extract("out0",output) || output.w!=side || output.h!=side)
            throw std::runtime_error("Network inference failed");
        cv::Mat score=cv::Mat(side,side,CV_32F,output.channel(0).data).clone();
        double lo,hi;
        cv::minMaxLoc(score,&lo,&hi);
        if (!std::isfinite(lo) || !std::isfinite(hi)) throw std::runtime_error("Invalid network output");
        if (hi-lo<.2) score.setTo(0);
        else score=(score-lo)/(hi-lo);
        if (mirror) {cv::Mat t;cv::flip(score,t,1);score=t;}
        return score;
    };
    auto score=[&](const cv::Rect& r) {
        cv::Mat s=(infer(r,false)+infer(r,true))*.5;
        return s;
    };
    // Drop specks; keep separate parts comparable to the main one.
    auto clean=[](cv::Mat& s) {
        cv::Mat labels,stats,centres,binary=s>.5;
        const int count=cv::connectedComponentsWithStats(binary,labels,stats,centres);
        int largest=0;
        for (int i=1;i<count;++i) largest=std::max(largest,stats.at<int>(i,cv::CC_STAT_AREA));
        for (int y=0;y<s.rows;++y) for (int x=0;x<s.cols;++x) {
            const int id=labels.at<int>(y,x);
            if (id && stats.at<int>(id,cv::CC_STAT_AREA)*20<largest) s.at<float>(y,x)=0;
        }
        return largest;
    };
    const cv::Rect whole(0,0,photo.cols,photo.rows);
    auto first=score(whole);
    const int area=clean(first);
    cv::Mat full;
    cv::resize(first,full,photo.size(),0,0,cv::INTER_LINEAR);
    if (area) {
        // A closer look recovers details lost when the whole photo is reduced.
        const auto box=cv::boundingRect(first>.5);
        const double sx=double(photo.cols)/side,sy=double(photo.rows)/side;
        const double pad=.3*std::max(box.width*sx,box.height*sy);
        cv::Rect region(cv::Point(int(box.x*sx-pad),int(box.y*sy-pad)),
                        cv::Point(int((box.x+box.width)*sx+pad),int((box.y+box.height)*sy+pad)));
        region&=whole;
        auto second=score(region);
        if (clean(second)) {
            cv::Mat fine,part=full(region);
            cv::resize(second,fine,region.size(),0,0,cv::INTER_LINEAR);
            cv::max(part,fine,part);
        }
    }
    cv::Mat result=restore(full,orientation)>.5;
    return {result.begin<uint8_t>(),result.end<uint8_t>()};
}
Project segmentPhotos(Project project,const fs::path& output,const fs::path& model,Progress progress) {
    if (project.views.empty() || fs::exists(output)) throw std::invalid_argument("Expected photos and a new destination");
    progress(0);
    Segmenter network(model);
    const auto dest=fs::absolute(output);
    if (!fs::create_directories(dest)) throw std::runtime_error("Destination exists");
    size_t found=0;
    for (size_t i=0;i<project.views.size();++i) {
        auto& view=project.views[i];
        const auto image=loadImage(view,false);
        const auto mask=network.mask(view.size,image.rgb,view.metadata.orientation);
        found+=std::ranges::find(mask,uint8_t(255))!=mask.end();
        auto file=dest/("mask-"+std::to_string(i+1)+".png");
        writePng(file,view.size,mask,1);
        view.mask=file;
        progress.count(i+1,project.views.size());
    }
    if (!found) throw std::runtime_error("No object found");
    return project;
}
}
