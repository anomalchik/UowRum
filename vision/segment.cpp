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
    const cv::Mat photo(int(size.height),int(size.width),CV_8UC3,const_cast<uint8_t*>(rgb.data()));
    cv::Mat small;
    cv::resize(upright(photo,orientation),small,{side,side},0,0,cv::INTER_AREA);
    if (!small.isContinuous()) small=small.clone();
    auto input=ncnn::Mat::from_pixels(small.data,ncnn::Mat::PIXEL_RGB,side,side);
    const float mean[3]{127.5f,127.5f,127.5f},scale[3]{1/255.f,1/255.f,1/255.f};
    input.substract_mean_normalize(mean,scale);
    auto run=impl->net.create_extractor();
    ncnn::Mat output;
    if (run.input("in0",input) || run.extract("out0",output) || output.w!=side || output.h!=side)
        throw std::runtime_error("Network inference failed");
    cv::Mat score(side,side,CV_32F,output.channel(0).data);
    double lo,hi;
    cv::minMaxLoc(score,&lo,&hi);
    if (!std::isfinite(lo) || !std::isfinite(hi)) throw std::runtime_error("Invalid network output");
    cv::Mat binary=score>(lo+hi)/2;
    // Drop specks; keep separate parts comparable to the main one.
    cv::Mat labels,stats,centres;
    const int count=cv::connectedComponentsWithStats(binary,labels,stats,centres);
    int largest=0;
    for (int i=1;i<count;++i) largest=std::max(largest,stats.at<int>(i,cv::CC_STAT_AREA));
    cv::Mat confidence=(score-lo)/std::max(1e-6,hi-lo);
    for (int y=0;y<side;++y) for (int x=0;x<side;++x) {
        const int id=labels.at<int>(y,x);
        if (id && stats.at<int>(id,cv::CC_STAT_AREA)*20<largest) confidence.at<float>(y,x)=0;
    }
    auto raw=restore(confidence,orientation);
    cv::Mat full;
    cv::resize(raw,full,photo.size(),0,0,cv::INTER_LINEAR);
    cv::Mat result=full>.5;
    if (hi-lo<.2) result.setTo(0);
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
