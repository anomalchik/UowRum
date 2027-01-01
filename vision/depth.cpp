#include <uowrum/depth.hpp>
#include <uowrum/io.hpp>
#include "scene.hpp"
#include "refine.hpp"
#include "agree.hpp"
#include "surface.hpp"
#include "texture.hpp"
#include "workers.hpp"
#include <opencv2/imgproc.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <bit>
#include <charconv>
#include <fstream>
#include <future>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace ur {
namespace {
using namespace sfm;
using Json=nlohmann::json;
struct UnsupportedView : std::runtime_error { using std::runtime_error::runtime_error; };

constexpr uint32_t coarseSide=640,detailSide=1600;
uint32_t mapSide(const Json& meta) {
    const auto side=meta.value("side",meta.value("detail",false)?detailSide:coarseSide);
    if (side<64 || side>8192) throw std::runtime_error("Invalid depth map size");
    return side;
}
Size workingSize(Size raw,uint32_t side=coarseSide) {
    const double scale=std::min(1.,double(side)/std::max(raw.width,raw.height));
    return {uint32_t(std::lround(raw.width*scale)),uint32_t(std::lround(raw.height*scale))};
}
std::vector<Camera> readCameras(const Project& project,const Json& doc,uint32_t side) {
    const auto& entries=doc.at("cameras");
    if (doc.at("schema")!=1 || entries.size()!=project.views.size() || entries.size()>500)
        throw std::runtime_error("Camera report does not match project");
    std::vector<Camera> cameras;
    for (size_t i=0;i<entries.size();++i) {
        const auto& v=project.views[i];
        const auto& e=entries.at(i);
        if (e.at("frame")!=i+1 || e.at("file")!=utf8(v.photo.filename()) ||
            e.at("width")!=v.size.width || e.at("height")!=v.size.height)
            throw std::runtime_error("Project order or image size changed");
        Pinhole k{v.size,e.at("fx"),e.at("fy"),e.at("cx"),e.at("cy")};
        Camera c{k.resized(workingSize(v.size,side))};
        c.active=e.at("registered");
        if (c.active) {
            const auto r=e.at("R").get<std::array<double,9>>();
            const auto t=e.at("t").get<std::array<double,3>>();
            c.r=M(r.data());
            c.t=V(t.data());
            if (!(cv::norm(c.r*c.r.t()-M::eye())<1e-5 && cv::determinant(c.r)>0))
                throw std::runtime_error("Invalid rotation");
        }
        cameras.push_back(c);
    }
    return cameras;
}

struct Support {
    std::vector<double> depths,score;
    std::vector<size_t> shared;
};

// Both files are written in landmark order. Accumulate all camera scores in one pass.
std::vector<Support> readSupport(const fs::path& dir,const std::vector<Camera>& cams,size_t count,std::vector<V>* points=nullptr) {
    // The displayed cloud can be thinned. The full landmark list is authoritative.
    const bool full=fs::exists(dir/"landmarks.csv");
    std::ifstream cloud(dir/(full?"landmarks.csv":"sparse.ply")),tracks(dir/"tracks.csv");
    std::string line;
    auto expect=[&](std::istream& f,const std::string& text) {
        if (!std::getline(f,line) || line!=text) throw std::runtime_error("Invalid sparse model header");
    };
    if (full) expect(cloud,"x,y,z");
    else {
        expect(cloud,"ply");
        expect(cloud,"format ascii 1.0");
        expect(cloud,"element vertex "+std::to_string(count));
        for (auto name : {"x","y","z"}) expect(cloud,std::string("property double ")+name);
        for (auto name : {"red","green","blue"}) expect(cloud,std::string("property uchar ")+name);
        expect(cloud,"end_header");
    }
    expect(tracks,"point,frame,feature,x,y");
    std::vector<Support> support(cams.size());
    for (auto& s : support) {
        s.score.resize(cams.size());
        s.shared.resize(cams.size());
    }
    std::vector<size_t> seen(cams.size(),SIZE_MAX),frames;
    std::vector<V> rays(cams.size());
    auto finish=[&] {
        V point;
        if (frames.size()<2 || !std::getline(cloud,line)) throw std::runtime_error("Incomplete sparse point or track");
        std::ranges::replace(line,',',' ');
        if (!(std::istringstream(line)>>point[0]>>point[1]>>point[2]))
            throw std::runtime_error("Incomplete sparse point or track");
        if (points) points->push_back(point);
        for (auto i : frames) {
            const auto& a=cams[i];
            const auto z=(a.r*point+a.t)[2];
            if (!(z>0 && std::isfinite(z))) throw std::runtime_error("Invalid landmark depth");
            support[i].depths.push_back(z);
            rays[i]=cv::normalize(point-a.center());
        }
        for (auto i : frames) for (auto j : frames) if (i<j) {
            const double angle=std::acos(std::clamp(rays[i].dot(rays[j]),-1.,1.))*180./CV_PI;
            if (angle<2 || angle>35) continue;
            const double weight=std::min(angle/10.,1.)*std::min((35.-angle)/20.,1.);
            ++support[i].shared[j];
            ++support[j].shared[i];
            support[i].score[j]+=weight;
            support[j].score[i]+=weight;
        }
        frames.clear();
    };
    size_t id=0;
    while (std::getline(tracks,line)) {
        std::istringstream row(line);
        size_t point,frame;
        char comma,sep;
        if (!(row>>point>>comma>>frame>>sep) || comma!=',' || sep!=',' || point>=count ||
            point<id || point>id+1 || !frame || frame>cams.size() || !cams[frame-1].active ||
            seen[frame-1]==point) throw std::runtime_error("Invalid track index");
        if (point!=id) { finish(); id=point; }
        seen[frame-1]=point;
        frames.push_back(frame-1);
    }
    if (!tracks.eof() || id+1!=count) throw std::runtime_error("Incomplete tracks");
    finish();
    return support;
}
std::vector<size_t> selectSources(Support& support,float& nearZ,float& farZ,bool detail,size_t limit=3) {
    auto& [depths,score,shared]=support;
    if (depths.size()<16) throw UnsupportedView("Insufficient sparse depth support");
    std::sort(depths.begin(),depths.end());
    nearZ=float(depths[depths.size()/50]*0.9);
    farZ=float(depths[depths.size()-1-depths.size()/50]*1.1);
    std::vector<size_t> selected;
    const auto strong=std::count_if(shared.begin(),shared.end(),[](auto n){return n>=12;});
    const size_t minimum=detail && strong==1 ? 6 : 12;
    for (size_t i=0;i<score.size();++i) if (shared[i]<minimum) score[i]=0;
    while (selected.size()<limit) {
        const auto j=size_t(std::max_element(score.begin(),score.end())-score.begin());
        if (!(score[j]>0)) {
            if (detail && selected.size()>=2) break;
            throw UnsupportedView(detail?"Need two overlapping views with parallax":"Need three overlapping views with parallax");
        }
        selected.push_back(j);
        score[j]=0;
    }
    return selected;
}

M intrinsics(const Pinhole& k) { return M(k.fx,0,k.cx,0,k.fy,k.cy,0,0,1); }
std::array<float,12> warp(const Camera& a,const Camera& b) {
    const auto rot=b.r*a.r.t();
    const auto h=intrinsics(b.k)*rot*intrinsics(a.k).inv();
    const auto t=intrinsics(b.k)*(b.t-rot*a.t);
    std::array<float,12> result;
    for (int i=0;i<3;++i) {
        for (int j=0;j<3;++j) result[4*i+j]=float(h(i,j));
        result[4*i+3]=float(t[i]);
    }
    return result;
}

std::vector<float> prepare(const View& v,Size size,bool masks,cv::Mat* colors=nullptr) {
    auto image=loadImage(v,masks);
    cv::Size raw(int(v.size.width),int(v.size.height)),target(int(size.width),int(size.height));
    cv::Mat rgb,gray,mask;
    cv::resize(cv::Mat(raw,CV_8UC3,image.rgb.data()),rgb,target,0,0,cv::INTER_AREA);
    cv::cvtColor(rgb,gray,cv::COLOR_RGB2GRAY);
    if (colors) *colors=rgb;
    if (masks) cv::resize(cv::Mat(raw,CV_8U,image.mask.data()),mask,target,0,0,cv::INTER_AREA);
    std::vector<float> result(gray.total());
    for (size_t i=0;i<result.size();++i)
        result[i]=masks && mask.data[i]<128 ? -1.f : float(gray.data[i]);
    return result;
}
std::ofstream outputFile(const fs::path& path) {
    std::ofstream f(path,std::ios::binary);
    f.exceptions(std::ios::failbit|std::ios::badbit);
    return f;
}
void pfm(const fs::path& path,Size size,const std::vector<float>& values) {
    auto f=outputFile(path);
    f<<"Pf\n"<<size.width<<' '<<size.height<<"\n-1.0\n";
    for (auto y=size.height;y>0;--y)
        f.write(reinterpret_cast<const char*>(values.data()+(y-1)*size.width),size.width*sizeof(float));
    f.close();
}
V world(const Camera& c,size_t i,double z) {
    const auto w=c.k.size.width;
    const auto q=c.k.unproject({double(i%w),double(i/w)},z);
    return c.r.t()*(V(q.x,q.y,q.z)-c.t);
}
void vertex(std::ostream& f,V p,const uint8_t* rgb) {
    f<<p[0]<<' '<<p[1]<<' '<<p[2]<<' '<<int(rgb[0])<<' '<<int(rgb[1])<<' '<<int(rgb[2])<<'\n';
}
// The same text for many points at once.
void vertices(std::ostream& f,const std::vector<std::pair<V,const uint8_t*>>& points) {
    constexpr size_t block=4096;
    std::vector<std::string> parts((points.size()+block-1)/block);
    surface::parallel(parts.size(),[&](size_t part) {
        auto& text=parts[part];
        text.reserve(block*56);
        char buffer[32];
        const auto add=[&](char* end,char mark){*end=mark;text.append(buffer,end+1);};
        for (size_t i=part*block;i<std::min(points.size(),(part+1)*block);++i) {
            const auto& [p,rgb]=points[i];
            for (int l=0;l<3;++l) add(std::to_chars(buffer,buffer+30,p[l],std::chars_format::general,12).ptr,' ');
            for (int l=0;l<3;++l) add(std::to_chars(buffer,buffer+30,int(rgb[l])).ptr,l<2?' ':'\n');
        }
    },1);
    for (const auto& text:parts) f.write(text.data(),std::streamsize(text.size()));
}
void properties(std::ostream& f) {
    f<<"\nproperty double x\nproperty double y\nproperty double z\n"
       "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"<<std::setprecision(12);
}
std::vector<float> reduce(std::vector<float>& input,Size size,Size low) {
    cv::Mat src(int(size.height),int(size.width),CV_32F,input.data()),small,invalid;
    const cv::Size target(int(low.width),int(low.height));
    cv::resize(src,small,target,0,0,cv::INTER_AREA);
    cv::resize(src<0,invalid,target,0,0,cv::INTER_AREA);
    small.setTo(-1,invalid);
    return {small.ptr<float>(),small.ptr<float>()+small.total()};
}

enum class HullVote { Unknown, Inside, Outside };
struct HullView { Camera camera; std::vector<bool> mask; };
using Hull=std::vector<HullView>;

Hull buildHull(const Project& project,const std::vector<Camera>& cams,bool masks) {
    if (!masks) throw std::invalid_argument("--guide-depth requires --use-masks");
#ifdef __MINGW32__
    cv::setNumThreads(1);
#endif
    Hull hull;
    for (size_t i=0;i<cams.size();++i) {
        if (!cams[i].active) continue;
        const auto& view=project.views[i];
        auto raw=loadMask(view);
        auto cam=cams[i];
        cam.k=cam.k.resized(workingSize(view.size,detailSide));
        const auto [w,h]=cam.k.size;
        cv::Mat mask;
        cv::resize(cv::Mat(int(view.size.height),int(view.size.width),CV_8U,raw.data()),mask,
                   cv::Size(int(w),int(h)),0,0,cv::INTER_AREA);
        cv::dilate(mask,mask,cv::Mat(),cv::Point(-1,-1),2);
        auto& bits=hull.emplace_back(HullView{cam,std::vector<bool>(mask.total())}).mask;
        for (size_t j=0;j<mask.total();++j) bits[j]=mask.data[j]>=128;
    }
    if (hull.size()<3) throw std::runtime_error("Need three registered mask views");
    return hull;
}

HullVote classify(const Hull& hull,V p) {
    size_t seen=0,miss=0;
    for (const auto& [cam,mask] : hull) {
        const V q=cam.r*p+cam.t;
        if (!(q[2]>0)) continue;
        const auto& k=cam.k;
        const double x=k.fx*q[0]/q[2]+k.cx+.5,y=k.fy*q[1]/q[2]+k.cy+.5;
        if (!(x>=0 && y>=0 && x<k.size.width && y<k.size.height)) continue;
        ++seen;
        if (!mask[size_t(y)*k.size.width+size_t(x)]) ++miss;
        if (miss>=2 && seen>=3) return HullVote::Outside;
    }
    return seen<3?HullVote::Unknown:HullVote::Inside;
}

DepthReport compute(const Project& project,const std::vector<Camera>& cams,Support& support,size_t ref,
                    const fs::path& out,bool masks,bool single,bool detail,bool slanted,const Hull& hull,bool patchmatch,
                    bool shadows) {
    static_assert(std::endian::native==std::endian::little && sizeof(float)==4);
    if (fs::exists(out)) throw std::runtime_error("Choose a new depth directory");
#ifdef __MINGW32__
    cv::setNumThreads(1);
#endif
    const auto size=cams[ref].k.size;
    const auto [w,h]=size;
    if (w<8 || h<8) throw std::runtime_error("Image too small for depth estimation");
    const auto& a=cams[ref];
    if (!a.active) throw UnsupportedView("Reference frame is not registered");
    float nearZ,farZ;
    const auto selected=selectSources(support,nearZ,farZ,detail);
    cv::Mat colors;
    auto reference=prepare(project.views[ref],size,masks,&colors);
    std::array<std::vector<float>,3> images;
    std::vector<SweepSource> sources;
    for (size_t i=0;i<selected.size();++i) {
        const auto j=selected[i];
        images[i]=prepare(project.views[j],size,masks);
        auto source=cams[j];
        source.k=source.k.resized(size);
        sources.push_back({warp(a,source),images[i]});
    }
    std::vector<float> prior;
    const auto low=workingSize(project.views[ref].size);
    if (detail && low!=size) {
        auto smallRef=reduce(reference,size,low);
        auto smallCamera=a;
        smallCamera.k=a.k.resized(low);
        std::array<std::vector<float>,3> reduced;
        std::vector<SweepSource> neighbors;
        for (size_t i=0;i<selected.size();++i) {
            auto b=cams[selected[i]];
            b.k=b.k.resized(low);
            reduced[i]=reduce(images[i],size,low);
            neighbors.push_back({warp(smallCamera,b),reduced[i]});
        }
        auto coarse=sweepGpu(low,smallRef,neighbors,nearZ,farZ,{},0,false,0,shadows);
        prior.resize(w*h);
        cv::Mat dst(int(h),int(w),CV_32F,prior.data());
        cv::resize(cv::Mat(int(low.height),int(low.width),CV_32F,coarse.z.data()),dst,
                   dst.size(),0,0,cv::INTER_NEAREST_EXACT);
        auto smooth=[&](std::vector<float>& image) {
            cv::Mat gray(int(size.height),int(size.width),CV_32F,image.data());
            cv::Mat invalid=gray<0;
            cv::GaussianBlur(gray,gray,{7,7},1.25);
            gray.setTo(-1,invalid);
        };
        smooth(reference);
        for (size_t i=0;i<selected.size();++i) smooth(images[i]);
    }
    auto map=sweepGpu(size,reference,sources,nearZ,farZ,prior,slanted?float(a.k.fx):0.f,!hull.empty(),
                      patchmatch?float(a.k.fx):0.f,shadows);
    size_t ambiguous=0,guided=0;
    for (size_t i=0;i<map.ambiguous.size();++i) {
        const auto [z1,s1,z2,s2]=map.ambiguous[i];
        if (!(z1>0)) continue;
        ++ambiguous;
        const auto one=classify(hull,world(a,i,z1)),two=classify(hull,world(a,i,z2));
        if (one==HullVote::Inside && two==HullVote::Outside) {
            map.z[i]=z1;
            map.confidence[i]=s1;
        } else if (s2>0 && two==HullVote::Inside && one==HullVote::Outside) {
            map.z[i]=z2;
            map.confidence[i]=s2;
        }
    }
    const auto original=map.z;
    size_t valid=0;
    for (size_t i=0;i<original.size();++i) if (original[i]>0) {
        int support=0;
        // Shader leaves a two-pixel invalid border.
        for (int y=-1;y<=1;++y) for (int x=-1;x<=1;++x)
            support+=std::abs(original[i+y*int(w)+x]-original[i])<0.02f*original[i];
        if (support<5) map.z[i]=map.confidence[i]=0;
        else {
            ++valid;
            if (!map.ambiguous.empty() && map.ambiguous[i][0]>0) ++guided;
        }
    }
    if (!valid) throw UnsupportedView("No reliable depths");
    if (!fs::create_directories(out)) throw std::runtime_error("Depth directory exists");
    pfm(out/"depth.pfm",size,map.z);
    pfm(out/"confidence.pfm",size,map.confidence);
    std::ofstream cloud;
    if (single) {
        cloud=outputFile(out/"view.ply");
        cloud<<"ply\nformat ascii 1.0\nelement vertex "<<valid;
        properties(cloud);
    }
    std::vector<uint32_t> preview(map.z.size());
    for (size_t i=0;i<map.z.size();++i) if (map.z[i]>0) {
        if (single) vertex(cloud,world(a,i,map.z[i]),colors.data+3*i);
        const auto level=uint32_t(std::clamp(255.f*(farZ-map.z[i])/(farZ-nearZ),0.f,255.f));
        preview[i]=0xff000000u+0x010101u*level;
    }
    if (single) cloud.close();
    writePreview(out/"depth.png",size,preview);
    auto report=outputFile(out/"depth.json");
    auto frames=selected;
    for (auto& frame : frames) ++frame;
    report<<Json{{"schema",1},{"reference",ref+1},{"sources",frames},{"detail",detail},{"slanted",slanted},
        {"guide_depth",!hull.empty()},{"ambiguous_pairs",ambiguous},{"guided_valid",guided},{"patchmatch",patchmatch},
        {"shadows",shadows},
        {"refinement_planes",prior.empty()?0:25},{"fallback_planes",prior.empty()?0:191},
        {"width",w},{"height",h},{"fx",a.k.fx},{"fy",a.k.fy},{"cx",a.k.cx},{"cy",a.k.cy},
        {"R",std::vector<double>(a.r.val,a.r.val+9)},{"t",std::vector<double>(a.t.val,a.t.val+3)},
        {"near",nearZ},{"far",farZ},{"planes",96},{"valid",valid},{"use_masks",masks}}.dump(2)<<'\n';
    report.close();
    return {size,selected,valid};
}

std::vector<float> readDepth(const fs::path& path,Size size) {
    std::ifstream f(path,std::ios::binary);
    f.exceptions(std::ios::failbit|std::ios::badbit);
    std::string tag;
    uint32_t w,h;
    float scale;
    f>>tag>>w>>h>>scale;
    if (tag!="Pf" || size!=Size{w,h} || scale!=-1 || f.get()!='\n')
        throw std::runtime_error("Invalid depth header");
    std::vector<float> z(w*h);
    for (auto y=h;y>0;--y) f.read(reinterpret_cast<char*>(z.data()+(y-1)*w),w*sizeof(float));
    return z;
}

// Require agreement in both depth and round-trip pixel coordinates.
std::optional<size_t> confirm(const Camera& a,const Camera& b,V p,Pixel pixel,
                              const std::vector<float>& depths) {
    const V q=b.r*p+b.t;
    if (q[2]<=0) return {};
    const auto uv=b.k.project({q[0],q[1],q[2]});
    const auto [w,h]=b.k.size;
    if (!(uv.x>=-0.5 && uv.y>=-0.5 && uv.x<w-0.5 && uv.y<h-0.5)) return {};
    const auto i=size_t(uv.y+0.5)*w+size_t(uv.x+0.5);
    const double z=depths[i];
    if (!(z>0 && std::abs(z-q[2])<=0.01*q[2])) return {};
    if (a.error(world(b,i,z),pixel)>1.5) return {};
    return i;
}
}

size_t refineGaps(const Project& original,const fs::path& alignment,const fs::path& depth,
                  const fs::path& out,bool masks,std::optional<DepthRegion> region) {
    const auto project=withLenses(original,alignment);
    if (fs::exists(out)) throw std::runtime_error("Choose a new refinement directory");
    std::ifstream file(depth/"depth.json"),poses(alignment/"cameras.json");
    const auto meta=Json::parse(file);
    auto cams=readCameras(project,Json::parse(poses),mapSide(meta));
    const auto& sources=meta.at("sources");
    if (meta.at("schema")!=1 || !sources.is_array() || sources.size()<2 ||
        meta.at("use_masks")!=masks) throw std::runtime_error("Invalid depth report or mask option");
    const auto index=[&](const Json& j) {
        if (!j.is_number_unsigned() || j==0 || j>cams.size() || !cams[j.get<size_t>()-1].active)
            throw std::runtime_error("Invalid depth frame");
        return j.get<size_t>()-1;
    };
    const size_t ref=index(meta.at("reference"));
    const std::array<size_t,3> frames{ref,index(sources[0]),index(sources[1])};
    if (ref==frames[1] || ref==frames[2] || frames[1]==frames[2])
        throw std::runtime_error("Duplicate depth frame");
    const auto k=cams[ref].k;
    if (meta.at("width")!=k.size.width || meta.at("height")!=k.size.height ||
        meta.at("fx")!=k.fx || meta.at("fy")!=k.fy || meta.at("cx")!=k.cx || meta.at("cy")!=k.cy)
        throw std::runtime_error("Depth intrinsics do not match alignment");
    if (meta.contains("R") || meta.contains("t")) {
        auto r=meta.at("R").get<std::array<double,9>>();
        auto t=meta.at("t").get<std::array<double,3>>();
        if (cv::norm(cams[ref].r-M(r.data()))>1e-10 || cv::norm(cams[ref].t-V(t.data()))>1e-10)
            throw std::runtime_error("Depth pose does not match alignment");
    }
    auto z=readDepth(depth/"depth.pfm",k.size);
    for (float d:z) if (!(d>=0 && std::isfinite(d))) throw std::runtime_error("Invalid depth value");
    const Size raw=project.views[ref].size;
    const auto [w,h]=raw;
    if (uint64_t(w)*h>32000000 || w<13 || h<13) throw std::runtime_error("Unsupported gap image size");
    if (region && (!region->width || !region->height || region->x>=w || region->y>=h ||
                   region->width>w-region->x || region->height>h-region->y ||
                   uint64_t(region->width)*region->height>262144))
        throw std::invalid_argument("Region outside image or larger than 262144 pixels");
    std::array<cv::Mat,3> gray;
    cv::Mat colors;
    for (size_t j=0;j<3;++j) {
        const auto& view=project.views[frames[j]];
        if (view.size!=raw || (masks && !view.mask)) throw std::runtime_error("Incompatible refinement images");
        cams[frames[j]].k=cams[frames[j]].k.resized(raw);
        auto image=loadImage(view,masks);
        cv::Mat rgb(h,w,CV_8UC3,image.rgb.data());
        if (!j) colors=rgb.clone();
        cv::cvtColor(rgb,gray[j],cv::COLOR_RGB2GRAY);
        cv::GaussianBlur(gray[j],gray[j],{5,5},1.1);
        cv::max(gray[j],1,gray[j]);
        if (masks) gray[j].setTo(0,cv::Mat(h,w,CV_8U,image.mask.data())<128);
    }
    // Estimate only the search interval from existing depths. No point
    // is emitted without an unambiguous match in both other photographs.
    using Query=std::array<float,3>;
    std::vector<Query> queries;
    auto add=[&](uint32_t u,uint32_t v,float prior) {
        if (u<6 || v<6 || u>=w-6 || v>=h-6 || !gray[0].data[v*w+u]) return;
        queries.push_back({float(u),float(v),prior});
    };
    if (region) {
        // Preserve discontinuities: use the nearest map pixel as a prior,
        // never average foreground and background at the native scale.
        for (uint32_t v=region->y;v<region->y+region->height;++v)
            for (uint32_t u=region->x;u<region->x+region->width;++u) {
                const auto x=uint32_t((u+.5)*k.size.width/w),y=uint32_t((v+.5)*k.size.height/h);
                const float prior=z[y*k.size.width+x];
                if (prior>0) add(u,v,prior);
            }
    } else {
        cv::Mat map(k.size.height,k.size.width,CV_32F,z.data()),sum,count,valid;
        cv::threshold(map,valid,0,1,cv::THRESH_BINARY);
        cv::boxFilter(map,sum,-1,{33,33},{-1,-1},false,cv::BORDER_CONSTANT);
        cv::boxFilter(valid,count,-1,{33,33},{-1,-1},false,cv::BORDER_CONSTANT);
        for (uint32_t y=0;y<k.size.height;++y) for (uint32_t x=0;x<k.size.width;++x) {
            if (z[y*k.size.width+x]>0 || count.at<float>(y,x)<16) continue;
            add(uint32_t((x+.5)*w/k.size.width),uint32_t((y+.5)*h/k.size.height),
                sum.at<float>(y,x)/count.at<float>(y,x));
        }
    }
    const bool shadows=meta.value("shadows",false);
    auto search=[&](size_t j,const std::vector<Query>& rays) {
        std::array<GapView,3> views;
        const auto& a=cams[frames[j]];
        for (size_t l=0;l<3;++l) {
            const auto b=(j+l)%3;
            views[l]={warp(a,cams[frames[b]]),{gray[b].data,size_t(w)*h}};
        }
        return gapsGpu(raw,float(a.k.fx),views,rays,shadows);
    };
    auto measured=search(0,queries);
    const auto& a=cams[ref];
    const auto pixel=[&](size_t i){return size_t(queries[i][1])*w+size_t(queries[i][0]);};
    std::vector<bool> confirmed(queries.size());
    for (size_t j=1;j<3;++j) {
        const auto& b=cams[frames[j]];
        std::vector<Query> rays;
        std::vector<size_t> ids;
        for (size_t i=0;i<queries.size();++i) if (measured[i]>0 && !confirmed[i]) {
            const V p=b.r*world(a,pixel(i),measured[i])+b.t;
            if (!(p[2]>0)) continue;
            const auto uv=b.k.project({p[0],p[1],p[2]});
            float u=float(std::round(uv.x)),v=float(std::round(uv.y));
            if (!(u>=6 && v>=6 && u<w-6 && v<h-6)) continue;
            ids.push_back(i);
            rays.push_back({u,v,float(p[2])});
        }
        const auto back=search(j,rays);
        for (size_t l=0;l<ids.size();++l) {
            const auto i=ids[l];
            if (back[l]>0 && std::abs(back[l]-rays[l][2])<.005*rays[l][2] &&
                a.error(world(b,size_t(rays[l][1])*w+size_t(rays[l][0]),back[l]),
                        {queries[i][0],queries[i][1]})<=1.5) confirmed[i]=true;
        }
    }
    const auto points=std::count(confirmed.begin(),confirmed.end(),true);
    if (!fs::create_directories(out)) throw std::runtime_error("Refinement directory exists");
    auto cloud=outputFile(out/(region?"region.ply":"additional.ply"));
    cloud<<"ply\nformat ascii 1.0\nelement vertex "<<points;
    properties(cloud);
    for (size_t i=0;i<queries.size();++i) if (confirmed[i])
        vertex(cloud,world(a,pixel(i),measured[i]),colors.data+3*pixel(i));
    cloud.close();
    auto report=outputFile(out/(region?"region.json":"gaps.json"));
    Json info{{"schema",1},{"reference",ref+1},{"sources",{frames[1]+1,frames[2]+1}},
        {"width",w},{"height",h},{"use_masks",masks},{"queries",queries.size()},
        {"matched",std::count_if(measured.begin(),measured.end(),[](float d){return d>0;})},
        {"points",points}};
    info["shadows"]=shadows;
    if (region) info["region"]={region->x,region->y,region->width,region->height};
    report<<info.dump(2)<<'\n';
    report.close();
    return points;
}

DepthReport estimateDepth(const Project& original,const fs::path& alignment,size_t ref,
                          const fs::path& out,bool masks,bool detail,bool slanted,bool guideDepth,bool patchmatch,bool shadows) {
    const auto project=withLenses(original,alignment);
    if (ref>=project.views.size()) throw std::invalid_argument("Invalid reference frame");
    std::ifstream file(alignment/"cameras.json");
    const auto doc=Json::parse(file);
    const auto cams=readCameras(project,doc,detail?detailSide:coarseSide);
    auto support=readSupport(alignment,cams,doc.at("points"));
    const auto hull=guideDepth?buildHull(project,cams,masks):Hull{};
    return compute(project,cams,support[ref],ref,out,masks,true,detail,slanted,hull,patchmatch,shadows);
}

namespace {
struct MapList {
    std::vector<size_t> maps;
    size_t verifiedPoses=0;
};
MapList checkMaps(const fs::path&,const Json&,const std::vector<Camera>&);

using Plane=std::array<float,4>;
std::vector<Plane> resizePlanes(const std::vector<Plane>& input,Size from,Size to) {
    std::vector<Plane> result(size_t(to.width)*to.height);
    const double sx=double(from.width)/to.width,sy=double(from.height)/to.height;
    surface::parallel(to.height,[&](size_t y) {
        for (size_t x=0;x<to.width;++x) {
            const double u=(x+.5)*sx-.5,v=(y+.5)*sy-.5;
            const auto i=std::min<size_t>(from.width-1,size_t(u+.5)),j=std::min<size_t>(from.height-1,size_t(v+.5));
            const auto& p=input[j*from.width+i];
            result[y*to.width+x]={float(p[0]+(u-i)*p[1]+(v-j)*p[2]),float(p[1]*sx),float(p[2]*sy),p[3]};
        }
    });
    return result;
}
// Photographs of a list in its order: the next ones are decoded while the present one is in use.
class Colours {
public:
    Colours(std::vector<size_t> order,std::function<cv::Mat(size_t)> source):list(std::move(order)),load(std::move(source)) {}
    cv::Mat next() {
        while (ahead.size()<std::min<size_t>(4,cores()) && started<list.size())
            ahead.push_back(std::async(std::launch::async,load,list[started++]));
        auto image=ahead.front().get();
        ahead.pop_front();
        return image;
    }
private:
    std::vector<size_t> list;
    std::function<cv::Mat(size_t)> load;
    size_t started=0;
    std::deque<std::future<cv::Mat>> ahead;
};
template<class T> void saveRaw(const fs::path& path,const std::vector<T>& values) {
    auto f=outputFile(path);
    f.write(reinterpret_cast<const char*>(values.data()),std::streamsize(values.size()*sizeof(T)));
    f.close();
}
template<class T> std::vector<T> loadRaw(const fs::path& path,size_t count) {
    std::vector<T> values(count);
    std::ifstream f(path,std::ios::binary);
    f.exceptions(std::ios::failbit|std::ios::badbit);
    f.read(reinterpret_cast<char*>(values.data()),std::streamsize(count*sizeof(T)));
    return values;
}
// Whether a photograph can see a point at all: inside the frame, in front of the surface, not hidden.
bool witness(const Camera& cam,V point,V normal,const std::vector<float>& depth) {
    if (depth.empty()) return false;
    const V p=cam.r*point+cam.t;
    if (!(p[2]>0)) return false;
    const auto [w,h]=cam.k.size;
    const double x=cam.k.fx*p[0]/p[2]+cam.k.cx+.5,y=cam.k.fy*p[1]/p[2]+cam.k.cy+.5;
    if (!(x>=0 && y>=0 && x<w && y<h)) return false;
    if (normal.dot(cv::normalize(cam.center()-point))<.15) return false;
    const float z=depth[size_t(y)*w+size_t(x)];
    return !(z>0 && z<.97*p[2]);
}
std::vector<DepthReport> stereoMaps(const Project& project,const std::vector<Camera>& cams,std::vector<Support>& support,
                                    const std::vector<V>& points,const std::function<fs::path(size_t)>& folder,bool masks,Json& skipped,Progress progress,
                                    const StereoOptions& options) {
    std::vector<DepthReport> reports(cams.size());
    std::vector<size_t> active;
    size_t pixels=0;
    for (size_t i=0;i<cams.size();++i) {
        try {
            if (!cams[i].active) throw UnsupportedView("Reference frame is not registered");
            auto& r=reports[i];
            r.sources=selectSources(support[i],r.nearZ,r.farZ,true,options.sources);
            r.size=cams[i].k.size;
            // A surface close to the camera may have no matches of its own in this frame.
            std::vector<double> visible;
            for (const auto& p:points) {
                const V q=cams[i].r*p+cams[i].t;
                if (!(q[2]>0)) continue;
                const auto [u,v]=cams[i].k.project({q[0],q[1],q[2]});
                if (u>=0 && v>=0 && u<r.size.width && v<r.size.height) visible.push_back(q[2]);
            }
            std::ranges::sort(visible);
            if (visible.size()>=16) {
                r.nearZ=std::min(r.nearZ,float(visible[visible.size()/100]*.8));
                r.farZ=std::max(r.farZ,float(visible[visible.size()-1-visible.size()/100]*1.25));
            }
            pixels=std::max(pixels,size_t(r.size.width)*r.size.height);
            active.push_back(i);
        } catch (const UnsupportedView& e) {
            skipped.push_back({{"frame",i+1},{"reason",e.what()}});
        }
    }
    if (active.size()<2) throw std::runtime_error("Not enough depth maps for fusion");
    // Steps of the search. Most of the work is done on small photographs.
    // By appearance from coarse to fine, then with the depth maps of the neighbours pulling uncertain areas
    // onto a common surface. At full size appearance comes first again: agreement alone flattens fine relief.
    struct Step { int level;bool geometric;int iterations; };
    uint32_t longest=0;
    for (auto i:active) longest=std::max({longest,reports[i].size.width,reports[i].size.height});
    int small=0;
    while ((longest>>small)>1000) ++small;
    std::vector<Step> steps{{small+1,false,3},{small,false,3}};
    if (small) {
        steps.push_back({small,true,1});
        for (int level=small;--level>0;) steps.insert(steps.end(),2,{level,true,1});
        steps.push_back({0,false,2});
    }
    for (int round=0;round<options.rounds;++round) steps.push_back({0,true,2});
    const int levels=small+2;
    auto sizeOf=[&](Size size,int level) { return Size{std::max(16u,size.width>>level),std::max(16u,size.height>>level)}; };
    // Eight bits per pixel at every size: zero marks background.
    std::vector<std::vector<std::vector<uint8_t>>> images(cams.size());
    std::mutex report;
    size_t prepared=0;
    Workers decoders(std::min(4u,cores()),1);
    auto shrink=[](std::vector<float>& gray,Size from,Size to) {
        auto small=from==to?gray:reduce(gray,from,to);
        std::vector<uint8_t> result;
        result.reserve(small.size());
        for (float v:small) result.push_back(v<0?uint8_t(0):uint8_t(std::clamp(v+.5f,1.f,255.f)));
        return result;
    };
    for (size_t i=0;i<cams.size();++i) if (cams[i].active) decoders.add([&,i] {
        const auto size=cams[i].k.size;
        auto gray=prepare(project.views[i],size,masks);
        for (int level=0;level<levels;++level) images[i].push_back(shrink(gray,size,sizeOf(size,level)));
        std::lock_guard lock(report);
        progress(.05*++prepared/cams.size());
    });
    decoders.finish();
    struct Prepared {
        StereoTask task;
        std::vector<std::vector<uint8_t>> gray;
        std::vector<std::vector<float>> depths;
        std::vector<Plane> planes;
    };
    auto inverseOf=[](const std::vector<Plane>& planes) {
        std::vector<float> inverse;
        inverse.reserve(planes.size());
        for (const auto& p:planes) inverse.push_back(p[3]<1.f?p[0]:0.f);
        return inverse;
    };
    for (auto i:active) fs::create_directories(folder(i));
    size_t done=0,work=0;
    for (const auto& s:steps) work+=size_t(s.iterations)<<(2*(levels-1-s.level));
    const auto matching=progress.range(.05,.95);
    withStereo(pixels,8,[&](const StereoFunction& match) {
        for (size_t number=0;number<steps.size();++number) {
            const auto step=steps[number];
            const bool first=!number;
            const size_t waiting=std::clamp<size_t>((size_t(768)<<20)/((pixels>>(2*step.level))*60),1,4);
            // Maps of this step are better than those of the previous one. The last few of them appear only
            // after the preparation and are handed over in memory.
            std::vector<std::promise<void>> written(active.size());
            std::vector<std::shared_future<void>> available;
            for (auto& w:written) available.push_back(w.get_future().share());
            std::vector<size_t> place(cams.size(),SIZE_MAX);
            for (size_t k=0;k<active.size();++k) place[active[k]]=k;
            auto fit=[&](std::vector<float> z,Size own,Size size) {
                if (own==size) return z;
                cv::Mat scaled;
                cv::resize(cv::Mat(int(own.height),int(own.width),CV_32F,z.data()),scaled,
                           cv::Size(int(size.width),int(size.height)),0,0,cv::INTER_NEAREST_EXACT);
                return std::vector<float>(scaled.ptr<float>(),scaled.ptr<float>()+scaled.total());
            };
            auto arrange=[&](size_t i) {
                auto ready=std::make_unique<Prepared>();
                const auto& r=reports[i];
                const Size size=sizeOf(r.size,step.level);
                auto a=cams[i];
                a.k=a.k.resized(size);
                auto& task=ready->task;
                task={size,{float(a.k.fx),float(a.k.fy),float(a.k.cx),float(a.k.cy)},images[i][step.level],{},r.nearZ,r.farZ};
                ready->gray.resize(r.sources.size());ready->depths.resize(r.sources.size());
                for (size_t k=0;k<r.sources.size();++k) {
                    const auto j=r.sources[k];
                    const Size own=sizeOf(cams[j].k.size,step.level);
                    std::span<const uint8_t> gray=images[j][step.level];
                    if (own!=size) {
                        cv::Mat values,scaled;
                        cv::Mat(int(own.height),int(own.width),CV_8U,const_cast<uint8_t*>(gray.data())).convertTo(values,CV_32F);
                        values.setTo(-1,values==0);
                        std::vector<float> input(values.ptr<float>(),values.ptr<float>()+values.total());
                        gray=ready->gray[k]=shrink(input,own,size);
                    }
                    if (step.geometric) {
                        std::vector<float> z(size_t(own.width)*own.height,0.f);
                        if (place[j]!=SIZE_MAX && place[j]+waiting<place[i]) {
                            available[place[j]].wait();
                            z=loadRaw<float>(folder(j)/"now.raw",z.size());
                        } else if (place[j]!=SIZE_MAX && place[j]>place[i]) z=loadRaw<float>(folder(j)/"inverse.raw",z.size());
                        // Otherwise the map is still to come.
                        z=fit(std::move(z),own,size);
                        ready->depths[k]=std::move(z);
                    }
                    auto b=cams[j];
                    b.k=b.k.resized(size);
                    task.views.push_back({warp(a,b),warp(b,a),gray,ready->depths[k]});
                }
                const size_t count=size_t(size.width)*size.height;
                if (first) ready->planes.resize(count);
                else ready->planes=loadRaw<Plane>(folder(i)/"planes.raw",count);
                task.warm=!first;
                task.geometry=step.geometric?.1f:0.f;
                task.iterations=step.iterations;
                return ready;
            };
            // Neighbours read the maps of the previous step: photographs can be prepared and saved
            // while the GPU works on another one.
            struct Fresh { size_t at; Size size; std::vector<float> inverse; };
            std::deque<std::shared_ptr<Fresh>> fresh;
            Workers writer(2,2);
            std::deque<std::future<std::unique_ptr<Prepared>>> ahead;
            size_t next=0;
            for (auto i:active) {
                while (ahead.size()<waiting && next<active.size()) ahead.push_back(std::async(std::launch::async,arrange,active[next++]));
                std::shared_ptr<Prepared> ready=ahead.front().get();
                ahead.pop_front();
                if (step.geometric) for (size_t k=0;k<reports[i].sources.size();++k) for (const auto& f:fresh)
                    if (f->at==reports[i].sources[k]) {
                        ready->depths[k]=fit(f->inverse,f->size,ready->task.size);
                        ready->task.views[k].inverseDepth=ready->depths[k];
                    }
                match(ready->task,ready->planes);
                std::shared_ptr<Fresh> latest;
                if (step.geometric) {
                    fresh.push_back(latest=std::make_shared<Fresh>(i,ready->task.size,inverseOf(ready->planes)));
                    if (fresh.size()>waiting) fresh.pop_front();
                }
                writer.add([&,i,ready,latest] {
                    if (latest) { saveRaw(folder(i)/"now.raw",latest->inverse);written[place[i]].set_value(); }
                    auto planes=std::move(ready->planes);
                    Size size=ready->task.size;
                    if (number+1<steps.size()) {
                        const auto target=sizeOf(reports[i].size,steps[number+1].level);
                        if (target!=size) planes=resizePlanes(planes,size,target);
                    }
                    saveRaw(folder(i)/"planes.raw",planes);
                    if (number+1==steps.size() || steps[number+1].geometric) saveRaw(folder(i)/"next.raw",inverseOf(planes));
                });
                done+=size_t(step.iterations)<<(2*(levels-1-step.level));
                matching.count(done,work*active.size());
            }
            writer.finish();
            for (auto i:active) if (fs::exists(folder(i)/"next.raw")) fs::rename(folder(i)/"next.raw",folder(i)/"inverse.raw");
        }
    });
    Colours photos(active,[&](size_t i) {
        cv::Mat rgb;
        prepare(project.views[i],reports[i].size,false,&rgb);
        return rgb;
    });
    RecentMaps found([&](size_t j) {
        const auto own=cams[j].k.size;
        std::vector<float> depth(size_t(own.width)*own.height,0.f);
        if (const auto file=folder(j)/"inverse.raw";fs::exists(file)) depth=loadRaw<float>(file,depth.size());
        for (auto& z:depth) if (z>0) z=1/z;
        return depth;
    });
    Workers writer(std::min(4u,cores()),1);
    for (auto i:active) {
        auto& r=reports[i];
        const auto dir=folder(i);
        const auto& a=cams[i];
        const auto [w,h]=r.size;
        const auto planes=loadRaw<Plane>(dir/"planes.raw",size_t(w)*h);
        std::vector<RecentMaps::Map> depths;
        for (auto j:r.sources) depths.push_back(found.get(j));
        std::vector<float> z(planes.size()),confidence(planes.size());
        std::vector<std::array<int8_t,3>> normals(planes.size()); // Towards the camera, world axes.
        surface::parallel(planes.size(),[&](size_t u) {
            const auto& p=planes[u];
            if (!(p[0]>0 && p[3]<.8f)) return;
            const V point=world(a,u,1./p[0]);
            V n(p[1]*a.k.fx,p[2]*a.k.fy,0);
            n[2]=p[0]-n[0]*(double(u%w)-a.k.cx)/a.k.fx-n[1]*(double(u/w)-a.k.cy)/a.k.fy;
            n=-(a.r.t()*cv::normalize(n));
            int agree=0,able=0;
            for (size_t j=0;j<r.sources.size();++j) {
                agree+=confirm(a,cams[r.sources[j]],point,{double(u%w),double(u/w)},*depths[j]).has_value();
                able+=witness(cams[r.sources[j]],point,n,*depths[j]);
            }
            // Photographs from the other side of the object cannot confirm anything.
            // A single confirmation is enough only for a good match.
            if (agree<(r.sources.size()>2?2:1) && !(agree==1 && able<=2 && p[3]<.5f)) return;
            z[u]=1/p[0];
            confidence[u]=std::clamp(1-p[3],.01f,1.f);
            for (int l=0;l<3;++l) normals[u][l]=int8_t(std::lround(n[l]*127.));
        });
        const auto rgb=photos.next();
        separate(z,rgb);
        r.valid=size_t(std::ranges::count_if(z,[](float v){return v>0;}));
        if (!r.valid) {
            skipped.push_back({{"frame",i+1},{"reason","No reliable depths"}});
            continue;
        }
        writer.add([&cams,i,r,dir,masks,z=std::move(z),confidence=std::move(confidence),normals=std::move(normals)] {
        const auto& a=cams[i];
        const auto [w,h]=r.size;
        pfm(dir/"depth.pfm",r.size,z);
        pfm(dir/"confidence.pfm",r.size,confidence);
        saveRaw(dir/"normals.raw",normals);
        std::vector<uint32_t> preview(z.size());
        for (size_t u=0;u<z.size();++u) if (z[u]>0)
            preview[u]=0xff000000u+0x010101u*uint32_t(std::clamp(255.f*(r.farZ-z[u])/(r.farZ-r.nearZ),0.f,255.f));
        writePreview(dir/"depth.png",r.size,preview);
        auto frames=r.sources;
        for (auto& frame:frames) ++frame;
        auto report=outputFile(dir/"depth.json");
        report<<Json{{"schema",1},{"reference",i+1},{"sources",frames},{"detail",true},{"slanted",false},{"stereo",true},
            {"guide_depth",false},{"patchmatch",true},{"shadows",false},
            {"width",w},{"height",h},{"fx",a.k.fx},{"fy",a.k.fy},{"cx",a.k.cx},{"cy",a.k.cy},
            {"R",std::vector<double>(a.r.val,a.r.val+9)},{"t",std::vector<double>(a.t.val,a.t.val+3)},
            {"near",r.nearZ},{"far",r.farZ},{"valid",r.valid},{"use_masks",masks}}.dump(2)<<'\n';
        report.close();
        });
    }
    writer.finish();
    found.clear();
    for (auto i:active) for (auto name:{"planes.raw","inverse.raw","now.raw"}) fs::remove(folder(i)/name);
    std::vector<std::vector<size_t>> neighbours(cams.size());
    for (auto i:active) if (reports[i].valid)
        std::ranges::copy_if(reports[i].sources,std::back_inserter(neighbours[i]),[&](size_t j){return reports[j].valid>0;});
    size_t whole=0;
    for (auto i:active) whole+=size_t(reports[i].size.width)*reports[i].size.height*sizeof(float);
    if (whole<=size_t(384)<<20) {
        std::vector<std::vector<float>> present(cams.size()),next(cams.size());
        for (auto i:active) if (reports[i].valid) present[i]=next[i]=readDepth(folder(i)/"depth.pfm",reports[i].size);
        agree(cams,neighbours,{[&](size_t i){return present[i];},[&](size_t i,const std::vector<float>& z){next[i]=z;},[&]{present=next;}},
              6,progress.range(.95,1));
        for (auto i:active) if (reports[i].valid) pfm(folder(i)/"depth.pfm",reports[i].size,present[i]);
        progress(1);
        return reports;
    }
    std::vector<size_t> changed;
    agree(cams,neighbours,{
        [&](size_t i){return readDepth(folder(i)/"depth.pfm",reports[i].size);},
        [&](size_t i,const std::vector<float>& z){pfm(folder(i)/"next.pfm",reports[i].size,z);changed.push_back(i);},
        [&]{for (auto i:changed) fs::rename(folder(i)/"next.pfm",folder(i)/"depth.pfm");changed.clear();}
    },6,progress.range(.95,1));
    progress(1);
    return reports;
}
}
DenseReport reconstructDense(const Project& original,const fs::path& alignment,const fs::path& out,bool masks,
                             bool detail,bool slanted,bool guideDepth,bool patchmatch,bool shadows,DensePass pass,Progress progress,size_t maxPoints,const StereoOptions& options) {
    const auto project=withLenses(original,alignment);
    if (pass!=DensePass::fusion && fs::exists(out)) throw std::runtime_error("Choose a new dense directory");
    std::ifstream f(alignment/"cameras.json");
    const auto doc=Json::parse(f);
    if (options.side && (options.side<320 || options.side>8192 || options.sources<2 || options.sources>8 || options.rounds<1 || options.minViews<2))
        throw std::invalid_argument("Invalid depth options");
    // Fusion follows the size of finished maps.
    auto side=options.side;
    if (pass==DensePass::fusion) {
        std::ifstream input(out/"maps.json");
        side=Json::parse(input).value("side",0u);
    }
    const bool stereo=side>0;
    if (!side) side=detail?detailSide:coarseSide;
    const auto cams=readCameras(project,doc,side);
    if (masks) for (const auto& view : project.views)
        if (!view.mask) throw std::runtime_error("Missing object mask");
    auto folder=[&](size_t i){return out/("frame-"+std::to_string(i+1));};
    std::vector<DepthReport> reports(cams.size());
    std::vector<std::vector<bool>> used(cams.size());
    DenseReport result;
    Json skipped=Json::array();
    const auto mapsProgress=progress.range(0,pass==DensePass::all?.8:1.);
    const auto fusionProgress=progress.range(pass==DensePass::all?.8:0.,1.);
    if (pass==DensePass::fusion) {
        std::ifstream input(out/"maps.json");
        const auto meta=Json::parse(input);
        skipped=meta.at("skipped");
        for (auto i:checkMaps(out,meta,cams).maps) {
            std::ifstream file(folder(i)/"depth.json");
            const auto d=Json::parse(file);
            auto& r=reports[i];
            r.size=cams[i].k.size;
            r.valid=d.at("valid");
            const auto& sources=d.at("sources");
            if (!sources.is_array() || sources.size()>8 || d.at("use_masks")!=masks)
                throw std::runtime_error("Invalid depth sources");
            for (auto& frame:sources) {
                auto id=frame.get<size_t>();
                if (!id || id>cams.size()) throw std::runtime_error("Invalid depth frame");
                r.sources.push_back(id-1);
            }
            ++result.maps;
        }
    } else {
        std::vector<V> points;
        auto support=readSupport(alignment,cams,doc.at("points"),&points);
        const auto hull=guideDepth?buildHull(project,cams,masks):Hull{};
        if (!fs::create_directories(out)) throw std::runtime_error("Dense directory exists");
        if (stereo) {
            reports=stereoMaps(project,cams,support,points,folder,masks,skipped,mapsProgress,options);
            result.maps=size_t(std::ranges::count_if(reports,[](const auto& r){return r.valid>0;}));
        } else for (size_t i=0;i<cams.size();++i) {
            try {
                reports[i]=compute(project,cams,support[i],i,folder(i),masks,false,detail,slanted,hull,patchmatch,shadows);
                ++result.maps;
            } catch (const UnsupportedView& e) {
                skipped.push_back({{"frame",i+1},{"reason",e.what()}});
            }
            mapsProgress.count(i+1,cams.size());
        }
    }
    if (result.maps<2) throw std::runtime_error("Not enough depth maps for fusion");
    if (pass==DensePass::maps) {
        auto meta=outputFile(out/"maps.json");
        Json info{{"maps",result.maps},{"skipped",skipped}};
        if (stereo) info["side"]=side;
        meta<<info.dump();
        meta.close();
        return result;
    }
    for (size_t i=0;i<cams.size();++i) if (reports[i].valid)
        used[i].resize(size_t(reports[i].size.width)*reports[i].size.height);
    auto cloud=outputFile(out/"dense.ply");
    cloud<<"ply\nformat ascii 1.0\nelement vertex ";
    const auto countPosition=cloud.tellp();
    cloud<<std::string(12,' ');
    properties(cloud);
    // Stream one reference and its neighbors. Only usage bits persist.
    RecentMaps maps([&](size_t i) { return readDepth(folder(i)/"depth.pfm",reports[i].size); });
    std::vector<size_t> order;
    for (size_t i=0;i<cams.size();++i) if (reports[i].valid) order.push_back(i);
    Colours photos(order,[&](size_t i) {
        cv::Mat rgb;
        prepare(project.views[i],reports[i].size,false,&rgb);
        return rgb;
    });
    for (size_t i=0;i<cams.size();++i) {
        fusionProgress.count(i,cams.size());
        if (!reports[i].valid) continue;
        const auto& report=reports[i];
        const auto held=maps.get(i);
        const auto& z=*held;
        std::vector<RecentMaps::Map> neighbors(report.sources.size());
        for (size_t j=0;j<report.sources.size();++j) {
            const auto k=report.sources[j];
            if (reports[k].valid) neighbors[j]=maps.get(k);
        }
        const auto rgb=photos.next();
        const auto w=report.size.width;
        std::vector<std::array<int8_t,3>> normals;
        if (stereo && fs::exists(folder(i)/"normals.raw")) normals=loadRaw<std::array<int8_t,3>>(folder(i)/"normals.raw",z.size());
        // Comparing with the neighbours takes all the time and can be done at once for many pixels.
        // Which of them become points depends on the order.
        constexpr size_t block=1<<18;
        struct Match { V point; size_t at=SIZE_MAX; };
        const size_t sources=report.sources.size();
        std::vector<Match> matches(block*sources);
        std::vector<V> own(block);
        std::vector<uint8_t> able(block);
        std::vector<std::pair<V,const uint8_t*>> found;
        for (size_t begin=0;begin<z.size();begin+=block) {
            const size_t end=std::min(z.size(),begin+block);
            surface::parallel(end-begin,[&](size_t at) {
                const size_t u=begin+at;
                if (used[i][u] || !(z[u]>0)) return;
                const V p=own[at]=world(cams[i],u,z[u]);
                for (size_t j=0;j<sources;++j) {
                    auto& match=matches[at*sources+j];
                    match.at=SIZE_MAX;
                    if (!neighbors[j]) continue;
                    const auto k=report.sources[j];
                    if (const auto v=confirm(cams[i],cams[k],p,{double(u%w),double(u/w)},*neighbors[j]))
                        match={world(cams[k],*v,(*neighbors[j])[*v]),*v};
                }
                if (normals.empty()) return;
                const V n(normals[u][0]/127.,normals[u][1]/127.,normals[u][2]/127.);
                able[at]=1;
                for (size_t j=0;j<sources;++j) if (neighbors[j]) able[at]+=witness(cams[report.sources[j]],p,n,*neighbors[j]);
            });
            found.clear();
            for (size_t u=begin;u<end;++u) {
                if (used[i][u] || !(z[u]>0)) continue;
                V sum=own[u-begin];
                size_t count=1;
                for (size_t j=0;j<sources;++j) {
                    const auto& match=matches[(u-begin)*sources+j];
                    if (match.at==SIZE_MAX) continue;
                    auto taken=used[report.sources[j]][match.at];
                    if (taken) continue;
                    taken=true;
                    sum+=match.point;
                    ++count;
                }
                size_t needed=stereo?std::min(options.minViews,std::max<size_t>(2,sources)):2;
                if (count<needed && !normals.empty()) needed=std::min(needed,std::max<size_t>(2,able[u-begin]));
                if (count<needed) continue;
                used[i][u]=true;
                found.emplace_back(sum/double(count),rgb.data+3*u);
            }
            vertices(cloud,found);
            result.points+=found.size();
        }
    }
    cloud.seekp(countPosition);
    cloud<<result.points;
    cloud.close();
    if (!result.points) throw std::runtime_error("No mutually consistent depth pixels");
    if (maxPoints && result.points>maxPoints) {
        const size_t total=result.points;
        std::ifstream in(out/"dense.ply",std::ios::binary);
        auto tmp=outputFile(out/"dense.ply.tmp");
        std::string line;
        while (std::getline(in,line)) {
            if (line.starts_with("element vertex ")) tmp<<"element vertex "<<maxPoints<<'\n';
            else tmp<<line<<'\n';
            if (line=="end_header") break;
        }
        size_t kept=0,nextIdx=0;
        for (size_t i=0;i<total && std::getline(in,line);++i) {
            if (i==nextIdx && kept<maxPoints) {
                tmp<<line<<'\n';
                ++kept;
                nextIdx=size_t(double(kept)*total/maxPoints);
            }
        }
        in.close();tmp.close();
        fs::rename(out/"dense.ply.tmp",out/"dense.ply");
        result.points=kept;
    }
    auto summary=outputFile(out/"dense.json");
    summary<<Json{{"schema",1},{"maps",result.maps},{"points",result.points},
                   {"skipped",skipped},{"use_masks",masks},{"detail",detail},{"slanted",slanted},{"shadows",shadows},
                  {"guide_depth",guideDepth},{"patchmatch",patchmatch},{"stereo",stereo},{"side",side}}.dump(2)<<'\n';
    summary.close();
    fusionProgress(1);
    return result;
}

namespace {
size_t cloudHeader(std::istream& input,const fs::path& dense) {
    std::string line;
    auto expect=[&](const std::string& text) {
        if (!std::getline(input,line) || line!=text) throw std::runtime_error("Expected UowRum dense PLY");
    };
    expect("ply");
    expect("format ascii 1.0");
    size_t count=0;
    std::string element,vertexType,extra;
    std::getline(input,line);
    std::istringstream countLine(line);
    if (!(countLine>>element>>vertexType>>count) || countLine>>extra ||
        element!="element" || vertexType!="vertex" || count==0 ||
        count>fs::file_size(dense/"dense.ply")/12)
        throw std::runtime_error("Invalid dense vertex count");
    for (auto name : {"x","y","z"}) expect(std::string("property double ")+name);
    for (auto name : {"red","green","blue"}) expect(std::string("property uchar ")+name);
    expect("end_header");
    return count;
}

V readVertex(std::istream& input,std::string& line,V* color=nullptr) {
    V p;
    int red,green,blue;
    std::string extra;
    if (!std::getline(input,line)) throw std::runtime_error("Incomplete dense cloud");
    std::istringstream row(line);
    if (!(row>>p[0]>>p[1]>>p[2]>>red>>green>>blue) || row>>extra ||
        !std::isfinite(cv::norm(p)) || std::min({red,green,blue})<0 || std::max({red,green,blue})>255)
        throw std::runtime_error("Invalid dense vertex");
    if (color) *color=V(red,green,blue);
    return p;
}

struct Votes {
    uint16_t agree=0,conflict=0;
};

void vote(const Camera& cam,const std::vector<float>& depth,V point,Votes& votes) {
    const V p=cam.r*point+cam.t;
    if (!(p[2]>0)) return;
    const auto& k=cam.k;
    const auto [w,h]=k.size;
    const double x=k.fx*p[0]/p[2]+k.cx+.5,y=k.fy*p[1]/p[2]+k.cy+.5;
    if (!(x>=1 && y>=1 && x<w-1 && y<h-1)) return;
    const auto index=size_t(y)*w+size_t(x);
    const double z=depth[index];
    if (!(z>0)) return;
    if (std::abs(z-p[2])<=.01*p[2]) {
        ++votes.agree;
        return;
    }
    // A nearer measured surface can occlude this point. Only a reliably
    // farther surface provides evidence that the ray should have been empty.
    if (z<=1.02*p[2]) return;
    int neighbors=0;
    for (int j=-1;j<=1;++j) for (int i=-1;i<=1;++i)
        neighbors+=std::abs(depth[index+j*int(w)+i]-z)<.01*z;
    if (neighbors>=7) ++votes.conflict;
}
MapList checkMaps(const fs::path& dense,const Json& meta,const std::vector<Camera>& cams) {
    MapList result;
    auto& [maps,verifiedPoses]=result;
    auto folder=[&](size_t i){return dense/("frame-"+std::to_string(i+1));};
    for (size_t i=0;i<cams.size();++i) {
        const auto path=folder(i)/"depth.json";
        if (!fs::exists(path)) continue;
        std::ifstream file(path);
        const auto d=Json::parse(file);
        const auto& k=cams[i].k;
        if (!cams[i].active || d.at("schema")!=1 || d.at("reference")!=i+1 ||
            d.at("width")!=k.size.width || d.at("height")!=k.size.height ||
            d.at("fx")!=k.fx || d.at("fy")!=k.fy || d.at("cx")!=k.cx || d.at("cy")!=k.cy)
            throw std::runtime_error("Depth map does not match cameras");
        if (d.contains("R") || d.contains("t")) {
            const auto r=d.at("R").get<std::array<double,9>>();
            const auto t=d.at("t").get<std::array<double,3>>();
            if (cv::norm(cams[i].r-M(r.data()))>1e-10 || cv::norm(cams[i].t-V(t.data()))>1e-10)
                throw std::runtime_error("Depth map pose does not match alignment");
            ++verifiedPoses;
        }
        maps.push_back(i);
    }
    if (maps.size()<2 || maps.size()!=meta.at("maps"))
        throw std::runtime_error("Incomplete depth maps");
    return result;
}

struct GapPoint {
    V position;
    std::string row;
    Votes votes;
    bool duplicate=false;
};
using Cell=std::array<int64_t,3>;
struct CellHash {
    size_t operator()(const Cell& c) const {
        return size_t(c[0])*73856093u ^ size_t(c[1])*19349663u ^ size_t(c[2])*83492791u;
    }
};
// Index only additions. The original cloud can be streamed once, unchanged.
struct GapIndex {
    double radius;
    std::unordered_map<Cell,std::vector<size_t>,CellHash> cells;
    Cell cell(V p) const {
        Cell c;
        for (int j=0;j<3;++j) {
            double x=std::floor(p[j]/(4*radius));
            if (!(std::abs(x)<9e18)) throw std::runtime_error("Invalid cloud extent");
            c[j]=int64_t(x);
        }
        return c;
    }
    template<class F> void nearby(V p,const std::vector<GapPoint>& points,F visit) const {
        const V delta=V::all(radius);
        const auto lo=cell(p-delta),hi=cell(p+delta);
        for (auto x=lo[0];x<=hi[0];++x) for (auto y=lo[1];y<=hi[1];++y)
            for (auto z=lo[2];z<=hi[2];++z) {
                auto it=cells.find({x,y,z});
                if (it==cells.end()) continue;
                for (auto i:it->second) {
                    const V d=points[i].position-p;
                    if (d.dot(d)<=radius*radius) visit(i);
                }
            }
    }
};
}

TextureReport textureMesh(const Project& original,const fs::path& alignment,const fs::path& dense,
                          const fs::path& mesh,const fs::path& out,size_t resolution,Progress progress,bool reduceGlare) {
    const auto project=withLenses(original,alignment);
    if (resolution<256 || resolution>8192 || !std::has_single_bit(resolution) || fs::exists(out))
        throw std::invalid_argument("Choose a new directory and a power of two from 256 to 8192");
    std::ifstream cameras(alignment/"cameras.json"),summary(dense/"dense.json");
    const auto meta=Json::parse(summary);
    if (meta.at("schema")!=1) throw std::runtime_error("Invalid dense report");
    const auto cams=readCameras(project,Json::parse(cameras),mapSide(meta));
    const auto [maps,verified]=checkMaps(dense,meta,cams);
    if (verified!=maps.size()) throw std::runtime_error("Texture requires depth maps with poses");
    return bake(project,cams,maps,[&](size_t i) {
        auto z=readDepth(dense/("frame-"+std::to_string(i+1))/"depth.pfm",cams[i].k.size);
        for (auto d:z) if (!(d>=0 && std::isfinite(d))) throw std::runtime_error("Invalid depth map");
        return z;
    },meta.value("use_masks",false),mesh,out,uint32_t(resolution),reduceGlare,progress);
}

struct Ball { V center; double radius; };
// The place all photographs are aimed at. Nothing if they look in different directions, as inside a room.
static std::optional<Ball> subjectOf(const std::vector<Camera>& cams,const std::vector<size_t>& maps) {
    M normal=M::zeros();
    V right{};
    auto axis=[](const Camera& c) { return V(c.r(2,0),c.r(2,1),c.r(2,2)); };
    for (auto i:maps) {
        const V a=axis(cams[i]);
        const M across=M::eye()-a*a.t();
        normal+=across;
        right+=across*cams[i].center();
    }
    Ball ball;
    if (maps.size()<3 || !cv::solve(normal,right,ball.center,cv::DECOMP_CHOLESKY)) return {};
    std::vector<double> misses,sizes;
    double turn=1;
    for (auto i:maps) {
        const auto& c=cams[i];
        const V way=ball.center-c.center();
        const double distance=cv::norm(way),depth=way.dot(axis(c));
        if (!(distance>0) || !std::isfinite(distance)) return {};
        misses.push_back(depth>0?cv::norm(way-axis(c)*depth)/distance:1);
        // The longer side: a long subject must not lose its ends.
        sizes.push_back(distance*std::max(c.k.size.width/c.k.fx,c.k.size.height/c.k.fy)/2);
        for (auto j:maps) turn=std::min(turn,axis(c).dot(axis(cams[j])));
    }
    auto median=[](std::vector<double>& v) {
        std::nth_element(v.begin(),v.begin()+v.size()/2,v.end());
        return v[v.size()/2];
    };
    if (median(misses)>.2 || turn>.9) return {};
    // Close-ups of parts must not cut the rest: the more distant photographs tell the size.
    std::nth_element(sizes.begin(),sizes.begin()+sizes.size()*3/4,sizes.end());
    ball.radius=sizes[sizes.size()*3/4];
    return ball;
}

MeshReport reconstructMesh(const Project& original,const fs::path& alignment,const fs::path& dense,
                           const fs::path& out,const MeshOptions& options) {
    const auto project=withLenses(original,alignment);
    if (fs::exists(out) || !options.minFaces) throw std::runtime_error("Invalid mesh directory or minimum");
    if (options.relief && !options.adaptive) throw std::invalid_argument("--relief requires --adaptive");
    if (options.multiscale && !options.adaptive) throw std::invalid_argument("--multiscale requires --adaptive");
    if ((options.tsdf && options.adaptive) || (!options.tsdf && options.tsdfCache))
        throw std::invalid_argument("Use --tsdf without --adaptive; --tsdf-cache requires --tsdf");
    std::ifstream cameras(alignment/"cameras.json"),summary(dense/"dense.json");
    const auto meta=Json::parse(summary);
    if (meta.at("schema")!=1) throw std::runtime_error("Invalid dense report");
    const auto cams=readCameras(project,Json::parse(cameras),mapSide(meta));
    const auto [maps,verified]=checkMaps(dense,meta,cams);
    const auto& source=options.refined?*options.refined:dense;
    std::ifstream input(source/"dense.ply",std::ios::binary);
    const auto count=cloudHeader(input,source);
    if (options.refined) {
        std::ifstream f(source/"refinement.json");
        auto doc=Json::parse(f);
        if (doc.at("schema")!=1 || doc.at("input")!=meta.at("points") || doc.at("points")!=count)
            throw std::runtime_error("Refinement does not match dense report");
    } else if (meta.at("points")!=count) throw std::runtime_error("Dense point count mismatch");
    if (!options.excluded.empty() && (options.excluded.size()!=count || options.tsdf))
        throw std::invalid_argument("Cloud edits require matching vertices and local plane reconstruction");
    if (options.subject && !options.poisson) throw std::invalid_argument("--subject requires --poisson");
    const auto subject=options.subject?subjectOf(cams,maps):std::nullopt;
    auto outside=[&](V p) { return subject && cv::norm(p-subject->center)>subject->radius; };
    size_t removed=std::count(options.excluded.begin(),options.excluded.end(),true);
    if (size_t(removed)>=count) throw std::invalid_argument("Empty edited cloud");
    auto depths=[&](size_t i) {
        auto z=readDepth(dense/("frame-"+std::to_string(i+1))/"depth.pfm",cams[i].k.size);
        for (auto d:z) if (!(d>=0 && std::isfinite(d))) throw std::runtime_error("Invalid depth map");
        return z;
    };
    if (options.poisson && (options.adaptive || options.tsdf)) throw std::invalid_argument("Use --poisson without --adaptive or --tsdf");
    if (options.holes<0 || options.holes>2) throw std::invalid_argument("Invalid hole option");
    if (options.refine<0 || options.refine>2) throw std::invalid_argument("Invalid refinement level");
    double step=options.voxel;
    const auto& progress=options.progress;
    if (step==0) {
        std::vector<double> scales;
        for (auto i:maps) {
            auto z=depths(i);
            auto end=std::remove(z.begin(),z.end(),0.f);
            if (end==z.begin()) continue;
            auto mid=z.begin()+(end-z.begin())/2;
            std::nth_element(z.begin(),mid,end);
            scales.push_back(*mid/cams[i].k.fx);
        }
        if (scales.empty()) throw std::runtime_error("No depth support");
        std::sort(scales.begin(),scales.end());
        step=2.5*options.coarseness*scales[scales.size()/2];
    }
    if (!(step>0 && std::isfinite(step))) throw std::runtime_error("Invalid mesh scale");
    std::vector<surface::Sample> samples,cleared;
    // Size of a depth pixel at a point: the second best photo, as one may be a chance close-up.
    auto footprint=[&](V p) {
        double best=INFINITY,second=INFINITY;
        for (auto i:maps) {
            const auto& c=cams[i];
            const auto& k=c.k;
            const V q=c.r*p+c.t;
            if (!(q[2]>0)) continue;
            const double x=k.fx*q[0]/q[2]+k.cx,y=k.fy*q[1]/q[2]+k.cy;
            if (!(x>=0 && y>=0 && x<k.size.width && y<k.size.height)) continue;
            const double size=q[2]/k.fx;
            if (size<best) { second=best;best=size; }
            else second=std::min(second,size);
        }
        return second<INFINITY?second:best;
    };
    // Detail is as fine as the closest photos allow and gets coarser with distance:
    // a remote background must not use up the memory and triangles of the subject.
    std::vector<float> pixel;
    double close=0;
    V middle{};
    constexpr double widest=26000; // steps across the scene: 15 octree levels, more overflow PoissonRecon
    if (options.poisson) {
        const auto begin=input.tellg();
        std::string row;
        std::vector<cv::Vec3f> points(count);
        for (size_t i=0;i<count;++i) points[i]=readVertex(input,row,nullptr);
        input.clear();input.seekg(begin);
        pixel.resize(count);
        surface::parallel(count,[&](size_t i){pixel[i]=float(footprint(points[i]));});
        std::vector<float> sorted;
        size_t kept=0;
        for (size_t i=0;i<count;++i) {
            const bool cut=!options.excluded.empty() && options.excluded[i];
            if (outside(points[i])) { removed+=!cut;continue; }
            sorted.push_back(pixel[i]);
            points[kept++]=points[i];
        }
        if (removed>=count) throw std::runtime_error("No points on the subject");
        points.resize(kept);
        const auto low=sorted.begin()+sorted.size()/10;
        std::nth_element(sorted.begin(),low,sorted.end());
        close=*low;
        if (!(close>0 && std::isfinite(close))) throw std::runtime_error("No depth support");
        if (!options.voxel) step=2.5*options.coarseness*close;
        // Stray points far outside must not stretch the grid.
        double extent=0;
        for (int j=0;j<3;++j) {
            std::vector<float> line;
            for (size_t i=0;i<points.size();i+=1+points.size()/1000000) line.push_back(points[i][j]);
            std::sort(line.begin(),line.end());
            const double lo=line[line.size()/100],hi=line[line.size()-1-line.size()/100];
            middle[j]=(lo+hi)/2;
            extent=std::max(extent,hi-lo);
        }
        if (extent>widest*step) {
            if (options.voxel) throw std::runtime_error("Mesh grid extent exceeded; increase --voxel");
            step=extent/widest;
        }
    }
    auto detail=[&](double size) { return float(std::clamp(size/close,1.,64.)); };
    // An automatic step grows until the scene fits into memory.
    // A surface has about two triangles per cell.
    const size_t cellLimit=std::clamp<size_t>(options.maxFaces*3/5,6000000,12000000);
    const auto cloudStart=input.tellg();
    for (bool fits=false;!fits;) {
        fits=true;
        samples.clear();cleared.clear();
        input.clear();input.seekg(cloudStart);
        std::unordered_map<Cell,size_t,CellHash> bins;
        std::string row;
        for (size_t i=0;i<count;++i) {
            if (i%8192==0) progress(.05+.15*i/count);
            V rgb;
            const auto p=readVertex(input,row,&rgb);
            if ((!options.excluded.empty() && options.excluded[i]) || outside(p)) {
                if (options.poisson) { cleared.emplace_back().point=p/step; }
                continue;
            }
            if (options.poisson) {
                const V d=p-middle;
                if (std::max({std::abs(d[0]),std::abs(d[1]),std::abs(d[2])})>.55*widest*step) continue;
            }
            Cell key;
            const int level=pixel.empty()?0:int(std::log2(detail(pixel[i])));
            for (int j=0;j<3;++j) {
                if (!(std::abs(p[j]/step)<1e7)) throw std::runtime_error("Mesh grid extent exceeded");
                key[j]=int64_t(std::floor(p[j]/(step*(1<<level))));
            }
            key[0]+=int64_t(level)<<32;
            const auto [it,created]=bins.emplace(key,samples.size());
            if (created) {
                if (samples.size()>=cellLimit) {
                    if (options.voxel) throw std::runtime_error("Too many mesh cells; increase --voxel");
                    step*=1.25;
                    fits=false;
                    break;
                }
                samples.emplace_back();
            }
            auto& s=samples[it->second];
            if (!pixel.empty()) s.scale=detail(pixel[i]);
            s.point+=p; s.color+=rgb; ++s.count;
        }
        if (fits && (std::getline(input,row) || !input.eof())) throw std::runtime_error("Unexpected dense cloud data");
    }
    for (auto& s:samples) { s.point/=double(s.count); s.color/=double(s.count); }
    surface::DepthInput inputMaps{cams,maps,depths,std::move(cleared)};
    if (options.poisson) inputMaps.scale=[&](V p){return detail(footprint(p*step));};
    if (options.poisson) inputMaps.shade=[&](const std::vector<surface::Vertex>& vertices,const std::vector<V>& normals) {
        std::vector<surface::Tone> tone(vertices.size());
        for (auto i:maps) {
            const auto& c=cams[i];
            const auto& k=c.k;
            const auto z=depths(i);
            cv::Mat rgb;
            const auto gray=prepare(project.views[i],k.size,meta.value("use_masks",false),&rgb);
            cv::GaussianBlur(rgb,rgb,{},1);
            surface::parallel(vertices.size(),[&](size_t j) {
                const V p=c.r*(vertices[j].p*step)+c.t;
                if (!(p[2]>0)) return;
                const double x=k.fx*p[0]/p[2]+k.cx+.5,y=k.fy*p[1]/p[2]+k.cy+.5;
                if (!(x>=0 && y>=0 && x<k.size.width && y<k.size.height)) return;
                const auto cell=size_t(y)*k.size.width+size_t(x);
                if (gray[cell]<0 || std::abs(z[cell]/p[2]-1)>=.006 || -(c.r*normals[j]).dot(p)<=.3*cv::norm(p)) return;
                const auto q=rgb.at<cv::Vec3b>(int(y),int(x));
                const auto value=std::max({q[0],q[1],q[2]});
                ++tone[j].seen;
                tone[j].dark+=value<=28;
                tone[j].mean+=value;
            });
        }
        for (auto& t:tone) if (t.seen) t.mean/=t.seen;
        return tone;
    };
    size_t oriented=0;
    // Distance from every sample to the surface seen by each map, along its normal.
    std::vector<std::array<double,2>> offsets(options.poisson?samples.size():0);
    for (auto i:maps) {
        auto z=depths(i);
        const auto& a=cams[i];
        const auto& k=a.k;
        if (options.tsdfCache) {
            inputMaps.update(a.r.val,sizeof(a.r.val));
            inputMaps.update(a.t.val,sizeof(a.t.val));
            for (double d:{k.fx,k.fy,k.cx,k.cy,double(k.size.width),double(k.size.height)})
                inputMaps.update(&d,sizeof(d));
            inputMaps.update(z.data(),z.size()*sizeof(float));
        }
        const V direction(-a.r(2,0),-a.r(2,1),-a.r(2,2));
        std::vector<std::array<int8_t,3>> normals;
        const auto file=dense/("frame-"+std::to_string(i+1))/"normals.raw";
        if (options.poisson && fs::exists(file)) normals=loadRaw<std::array<int8_t,3>>(file,z.size());
        for (size_t l=0;l<samples.size();++l) {
            auto& s=samples[l];
            V p=a.r*s.point+a.t;
            if (!(p[2]>0)) continue;
            double x=k.fx*p[0]/p[2]+k.cx+.5,y=k.fy*p[1]/p[2]+k.cy+.5;
            if (!(x>=0 && y>=0 && x<k.size.width && y<k.size.height)) continue;
            const auto pixel=size_t(y)*k.size.width+size_t(x);
            if (std::abs(z[pixel]-p[2])>=.004*p[2]) continue;
            s.direction+=direction;
            if (!normals.empty()) {
                // Views that see the surface face-on measure its slope best.
                const V n(normals[pixel][0]/127.,normals[pixel][1]/127.,normals[pixel][2]/127.);
                const double facing=std::max(0.,-(a.r*n).dot(p)/cv::norm(p));
                s.normal+=n*(facing*facing/p[2]);
                if (!offsets.empty()) {
                    const double weight=facing*facing/p[2];
                    offsets[l][0]+=weight*n.dot(world(a,pixel,z[pixel])-s.point);
                    offsets[l][1]+=weight;
                }
            }
        }
        progress(.2+.2*++oriented/maps.size());
    }
    for (size_t l=0;l<offsets.size();++l) if (offsets[l][1]>0 && samples[l].normal!=V{})
        samples[l].point+=cv::normalize(samples[l].normal)*std::clamp(offsets[l][0]/offsets[l][1],-step*samples[l].scale,step*samples[l].scale);
    std::erase_if(samples,[](const auto& s){return cv::norm(s.direction)<1e-8;});
    for (auto& s:samples) { s.direction=cv::normalize(s.direction); s.point/=step; }
    if (!fs::create_directories(out)) throw std::runtime_error("Mesh directory exists");
    auto paint=[&](std::vector<surface::Vertex>& vertices,const std::vector<V>& normals) {
        // Keep only the three best depth-supported projections per vertex.
        struct Pick { float score{}; cv::Vec3b rgb{}; };
        std::vector<std::array<Pick,3>> best(vertices.size());
        size_t painted=0;
        for (auto i:maps) {
            const auto& c=cams[i];
            const auto& k=c.k;
            const auto [w,h]=k.size;
            const auto z=depths(i);
            cv::Mat rgb;
            const auto gray=prepare(project.views[i],k.size,meta.value("use_masks",false),&rgb);
            for (size_t j=0;j<vertices.size();++j) {
                const V p=c.r*(vertices[j].p*step)+c.t;
                if (!(p[2]>0)) continue;
                const double x=k.fx*p[0]/p[2]+k.cx+.5,y=k.fy*p[1]/p[2]+k.cy+.5;
                if (!(x>=2 && y>=2 && x+2<w && y+2<h)) continue;
                const auto idx=size_t(y)*w+size_t(x);
                const double error=std::abs(z[idx]/p[2]-1.);
                if (gray[idx]<0 || error>=.005) continue;
                const double facing=-(c.r*normals[j]).dot(p)/cv::norm(p);
                if (facing<=.45) continue;
                const double q=error/.003;
                const float score=float(facing*facing*k.fx/(p[2]*(1+q*q)));
                auto& picks=best[j];
                auto worst=std::min_element(picks.begin(),picks.end(),[](auto a,auto b){return a.score<b.score;});
                if (score>worst->score) *worst={score,rgb.at<cv::Vec3b>(int(y),int(x))};
            }
            progress(.8+.18*++painted/maps.size());
        }
        size_t changed=0;
        for (size_t j=0;j<vertices.size();++j) {
            const auto& picks=best[j];
            if (!picks[1].score) continue;
            for (int l=0;l<3;++l) {
                const auto a=picks[0].rgb[l],b=picks[1].rgb[l],c=picks[2].rgb[l];
                vertices[j].color[l]=picks[2].score?std::clamp(c,std::min(a,b),std::max(a,b)):(a+b)*.5;
            }
            ++changed;
        }
        return changed;
    };
    if (options.tsdfCache) {
        inputMaps.update(&step,sizeof(step));
        for (auto& s:samples) {
            inputMaps.update(s.point.val,sizeof(s.point.val));
            inputMaps.update(s.direction.val,sizeof(s.direction.val));
        }
    }
    const surface::Judge empty=[&](const std::vector<V>& points) {
        std::vector<Votes> votes(points.size());
        std::vector<uint16_t> exact(points.size());
        std::vector<uint16_t> seen(points.size()),miss(points.size());
        const bool masks=meta.value("use_masks",false);
        for (auto i:maps) {
            const auto z=depths(i);
            const auto& c=cams[i];
            cv::Mat mask;
            if (masks) {
                const auto& view=project.views[i];
                auto raw=loadMask(view);
                cv::resize(cv::Mat(int(view.size.height),int(view.size.width),CV_8U,raw.data()),mask,
                           cv::Size(int(c.k.size.width),int(c.k.size.height)),0,0,cv::INTER_AREA);
                cv::dilate(mask,mask,cv::Mat(),cv::Point(-1,-1),2);
            }
            surface::parallel(points.size(),[&](size_t j) {
                const V p=points[j]*step;
                vote(c,z,p,votes[j]);
                const V q=c.r*p+c.t;
                if (!(q[2]>0)) return;
                const double x=c.k.fx*q[0]/q[2]+c.k.cx+.5,y=c.k.fy*q[1]/q[2]+c.k.cy+.5;
                if (!(x>=0 && y>=0 && x<c.k.size.width && y<c.k.size.height)) return;
                const auto cell=size_t(y)*c.k.size.width+size_t(x);
                exact[j]+=std::abs(z[cell]-q[2])<=.003*q[2];
                if (!masks) return;
                ++seen[j];
                miss[j]+=mask.at<uint8_t>(int(y),int(x))<128;
            });
        }
        // Several photos must agree: a single mask or depth map can be wrong.
        std::vector<float> result(points.size());
        for (size_t j=0;j<points.size();++j) {
            const bool wrong=(votes[j].conflict>=2 && votes[j].conflict>=votes[j].agree) ||
                             (miss[j]>=2 && miss[j]*5>=seen[j]);
            result[j]=wrong?0:std::clamp((exact[j]-1.f)/6,.05f,1.f);
        }
        return result;
    };
    surface::Refiner refine;
    if (options.refine) refine=[&,inner=surface::Refiner{}](const auto& vertices,const auto& normals,double range,bool fine,
                                                            double fraction,auto& offset,auto& trust) mutable {
        if (!inner) inner=surface::makeRefiner(project,cams,maps,depths,meta.value("use_masks",false),step,
                                               options.refineSide?options.refineSide:options.refine>1?3072:2048,progress.range(.5,.8));
        inner(vertices,normals,range,fine,fraction,offset,trust);
    };
    offsets=std::vector<std::array<double,2>>();
    pixel=std::vector<float>();
    const auto sampled=samples.size();
    const auto result=surface::extract(std::move(samples),step,options,out/"mesh.ply",paint,refine,empty,inputMaps);
    progress(1);
    auto report=outputFile(out/"mesh.json");
    report<<Json{{"schema",1},{"points",count-removed},{"excluded",removed},{"samples",sampled},{"maps",maps.size()},
        {"verified_poses",verified},{"voxel",step},{"min_faces",options.minFaces},
        {"vertices",result.vertices},{"faces",result.faces},{"components",result.components},
        {"photo_colors",options.photoColors},{"recolored",result.recolored},
        {"relief",options.relief},{"refine",options.refine},{"poisson",options.poisson},{"holes",options.holes},{"subject",subject.has_value()},{"max_faces",options.maxFaces},
        {"multiscale",options.multiscale},
        {"tsdf",options.tsdf},{"batches",result.batches},{"reused_batches",result.reused},
        {"refined",bool(options.refined)},{"adaptive",options.adaptive},{"denoise",options.denoise}}.dump(2)<<'\n';
    report.close();
    return result;
}

RefinementReport refineSeries(const Project& project,const fs::path& alignment,const fs::path& dense,
                              const fs::path& out,bool masks,size_t limit) {
    if (!limit || limit>500 || fs::exists(out)) throw std::runtime_error("Invalid refinement limit or directory");
    std::ifstream cameras(alignment/"cameras.json"),summary(dense/"dense.json");
    const auto meta=Json::parse(summary);
    const auto cams=readCameras(project,Json::parse(cameras),mapSide(meta));
    std::ifstream input(dense/"dense.ply",std::ios::binary);
    RefinementReport result{0,cloudHeader(input,dense)};
    if (meta.at("schema")!=1 || meta.at("points")!=result.input || meta.at("use_masks")!=masks)
        throw std::runtime_error("Dense report or mask option does not match");
    const auto [maps,verified]=checkMaps(dense,meta,cams);
    auto folder=[&](size_t i){return dense/("frame-"+std::to_string(i+1));};
    struct Rank { size_t frame; double score; V direction; };
    std::vector<Rank> ranks;
    std::vector<double> scales;
    for (auto i:maps) {
        const auto& k=cams[i].k;
        auto z=readDepth(folder(i)/"depth.pfm",k.size);
        cv::Mat depth(k.size.height,k.size.width,CV_32F,z.data()),valid,count;
        cv::threshold(depth,valid,0,1,cv::THRESH_BINARY);
        cv::boxFilter(valid,count,-1,{33,33},{-1,-1},false,cv::BORDER_CONSTANT);
        const auto missing=cv::countNonZero((count>=16)&(valid==0));
        auto end=std::remove(z.begin(),z.end(),0.f);
        if (end==z.begin() || std::any_of(z.begin(),end,[](float d){return !(d>0 && std::isfinite(d));}))
            throw std::runtime_error("Invalid depth samples");
        auto mid=z.begin()+(end-z.begin())/2;
        std::nth_element(z.begin(),mid,end);
        scales.push_back(*mid/k.fx);
        if (!missing) continue;
        const auto& r=cams[i].r;
        ranks.push_back({i,double(missing)/(missing+(end-z.begin())),V(r(2,0),r(2,1),r(2,2))});
    }
    std::sort(scales.begin(),scales.end());
    const auto radius=.5*scales[scales.size()/2];
    if (!(radius>0 && std::isfinite(radius))) throw std::runtime_error("Invalid refinement scale");
    if (!fs::create_directories(out)) throw std::runtime_error("Refinement directory exists");
    std::vector<GapPoint> points;
    Json selected=Json::array();
    while (!ranks.empty() && result.frames<limit) {
        auto best=std::max_element(ranks.begin(),ranks.end(),[](const Rank& a,const Rank& b){return a.score<b.score;});
        const auto [i,score,direction]=*best;
        ranks.erase(best);
        // Penalize nearly identical viewing directions within 30 degrees.
        for (auto& r:ranks) {
            const double overlap=std::clamp((direction.dot(r.direction)-.8660254)/.1339746,0.,1.);
            r.score*=1.-.65*overlap;
        }
        auto dest=out/("frame-"+std::to_string(i+1));
        const auto n=refineGaps(project,alignment,folder(i),dest,masks);
        ++result.frames;
        selected.push_back({{"frame",i+1},{"score",score},{"candidates",n}});
        std::ifstream file(dest/"additional.ply",std::ios::binary);
        std::string row;
        for (int j=0;j<10;++j) std::getline(file,row);
        for (size_t j=0;j<n;++j) {
            auto p=readVertex(file,row);
            points.push_back({p,std::move(row),{}});
        }
    }
    for (auto i:maps) {
        if (points.empty()) break;
        const auto z=readDepth(folder(i)/"depth.pfm",cams[i].k.size);
        for (auto& p:points) vote(cams[i],z,p.position,p.votes);
    }
    const auto candidates=points.size();
    std::erase_if(points,[](const GapPoint& p){
        return p.votes.conflict>=2 && p.votes.conflict>=p.votes.agree;
    });
    std::stable_sort(points.begin(),points.end(),[](const GapPoint& a,const GapPoint& b){
        return a.votes.agree-b.votes.agree>a.votes.conflict-b.votes.conflict;
    });
    GapIndex index{radius,{}};
    for (size_t i=0;i<points.size();++i) index.cells[index.cell(points[i].position)].push_back(i);
    auto cloud=outputFile(out/"dense.ply");
    cloud<<"ply\nformat ascii 1.0\nelement vertex ";
    const auto pos=cloud.tellp();
    cloud<<std::string(20,' ');
    properties(cloud);
    std::string row;
    for (size_t j=0;j<result.input;++j) {
        auto p=readVertex(input,row);
        if (!points.empty()) index.nearby(p,points,[&](size_t i){points[i].duplicate=true;});
        cloud<<row<<'\n';
    }
    if (std::getline(input,row) || !input.eof()) throw std::runtime_error("Unexpected dense cloud data");
    const auto existing=std::count_if(points.begin(),points.end(),[](const auto& p){return p.duplicate;});
    for (size_t i=0;i<points.size();++i) if (!points[i].duplicate) {
        cloud<<points[i].row<<'\n';
        ++result.added;
        index.nearby(points[i].position,points,[&](size_t j){if (j>i) points[j].duplicate=true;});
    }
    cloud.seekp(pos);
    cloud<<result.input+result.added;
    cloud.close();
    auto report=outputFile(out/"refinement.json");
    report<<Json{{"schema",1},{"input",result.input},{"selected",selected},{"radius",radius},
        {"verified_poses",verified},{"candidates",candidates},{"conflicts",candidates-points.size()},
        {"near_input",existing},{"near_added",points.size()-existing-result.added},
        {"added",result.added},{"points",result.input+result.added}}.dump(2)<<'\n';
    report.close();
    return result;
}

VisibilityReport filterVisibility(const Project& project,const fs::path& alignment,const fs::path& dense,
                                  const fs::path& out) {
    if (fs::exists(out)) throw std::runtime_error("Choose a new visibility directory");
    std::ifstream cameras(alignment/"cameras.json"),summary(dense/"dense.json");
    const auto meta=Json::parse(summary);
    const auto cams=readCameras(project,Json::parse(cameras),mapSide(meta));
    std::ifstream input(dense/"dense.ply",std::ios::binary);
    VisibilityReport report{cloudHeader(input,dense)};
    if (meta.at("schema")!=1 || meta.at("points")!=report.input)
        throw std::runtime_error("Dense report does not match cloud");
    const auto [maps,verifiedPoses]=checkMaps(dense,meta,cams);
    auto folder=[&](size_t i){return dense/("frame-"+std::to_string(i+1));};
    if (!fs::create_directories(out)) throw std::runtime_error("Visibility directory exists");
    auto cloud=outputFile(out/"dense.ply");
    cloud<<"ply\nformat ascii 1.0\nelement vertex ";
    const auto pos=cloud.tellp();
    cloud<<std::string(20,' ');
    properties(cloud);
    // Keep one map and at most one million XYZ coordinates in memory.
    // Replay the ASCII rows to preserve color and coordinate precision.
    constexpr size_t batchSize=1u<<20;
    std::string line;
    for (size_t start=0;start<report.input;start+=batchSize) {
        const auto begin=input.tellg();
        std::vector<V> points(std::min(batchSize,report.input-start));
        std::vector<Votes> votes(points.size());
        for (auto& p:points) p=readVertex(input,line);
        for (auto i:maps) {
            const auto z=readDepth(folder(i)/"depth.pfm",cams[i].k.size);
            for (size_t n=0;n<points.size();++n) vote(cams[i],z,points[n],votes[n]);
        }
        input.seekg(begin);
        for (const auto& v:votes) {
            if (!std::getline(input,line)) throw std::runtime_error("Cannot reread dense cloud");
            if (!v.agree && !v.conflict) ++report.unobserved;
            if (v.conflict>=2 && v.conflict>=v.agree) continue;
            cloud<<line<<'\n';
            ++report.kept;
        }
    }
    if (std::getline(input,line) || !input.eof()) throw std::runtime_error("Unexpected dense cloud data");
    cloud.seekp(pos);
    cloud<<report.kept;
    cloud.close();
    auto result=outputFile(out/"visibility.json");
    result<<Json{{"schema",1},{"input",report.input},{"kept",report.kept},{"unobserved",report.unobserved},
                 {"maps",maps.size()},{"verified_poses",verifiedPoses},{"agreement",.01},{"free_space_margin",.02},
                 {"min_conflicts",2},{"min_neighbors",7}}.dump(2)<<'\n';
    result.close();
    return report;
}

HullReport filterHull(const Project& project,const fs::path& alignment,const fs::path& dense,
                      const fs::path& out) {
    if (fs::exists(out)) throw std::runtime_error("Choose a new hull directory");
    std::ifstream cameras(alignment/"cameras.json");
    const auto cams=readCameras(project,Json::parse(cameras),detailSide);
    std::ifstream input(dense/"dense.ply",std::ios::binary);
    HullReport report{cloudHeader(input,dense)};
    std::string line;

    const auto hull=buildHull(project,cams,true);
    if (!fs::create_directories(out)) throw std::runtime_error("Hull directory exists");
    auto cloud=outputFile(out/"dense.ply");
    cloud<<"ply\nformat ascii 1.0\nelement vertex ";
    const auto pos=cloud.tellp();
    cloud<<std::string(20,' ');
    properties(cloud);
    for (size_t n=0;n<report.input;++n) {
        const V p=readVertex(input,line);
        const auto vote=classify(hull,p);
        if (vote==HullVote::Unknown) ++report.untested;
        else if (vote==HullVote::Outside) continue;
        cloud<<line<<'\n';
        ++report.kept;
    }
    if (std::getline(input,line) || !input.eof()) throw std::runtime_error("Unexpected dense cloud data");
    cloud.seekp(pos);
    cloud<<report.kept;
    cloud.close();
    auto summary=outputFile(out/"hull.json");
    summary<<Json{{"schema",1},{"input",report.input},{"kept",report.kept},{"untested",report.untested},
                  {"registered",hull.size()},{"mask_max_side",1600},{"margin_pixels",2},
                  {"min_views",3},{"reject_misses",2}}.dump(2)<<'\n';
    summary.close();
    return report;
}
}
