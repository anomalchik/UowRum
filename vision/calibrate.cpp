#include "lens.hpp"
#include <uowrum/io.hpp>
#include <opencv2/imgproc.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace ur {
namespace {
using namespace sfm;
using Json=nlohmann::json;
using Colors=std::vector<std::array<int,3>>;
std::vector<Track> readTracks(const fs::path& dir,LensFit& s,size_t count,Colors& colors) {
    std::ifstream ply(dir/"sparse.ply"),csv(dir/"tracks.csv");
    std::string line;
    auto expect=[&](std::istream& in,std::string text){
        if (!std::getline(in,line) || line!=text) throw std::runtime_error("Invalid calibration input");
    };
    expect(ply,"ply");expect(ply,"format ascii 1.0");expect(ply,"element vertex "+std::to_string(count));
    for (auto name:{"x","y","z"}) expect(ply,std::string("property double ")+name);
    for (auto name:{"red","green","blue"}) expect(ply,std::string("property uchar ")+name);
    expect(ply,"end_header");
    expect(csv,"point,frame,feature,x,y");
    std::vector<Track> tracks(count);
    colors.resize(count);
    for (auto& a:colors) {
        V p;
        if (!std::getline(ply,line) || !(std::istringstream(line)>>p[0]>>p[1]>>p[2]>>a[0]>>a[1]>>a[2]))
            throw std::runtime_error("Invalid calibration point");
        s.points.push_back(p);
    }
    std::vector<size_t> support(s.cameras.size());
    while (std::getline(csv,line)) {
        std::istringstream row(line);
        size_t i,j;
        Observation o{};
        char a,b,c,d;
        if (!(row>>i>>a>>j>>b>>o.feature>>c>>o.pixel.x>>d>>o.pixel.y) ||
            a!=',' || b!=',' || c!=',' || d!=',' || i>=count || !j || j>s.cameras.size())
            throw std::runtime_error("Invalid calibration track");
        o.frame=j-1;
        const auto& camera=s.cameras[o.frame];
        auto& obs=tracks[i];
        if (!camera.active || !(camera.error(s.points[i],o.pixel)<50) ||
            std::any_of(obs.begin(),obs.end(),[&](const auto& prev){return prev.frame==o.frame;}))
            throw std::runtime_error("Inconsistent calibration observations");
        obs.push_back(o);
        ++support[o.frame];
    }
    for (auto& track:tracks) if (track.size()<2) throw std::runtime_error("Incomplete calibration track");
    if (std::count_if(support.begin(),support.end(),[](auto n){return n>=20;})<5)
        throw std::runtime_error("Insufficient camera support for calibration");
    return tracks;
}

void rectify(const View& source,const View& dest,const Lens& lens) {
    auto data=loadImage(source,bool(source.mask));
    const auto [w,h]=source.size;
    const auto& k=lens.k;
    M K(k.fx,0,k.cx,0,k.fy,k.cy,0,0,1);
    cv::Mat map,frac;
    cv::initUndistortRectifyMap(K,cv::Vec4d(lens.k1,lens.k2,0,0),M::eye(),K,cv::Size(w,h),CV_16SC2,map,frac);
    auto convert=[&](const fs::path& path,std::vector<uint8_t>& pixels,int channels){
        cv::Mat raw(h,w,CV_8UC(channels),pixels.data()),result;
        cv::remap(raw,result,map,frac,cv::INTER_LINEAR);
        writePng(path,source.size,{result.data,result.total()*channels},channels);
    };
    convert(dest.photo,data.rgb,3);
    if (source.mask) convert(*dest.mask,data.mask,1);
}
}

Project calibrate(const Project& project,const fs::path& dir,const fs::path& output) {
#ifdef __MINGW32__
    cv::setNumThreads(1);
#endif
    if (fs::exists(output)) throw std::runtime_error("Choose a new calibration directory");
    std::ifstream file(dir/"cameras.json");
    const auto doc=Json::parse(file);
    auto entries=doc.at("cameras");
    const auto count=doc.at("points").get<size_t>(),anchor=doc.at("seed").at(0).get<size_t>();
    if (doc.at("schema")!=1 || doc.contains("calibration") || !count || count>1000000 ||
        !entries.is_array() || entries.size()!=project.views.size() || entries.size()>500 ||
        !anchor || anchor>entries.size()) throw std::runtime_error("Invalid calibration model");
    LensFit s;
    s.groups.resize(1);
    s.group.resize(entries.size());
    for (size_t i=0;i<entries.size();++i) {
        const auto& v=project.views[i];
        auto& e=entries[i];
        const auto [w,h]=v.size;
        if (e.contains("k1")) throw std::runtime_error("The alignment is already calibrated");
        if (v.size!=project.views[0].size || w>=32767 || h>=32767 || uint64_t(w)*h>32000000 ||
            e.at("frame")!=i+1 || e.at("file")!=utf8(v.photo.filename()) || e.at("width")!=w || e.at("height")!=h)
            throw std::runtime_error("Calibration requires matching views of equal size");
        Camera c{{v.size,e.at("fx"),e.at("fy"),e.at("cx"),e.at("cy")}};
        if (!(c.k.fx>0 && c.k.fy>0 && c.k.cx>=0 && c.k.cx<w && c.k.cy>=0 && c.k.cy<h))
            throw std::runtime_error("Invalid calibration intrinsics");
        c.active=e.at("registered");
        if (c.active) {
            c.r=M(e.at("R").get<std::array<double,9>>().data());
            c.t=V(e.at("t").get<std::array<double,3>>().data());
            if (cv::norm(c.r*c.r.t()-M::eye())>1e-5 || cv::determinant(c.r)<0)
                throw std::runtime_error("Invalid calibration rotation");
        }
        s.cameras.push_back(c);s.offsets.push_back(0);
    }
    if (!s.cameras[anchor-1].active) throw std::runtime_error("Invalid calibration anchor");
    Colors colors;
    const auto tracks=readTracks(dir,s,count,colors);
    const auto fit=refineLens(s,tracks,anchor-1);
    if (!fit.steps || !s.valid()) throw std::runtime_error("Calibration did not improve the model");
    std::vector<double> errors;
    lensCost(s,tracks,&errors);
    std::sort(errors.begin(),errors.end());
    Project corrected=project;
    const auto root=fs::absolute(output);
    for (size_t i=0;i<entries.size();++i) {
        auto& v=corrected.views[i];
        const auto stem="frame-"+std::to_string(i+1);
        v.photo=root/(stem+".png");
        if (v.mask) v.mask=root/(stem+"-mask.png");
        const auto& c=s.cameras[i];
        auto& e=entries[i];
        e["file"]=utf8(v.photo.filename());e["fx"]=c.k.fx;e["fy"]=c.k.fy;
        e.erase("outside_mask");e.erase("projected_points");
        if (c.active) {
            e["R"]=std::vector<double>(c.r.val,c.r.val+9);
            e["t"]={c.t[0],c.t[1],c.t[2]};
        }
    }
    if (!fs::create_directories(root)) throw std::runtime_error("Choose a new calibration directory");
    for (size_t i=0;i<entries.size();++i) rectify(project.views[i],corrected.views[i],s.lens(i));
    std::ofstream cloud(root/"sparse.ply",std::ios::binary),csv(root/"tracks.csv",std::ios::binary);
    cloud.exceptions(std::ios::failbit|std::ios::badbit);csv.exceptions(std::ios::failbit|std::ios::badbit);
    cloud<<std::setprecision(16)<<"ply\nformat ascii 1.0\nelement vertex "<<count
         <<"\nproperty double x\nproperty double y\nproperty double z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
    csv<<std::setprecision(16)<<"point,frame,feature,x,y\n";
    for (size_t i=0;i<count;++i) {
        const V p=s.points[i];
        cloud<<p[0]<<' '<<p[1]<<' '<<p[2];
        for (int a:colors[i]) cloud<<' '<<a;
        cloud<<'\n';
        for (const auto& o:tracks[i]) {
            const auto p=s.lens(o.frame).correct(o.pixel);
            csv<<i<<','<<o.frame+1<<','<<o.feature<<','<<p.x<<','<<p.y<<'\n';
        }
    }
    cloud.close();csv.close();
    Json calibration{{"k1",s.groups[0].k1},{"k2",s.groups[0].k2},{"log_focal_offsets",s.offsets},{"common_scale",std::exp(s.groups[0].common)},
                     {"cost_before",fit.before},{"cost_after",fit.after},{"steps",fit.steps},{"rectified",true}};
    Json report{{"schema",1},{"points",count},{"cameras",entries},{"seed",doc.at("seed")},{"calibration",calibration},
                {"median_raw_error_px",errors[errors.size()/2]},{"p95_raw_error_px",errors[errors.size()*95/100]}};
    std::ofstream result(root/"cameras.json");
    result.exceptions(std::ios::failbit|std::ios::badbit);
    result<<report.dump(2)<<'\n';
    result.close();
    return corrected;
}
}
