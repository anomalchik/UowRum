#include "scene.hpp"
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
struct Fit {
    std::vector<Camera> cameras;
    std::vector<V> points;
    std::vector<double> offsets;
    double common{},k1{},k2{};
    double radial(double d) const { return 1+d*(k1+k2*d); }
    bool valid() const {
        if (std::abs(common)>.1 || std::abs(k1)>.5 || std::abs(k2)>.5) return false;
        for (size_t i=0;i<cameras.size();++i) {
            const auto& k=cameras[i].k;
            if (std::abs(offsets[i])>.075) return false;
            const double x=std::max(k.cx,k.size.width-1-k.cx)/k.fx;
            const double y=std::max(k.cy,k.size.height-1-k.cy)/k.fy;
            // Minimum derivative of r*(1+k1*r^2+k2*r^4) up to the corner.
            double d=x*x+y*y;
            if (k2>0) d=std::clamp(-.3*k1/k2,0.,d);
            if (!(1+3*k1*d+5*k2*d*d>.25)) return false;
        }
        return true;
    }
};
struct LandmarkData {
    Track obs;
    std::array<int,3> color;
};
using Tracks=std::vector<LandmarkData>;
double cost(const Fit& s,const Tracks& tracks,std::vector<double>* errors=nullptr) {
    double sum=400*s.common*s.common+100*(s.k1*s.k1+s.k2*s.k2);
    for (double f:s.offsets) sum+=10000*f*f;
    for (size_t i=0;i<tracks.size();++i) for (const auto& o:tracks[i].obs) {
        const auto& c=s.cameras[o.frame];
        const V v=c.r*s.points[i]+c.t;
        if (!(v[2]>1e-8)) return std::numeric_limits<double>::infinity();
        const double x=v[0]/v[2],y=v[1]/v[2],d=s.radial(x*x+y*y);
        const double e=std::hypot(c.k.fx*x*d+c.k.cx-o.pixel.x,c.k.fy*y*d+c.k.cy-o.pixel.y);
        if (errors) errors->push_back(e);
        sum+=e<=2?e*e:4*(e-1);
    }
    return sum;
}
struct Block {
    M inverse;
    V rhs{};
    std::vector<std::pair<int,V>> cross;
};
// Each observation touches seven camera variables and three shared ones.
// Retain the shared columns when eliminating the landmark.
bool update(Fit& s,const Tracks& tracks,size_t anchor,double lambda) {
    const int shared=int(s.cameras.size())*7,n=shared+3;
    cv::Mat H=cv::Mat::zeros(n,n,CV_64F),b=cv::Mat::zeros(n,1,CV_64F);
    auto prior=[&](int i,double w,double value){ H.at<double>(i,i)=w;b.at<double>(i)=-w*value; };
    prior(shared,400,s.common);
    prior(shared+1,100,s.k1);
    prior(shared+2,100,s.k2);
    for (int i=0;i<shared/7;++i) {
        prior(i*7+6,10000,s.offsets[i]);
        // Fixed poses have no Jacobian columns. Pin their zero increments
        // so a partially registered series still has a solvable system.
        if (size_t(i)==anchor || !s.cameras[i].active)
            for (int j=0;j<6;++j) prior(i*7+j,1,0);
    }
    std::vector<Block> blocks(tracks.size());
    for (size_t i=0;i<tracks.size();++i) {
        auto& block=blocks[i];
        M h=M::zeros();
        for (int j=0;j<3;++j) block.cross.emplace_back(shared+j,V{});
        for (const auto& o:tracks[i].obs) {
            const auto& c=s.cameras[o.frame];
            const auto& k=c.k;
            const V v=c.r*s.points[i]+c.t;
            const double z=v[2],x=v[0]/z,y=v[1]/z,d=x*x+y*y;
            const double a=s.radial(d),g=2*s.k1+4*s.k2*d;
            const cv::Vec2d q(k.fx*x,k.fy*y);
            const cv::Vec2d e=cv::Vec2d(o.pixel.x-k.cx,o.pixel.y-k.cy)-a*q;
            const double w=std::min(1.,2./std::max(1e-12,cv::norm(e)));
            const auto D=cv::Matx22d(k.fx*(a+g*x*x),k.fx*g*x*y,k.fy*g*x*y,k.fy*(a+g*y*y))*
                         cv::Matx23d(1,0,-x,0,1,-y)*(1./z);
            const auto jp=D*c.r;
            h+=w*(jp.t()*jp);
            block.rhs+=w*(jp.t()*e);
            const auto pose=D*cv::Matx<double,3,6>{0,z,-v[1],1,0,0,-z,0,v[0],0,1,0,v[1],-v[0],0,0,0,1};
            std::array<cv::Vec2d,10> j{};
            if (o.frame!=anchor) for (int l=0;l<6;++l) j[l]={pose(0,l),pose(1,l)};
            j[6]=j[7]=a*q;j[8]=d*q;j[9]=d*d*q;
            auto col=[&](int l){return l<7?int(o.frame)*7+l:shared+l-7;};
            for (int l=0;l<10;++l) {
                const int u=col(l);
                b.at<double>(u)+=w*j[l].dot(e);
                auto row=H.ptr<double>(u);
                for (int m=0;m<10;++m) row[col(m)]+=w*j[l].dot(j[m]);
                row[u]+=lambda*w*j[l].dot(j[l]);
                const V cross=w*(jp.t()*j[l]);
                if (l<7) block.cross.emplace_back(u,cross);
                else block.cross[l-7].second+=cross;
            }
        }
        for (int j=0;j<3;++j) h(j,j)+=lambda*(1+h(j,j));
        block.inverse=h.inv(cv::DECOMP_CHOLESKY);
        for (const auto& [u,a]:block.cross) {
            const V left=block.inverse*a;
            b.at<double>(u)-=left.dot(block.rhs);
            auto row=H.ptr<double>(u);
            for (const auto& [v,d]:block.cross) row[v]-=left.dot(d);
        }
    }
    cv::Mat delta;
    if (!cv::solve(H,b,delta,cv::DECOMP_CHOLESKY) || !cv::checkRange(delta)) return false;
    auto dx=delta.ptr<double>();
    s.common+=dx[shared];s.k1+=dx[shared+1];s.k2+=dx[shared+2];
    for (size_t i=0;i<s.cameras.size();++i) {
        auto& c=s.cameras[i];
        const auto p=dx+i*7;
        s.offsets[i]+=p[6];
        const double scale=std::exp(dx[shared]+p[6]);
        c.k.fx*=scale;c.k.fy*=scale;
        M dr;
        cv::Rodrigues(V(p),dr);
        c.r=dr*c.r;c.t=dr*c.t+V(p+3);
    }
    for (size_t i=0;i<blocks.size();++i) {
        auto& block=blocks[i];
        for (const auto& [u,a]:block.cross) block.rhs-=dx[u]*a;
        s.points[i]+=block.inverse*block.rhs;
    }
    return s.valid();
}

Tracks readTracks(const fs::path& dir,Fit& s,size_t count) {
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
    Tracks tracks(count);
    for (auto& track:tracks) {
        V p;
        auto& a=track.color;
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
        auto& obs=tracks[i].obs;
        if (!camera.active || !(camera.error(s.points[i],o.pixel)<50) ||
            std::any_of(obs.begin(),obs.end(),[&](const auto& prev){return prev.frame==o.frame;}))
            throw std::runtime_error("Inconsistent calibration observations");
        obs.push_back(o);
        ++support[o.frame];
    }
    for (auto& track:tracks) if (track.obs.size()<2) throw std::runtime_error("Incomplete calibration track");
    if (std::count_if(support.begin(),support.end(),[](auto n){return n>=20;})<5)
        throw std::runtime_error("Insufficient camera support for calibration");
    return tracks;
}

void rectify(const View& source,const View& dest,const Pinhole& k,const Fit& s) {
    auto data=loadImage(source,bool(source.mask));
    const auto [w,h]=source.size;
    M K(k.fx,0,k.cx,0,k.fy,k.cy,0,0,1);
    cv::Mat map,frac;
    cv::initUndistortRectifyMap(K,cv::Vec4d(s.k1,s.k2,0,0),M::eye(),K,cv::Size(w,h),CV_16SC2,map,frac);
    auto convert=[&](const fs::path& path,std::vector<uint8_t>& pixels,int channels){
        cv::Mat raw(h,w,CV_8UC(channels),pixels.data()),result;
        cv::remap(raw,result,map,frac,cv::INTER_LINEAR);
        writePng(path,source.size,{result.data,result.total()*channels},channels);
    };
    convert(dest.photo,data.rgb,3);
    if (source.mask) convert(*dest.mask,data.mask,1);
}
}

void calibrate(const Project& project,const fs::path& dir,const fs::path& output) {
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
    Fit s;
    for (size_t i=0;i<entries.size();++i) {
        const auto& v=project.views[i];
        auto& e=entries[i];
        const auto [w,h]=v.size;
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
    const auto tracks=readTracks(dir,s,count);
    double previous=cost(s,tracks),lambda=1e-4;
    const auto initial=previous;
    int steps=0;
    for (int i=0;i<18;++i) {
        auto trial=s;
        if (update(trial,tracks,anchor-1,lambda)) {
            const double next=cost(trial,tracks);
            if (next<previous) {
                s=std::move(trial);++steps;
                const double improvement=previous-next;
                previous=next;
                if (improvement<1e-7*previous) break;
                lambda=std::max(1e-9,lambda*.25);
                continue;
            }
        }
        lambda*=10;
    }
    if (!steps || !s.valid()) throw std::runtime_error("Calibration did not improve the model");
    std::vector<double> errors;
    cost(s,tracks,&errors);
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
    saveProject(corrected,root);
    for (size_t i=0;i<entries.size();++i) rectify(project.views[i],corrected.views[i],s.cameras[i].k,s);
    std::ofstream cloud(root/"sparse.ply",std::ios::binary),csv(root/"tracks.csv",std::ios::binary);
    cloud.exceptions(std::ios::failbit|std::ios::badbit);csv.exceptions(std::ios::failbit|std::ios::badbit);
    cloud<<std::setprecision(16)<<"ply\nformat ascii 1.0\nelement vertex "<<count
         <<"\nproperty double x\nproperty double y\nproperty double z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
    csv<<std::setprecision(16)<<"point,frame,feature,x,y\n";
    for (size_t i=0;i<count;++i) {
        const V p=s.points[i];
        cloud<<p[0]<<' '<<p[1]<<' '<<p[2];
        for (int a:tracks[i].color) cloud<<' '<<a;
        cloud<<'\n';
        for (const auto& o:tracks[i].obs) {
            const auto& k=s.cameras[o.frame].k;
            const double x=o.pixel.x-k.cx,y=o.pixel.y-k.cy;
            const double radius=std::hypot(x/k.fx,y/k.fy);
            double r=radius;
            for (int l=0;l<12;++l) {
                const double d=r*r;
                r-=(r*s.radial(d)-radius)/(1+3*s.k1*d+5*s.k2*d*d);
            }
            const double a=s.radial(r*r);
            if (!(a>0 && std::abs(r*a-radius)<1e-8)) throw std::runtime_error("Invalid radial inverse");
            csv<<i<<','<<o.frame+1<<','<<o.feature<<','<<k.cx+x/a<<','<<k.cy+y/a<<'\n';
        }
    }
    cloud.close();csv.close();
    Json calibration{{"k1",s.k1},{"k2",s.k2},{"log_focal_offsets",s.offsets},{"common_scale",std::exp(s.common)},
                     {"cost_before",initial},{"cost_after",previous},{"steps",steps},{"rectified",true}};
    Json report{{"schema",1},{"points",count},{"cameras",entries},{"seed",doc.at("seed")},{"calibration",calibration},
                {"median_raw_error_px",errors[errors.size()/2]},{"p95_raw_error_px",errors[errors.size()*95/100]}};
    std::ofstream result(root/"cameras.json");
    result.exceptions(std::ios::failbit|std::ios::badbit);
    result<<report.dump(2)<<'\n';
    result.close();
}
}
