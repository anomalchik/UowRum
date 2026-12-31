#include <uowrum/io.hpp>
#include <uowrum/sfm.hpp>
#include "turntable.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <set>
#include <stdexcept>
#include <string_view>
#include <tuple>

namespace ur {
namespace {
using Json=nlohmann::json;
using Key=std::pair<size_t,size_t>;
struct Csv {
    std::ifstream file;
    std::string line;
    size_t number=0;
    Csv(const fs::path& path,std::string_view header):file(path) {
        if (!next() || line!=header) throw std::runtime_error("Missing or invalid "+utf8(path));
    }
    bool next() {
        if (!std::getline(file,line)) {
            if (!file.eof()) throw std::runtime_error("CSV read error");
            return false;
        }
        ++number;
        if (!line.empty() && line.back()=='\r') line.pop_back();
        return true;
    }
    template<class... Values> void read(Values&... values) {
        std::string_view rest=line;
        auto field=[&](auto& value) {
            auto pos=rest.find(',');
            auto text=rest.substr(0,pos);
            if (text.empty()) throw std::runtime_error("Missing CSV field at line "+std::to_string(number));
            if constexpr (std::is_same_v<std::decay_t<decltype(value)>,std::string_view>) value=text;
            else {
                auto end=text.data()+text.size();
                auto result=std::from_chars(text.data(),end,value);
                if (result.ec!=std::errc{} || result.ptr!=end)
                    throw std::runtime_error("Invalid CSV number at line "+std::to_string(number));
            }
            rest=pos==rest.npos ? std::string_view{} : rest.substr(pos+1);
        };
        (field(values),...);
        if (!rest.empty()) throw std::runtime_error("Unexpected CSV columns");
    }
};
struct Entry {
    Edge edge;
    size_t expected=0;
    bool supported=false;
    size_t homographies=0;
    std::set<uint32_t> left,right;
};
std::vector<Edge> readEdges(const Project& project,const fs::path& input,const std::set<Key>& excluded,bool guided) {
    Csv summary(input/"pairs.csv","frame1,frame2,features1,features2,mutual,f_inliers,h_inliers,status");
    std::map<Key,Entry> pairs;
    std::vector<size_t> counts(project.views.size(),SIZE_MAX);
    auto setCount=[&](size_t frame,size_t count) {
        if (count>8192 || (counts[frame]!=SIZE_MAX && counts[frame]!=count))
            throw std::runtime_error("Inconsistent feature count");
        counts[frame]=count;
    };
    while (summary.next()) {
        size_t i,j,n,m,mutual,f,h;
        std::string_view status;
        summary.read(i,j,n,m,mutual,f,h,status);
        if (!i || i>=j || j>project.views.size() || mutual>std::min(n,m) || f>mutual || h>mutual ||
            (status!="EPIPOLAR_SUPPORT" && status!="PLANAR_OR_ROTATION" && status!="INSUFFICIENT_SUPPORT"))
            throw std::runtime_error("Invalid pair summary");
        setCount(i-1,n);
        setCount(j-1,m);
        // Small turntable increments often leave almost planar visible patches.
        // Retain verified tracks for PnP without seeding from a homography.
        const bool extend=guided && project.mode==Mode::turntable && status=="PLANAR_OR_ROTATION" &&
                          f>=32 && f*5>=mutual*4;
        if (!pairs.emplace(Key{i,j},Entry{{i-1,j-1,{},h,extend},f,extend || status=="EPIPOLAR_SUPPORT",0,{},{}}).second)
            throw std::runtime_error("Duplicate pair");
    }
    for (const auto& key : excluded)
        if (!pairs.contains(key)) throw std::runtime_error("Excluded pair missing from pairs.csv");
    Csv obs(input/"observations.csv","frame1,frame2,id1,id2,x1,y1,x2,y2,f_inlier,h_inlier");
    std::map<Key,Pixel> pixels;
    auto validate=[&](const Observation& o) {
        auto [x,y]=o.pixel;
        const auto size=project.views[o.frame].size;
        if (o.feature>=counts[o.frame] || !(x>=0 && y>=0 && x<size.width && y<size.height))
            throw std::runtime_error("Invalid observation");
        auto [it,newPoint]=pixels.emplace(Key{o.frame,o.feature},o.pixel);
        if (!newPoint && (it->second.x!=x || it->second.y!=y))
            throw std::runtime_error("Feature coordinates disagree between pairs");
    };
    while (obs.next()) {
        Observation a{},b{};
        unsigned f,h;
        obs.read(a.frame,b.frame,a.feature,b.feature,a.pixel.x,a.pixel.y,b.pixel.x,b.pixel.y,f,h);
        auto it=pairs.find({a.frame,b.frame});
        if (it==pairs.end() || f>1 || h>1) throw std::runtime_error("Unknown pair or flag");
        --a.frame;
        --b.frame;
        validate(a);
        validate(b);
        auto& entry=it->second;
        if ((!f && !h) || !entry.left.insert(a.feature).second || !entry.right.insert(b.feature).second)
            throw std::runtime_error("Invalid or duplicate correspondence");
        entry.homographies+=h;
        if (f) entry.edge.links.push_back({a,b});
    }
    std::vector<Edge> result;
    for (auto& [key,entry] : pairs) {
        if (entry.expected!=entry.edge.links.size() || entry.homographies!=entry.edge.homographySupport)
            throw std::runtime_error("Incomplete observations.csv");
        if (excluded.contains(key)) continue;
        entry.edge.weak=!entry.supported;
        if (entry.supported || entry.edge.links.size()>=6) result.push_back(std::move(entry.edge));
    }
    return result;
}

std::ofstream create(const fs::path& p) {
    std::ofstream file(p,std::ios::binary);
    file.exceptions(std::ios::failbit|std::ios::badbit);
    file<<std::setprecision(14);
    return file;
}
// Check the entire cloud, including landmarks never matched in this image.
// Occluded object points should still project inside its silhouette.
bool checkMask(Json& item,const SparseModel& model,const Pose& pose,const Pinhole& k,
               std::span<const uint8_t> mask) {
    size_t insideFrame=0,outsideMask=0;
    const auto& r=pose.rotation;
    const auto t=pose.translation;
    for (const auto& landmark : model.points) {
        const auto [x,y,z]=landmark.point;
        const Point3 q{r[0]*x+r[1]*y+r[2]*z+t.x,r[3]*x+r[4]*y+r[5]*z+t.y,
                       r[6]*x+r[7]*y+r[8]*z+t.z};
        if (!(q.z>0)) continue;
        const auto p=k.project(q);
        if (!(p.x>=-0.5 && p.y>=-0.5 && p.x<k.size.width-0.5 && p.y<k.size.height-0.5)) continue;
        ++insideFrame;
        outsideMask+=mask[size_t(p.y+0.5)*k.size.width+size_t(p.x+0.5)]<128;
    }
    item["projected_points"]=insideFrame;
    item["outside_mask"]=outsideMask;
    return outsideMask*10>insideFrame;
}
void writeModel(const Project& project,const std::vector<Pinhole>& cameras,
                SparseModel& model,const fs::path& output,const AlignOptions& options,const std::set<Key>& excluded) {
    const bool checkMasks=options.checkMasks;
    std::vector<size_t> counts(cameras.size());
    auto tracks=create(output/"tracks.csv");
    tracks<<"point,frame,feature,x,y\n";
    for (size_t i=0;i<model.points.size();++i) for (auto& o : model.points[i].observations) {
        ++counts[o.frame];
        tracks<<i<<','<<o.frame+1<<','<<o.feature<<','<<o.pixel.x<<','<<o.pixel.y<<'\n';
    }
    tracks.close();
    Json poses=Json::array();
    for (size_t i=0;i<cameras.size();++i) {
        const auto& k=cameras[i];
        const auto& v=project.views[i];
        Json item{{"frame",i+1},{"file",utf8(v.photo.filename())},{"registered",bool(model.poses[i])},
                  {"observations",counts[i]},{"width",k.size.width},{"height",k.size.height},
                  {"fx",k.fx},{"fy",k.fy},{"cx",k.cx},{"cy",k.cy}};
        if (!model.lenses.empty()) { item["k1"]=model.lenses[i].k1;item["k2"]=model.lenses[i].k2; }
        if (model.poses[i]) {
            const auto& pose=*model.poses[i];
            item["R"]=pose.rotation;
            item["t"]={pose.translation.x,pose.translation.y,pose.translation.z};
            if (checkMasks) model.maskWarnings+=checkMask(item,model,pose,k,loadImage(v,true).mask);
        }
        poses.push_back(std::move(item));
        options.progress(.8+.19*(i+1)/cameras.size());
    }
    auto landmarks=create(output/"landmarks.csv");
    landmarks<<"x,y,z\n";
    for (const auto& p:model.points) landmarks<<p.point.x<<','<<p.point.y<<','<<p.point.z<<'\n';
    landmarks.close();
    if (!options.deferCloud) {
        buildSparseCloud(project,output);
        fs::remove(output/"landmarks.csv");
    }
    Json report{{"schema",1},{"convention","X_camera = R * X_world + t; row-major"},
                {"scale","unit seed baseline"},{"seed",{model.seedA+1,model.seedB+1}},
                {"tracks",model.trackCount},{"points",model.points.size()},{"focal_scale",model.focalScale},{"calibrated",!model.lenses.empty()},
                {"seed_attempts",model.seedAttempts},{"ba_steps",model.adjustments},{"median_error_px",model.medianError},
                {"p95_error_px",model.p95Error},{"cameras",std::move(poses)}};
    if (checkMasks) report["mask_warnings"]=model.maskWarnings;
    if (model.table) {
        const auto& t=*model.table;
        auto& table=report["turntable"];
        const auto solver=options.solver.value_or(TableSolver::hybrid);
        table={{"requested",solver==TableSolver::free?"free":solver==TableSolver::hybrid?"hybrid":"constrained"},
               {"selected",t.constrained?"constrained":"free"},{"reason",t.reason},
               {"stationary_tracks",t.stationary},{"validation_count",t.validationCount},
               {"rotation_rms_rad",t.rotationError},{"centre_rms_relative",t.centreError}};
        if (t.validationCount) {
            table["free_median_px"]=t.freeError;
            table["constrained_median_px"]=t.fixedError;
        }
        if (t.constrained) {
            table["axis"]={t.axis.x,t.axis.y,t.axis.z};
            table["pivot"]={t.pivot.x,t.pivot.y,t.pivot.z};
            for (size_t i=0;i<t.radians.size();++i) if (model.poses[i])
                report["cameras"][i]["angle_rad"]=t.radians[i];
        }
    }
    if (options.guideMasks) {
        auto pairs=create(output/"rejected-pairs.csv");
        pairs<<"frame1,frame2\n";
        for (auto [a,b] : model.rejectedPairs) pairs<<a+1<<','<<b+1<<'\n';
        pairs.close();
        report["mask_guided"]=true;
        report["rejected_pairs"]=model.rejectedPairs.size();
    }
    if (!excluded.empty()) report["excluded_pairs"]=excluded;
    auto camerasFile=create(output/"cameras.json");
    camerasFile<<report.dump(2)<<'\n';
    camerasFile.close();
}
}
Project withLenses(Project project,const fs::path& alignment) {
    std::ifstream file(alignment/"cameras.json");
    const auto cameras=Json::parse(file).at("cameras");
    if (cameras.size()!=project.views.size()) throw std::runtime_error("Camera report does not match project");
    for (size_t i=0;i<cameras.size();++i) {
        const auto& e=cameras[i];
        if (e.contains("k1"))
            project.views[i].lens=Lens{{project.views[i].size,e.at("fx"),e.at("fy"),e.at("cx"),e.at("cy")},e.at("k1"),e.at("k2")};
    }
    return project;
}
void buildSparseCloud(const Project& source,const fs::path& output,Progress progress,size_t maxPoints,size_t minViews) {
    // While aligning, the views already carry their lenses and the report is not written yet.
    const auto project=fs::exists(output/"cameras.json")?withLenses(source,output):source;
    Csv landmarks(output/"landmarks.csv","x,y,z");
    std::vector<Point3> points;
    while (landmarks.next()) {
        auto& p=points.emplace_back();
        landmarks.read(p.x,p.y,p.z);
    }
    std::vector<std::vector<std::pair<size_t,Pixel>>> samples(project.views.size());
    std::vector<std::array<uint64_t,4>> colors(points.size());
    Csv tracks(output/"tracks.csv","point,frame,feature,x,y");
    while (tracks.next()) {
        size_t id,frame,feature;
        Pixel pixel;
        tracks.read(id,frame,feature,pixel.x,pixel.y);
        if (id>=points.size() || !frame || frame>samples.size() || !std::isfinite(pixel.x) || !std::isfinite(pixel.y))
            throw std::runtime_error("Invalid landmark observation");
        samples[frame-1].emplace_back(id,pixel);
    }
    progress(.05);
    for (size_t i=0;i<samples.size();++i) if (!samples[i].empty()) {
        const auto& v=project.views[i];
        auto image=loadImage(v,false);
        for (auto [id,p]:samples[i]) {
            // Corrected coordinates may leave the frame slightly.
            auto x=uint32_t(std::clamp(std::lround(p.x),0l,long(v.size.width-1)));
            auto y=uint32_t(std::clamp(std::lround(p.y),0l,long(v.size.height-1)));
            for (int c=0;c<3;++c) colors[id][c]+=image.rgb[3*(y*v.size.width+x)+c];
            ++colors[id][3];
        }
        progress(.05+.85*(i+1)/samples.size());
    }
    std::vector<size_t> shown;
    for (size_t i=0;i<points.size();++i) {
        if (!colors[i][3]) throw std::runtime_error("Missing landmark observations");
        if (colors[i][3]>=minViews) shown.push_back(i);
    }
    const size_t total=shown.size();
    const size_t keep=(maxPoints && total>maxPoints)?maxPoints:total;
    auto cloud=create(output/"sparse.ply");
    cloud<<"ply\nformat ascii 1.0\nelement vertex "<<keep
         <<"\nproperty double x\nproperty double y\nproperty double z\n"
         <<"property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
    for (size_t k=0;k<keep;++k) {
        const size_t i=shown[keep==total?k:size_t(double(k)*total/keep)];
        if (k%4096==0) progress(.9+.1*k/keep);
        auto& p=points[i];
        cloud<<p.x<<' '<<p.y<<' '<<p.z;
        for (int c=0;c<3;++c) cloud<<' '<<colors[i][c]/colors[i][3];
        cloud<<'\n';
    }
    cloud.close();
    progress(1);
}
SparseModel alignProject(const Project& project,const fs::path& matches,const fs::path& output,AlignOptions options) {
    if (fs::exists(output)) throw std::runtime_error("Choose a new result directory");
    std::vector<Pinhole> cameras;
    std::vector<Silhouette> masks;
    if (options.guideMasks) {
        options.checkMasks=true;
        if (project.views.size()>500) throw std::invalid_argument("Too many views");
        masks.reserve(project.views.size());
    }
    const bool refineFocal=options.refineFocal;
    for (const auto& v : project.views) {
        if (options.checkMasks && !v.mask) throw std::invalid_argument("Mask check requires active masks");
        const auto& ref=project.views.front().metadata;
        const auto& m=v.metadata;
        if (refineFocal && (m.make!=ref.make || m.model!=ref.model || m.lens!=ref.lens ||
            m.focalMm!=ref.focalMm || m.digitalZoom!=ref.digitalZoom || m.equivalent35Mm!=ref.equivalent35Mm))
            throw std::invalid_argument("Focal refinement requires a single camera profile");
        const auto k=estimatePinhole(v.size,v.metadata);
        if (!k) throw std::runtime_error("Missing 35 mm focal equivalent for "+utf8(v.photo.filename())+
                                         "; reimport schema 1 projects");
        cameras.push_back(*k);
    }
    std::set<Key> excluded;
    if (options.excludePairs) {
        Csv csv(*options.excludePairs,"frame1,frame2");
        while (csv.next()) {
            size_t a,b;
            csv.read(a,b);
            if (!a || a>=b || b>cameras.size() || !excluded.emplace(a,b).second)
                throw std::invalid_argument("Invalid or duplicate excluded pair");
        }
    }
    if (options.guideMasks) for (const auto& view : project.views) {
        const auto raw=loadMask(view);
        auto& small=masks.emplace_back();
        const auto [w,h]=view.size;
        constexpr size_t n=Silhouette::side;
        // Conservative resampling: keep a cell when any intersecting pixel is foreground.
        for (size_t j=0;j<n;++j) for (size_t i=0;i<n;++i) {
            const size_t x0=i*w/n,x1=((i+1)*w+n-1)/n;
            const size_t y0=j*h/n,y1=((j+1)*h+n-1)/n;
            auto& value=small.pixels[j*n+i];
            for (size_t y=y0;y<y1 && !value;++y) {
                for (size_t x=x0;x<x1;++x) if (raw[y*w+x]>=128) {
                    value=1;
                    break;
                }
            }
        }
    }
    if (project.mode!=Mode::turntable && options.solver)
        throw std::invalid_argument("--solver requires a turntable project");
    std::vector<size_t> lenses;
    if (options.calibrate) {
        // Rotated photographs of the same camera share a lens.
        using Profile=std::tuple<uint32_t,uint32_t,std::string,std::string,std::string,double,double,double>;
        std::map<Profile,size_t> known;
        for (const auto& v:project.views) {
            const auto& m=v.metadata;
            lenses.push_back(known.try_emplace({std::max(v.size.width,v.size.height),std::min(v.size.width,v.size.height),
                m.make,m.model,m.lens,m.focalMm.value_or(0),m.equivalent35Mm.value_or(0),m.digitalZoom.value_or(1)},known.size()).first->second);
        }
    }
    auto edges=readEdges(project,matches,excluded,options.guideMasks);
    options.progress(.1);
    auto result=project.mode==Mode::turntable?
        alignTable(cameras,std::move(edges),refineFocal,masks,options.solver.value_or(TableSolver::hybrid),options.progress.range(.1,.8),lenses):
        reconstruct(cameras,std::move(edges),refineFocal,masks,options.progress.range(.1,.8),lenses);
    options.progress(.8);
    auto corrected=project;
    for (size_t i=0;i<cameras.size();++i) {
        auto& k=cameras[i];
        if (!result.lenses.empty()) {
            k=result.lenses[i].k;
            corrected.views[i].lens=result.lenses[i];
        } else {
            k.fx*=result.focalScale;
            k.fy*=result.focalScale;
        }
    }
    if (!fs::create_directories(output)) throw std::runtime_error("Output directory exists");
    writeModel(corrected,cameras,result,output,options,excluded);
    return result;
}
}
