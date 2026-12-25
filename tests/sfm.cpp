#include <uowrum/sfm.hpp>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>
#include <set>
#include <stdexcept>

namespace {
using namespace ur;
void require(bool value,const char* message) {
    if (!value) throw std::runtime_error(message);
}
void tracks() {
    const Observation a{0,1,{}},b{1,1,{}},c{2,1,{}},conflict{0,2,{}};
    const std::vector<Edge> edges{{0,1,{{a,b}}},{1,2,{{b,c}}},{0,2,{{conflict,c}}}};
    const auto result=buildTracks(edges);
    require(result.size()==1 && result[0].size()==3,"Track conflicts or missing transitive link");
    for (const auto& o : result[0]) require(o.feature==1,"Conflicting link was accepted");
}

const Pinhole k{{1600,1200},1200,1200,799.5,599.5};
std::vector<Edge> synthetic(bool pureRotation,double turn=0.04) {
    std::mt19937 engine(777);
    std::uniform_real_distribution<double> uniform(-1.,1.);
    std::vector<std::vector<Observation>> obs(5);
    for (uint32_t i=0;i<160;++i) {
        Point3 p{1.1*uniform(engine),0.9*uniform(engine),5.+1.5*uniform(engine)};
        for (size_t j=0;j<obs.size();++j) {
            const double angle=turn*j,c=std::cos(angle),s=std::sin(angle);
            const double x=p.x-(pureRotation ? 0. : 0.45*j);
            Pixel q=k.project({c*x+s*p.z,p.y,-s*x+c*p.z});
            q.x+=0.15*uniform(engine);
            q.y+=0.15*uniform(engine);
            if (j==3 && i%7==0) q.y+=45;
            obs[j].push_back({j,i,q});
        }
    }
    std::vector<Edge> edges;
    for (size_t a=0;a<5;++a) for (size_t b=a+1;b<5;++b) {
        Edge e{a,b,{}};
        for (size_t i=0;i<obs[a].size();++i) e.links.push_back({obs[a][i],obs[b][i]});
        edges.push_back(std::move(e));
    }
    return edges;
}
}
int main() try {
    tracks();
    std::vector<ur::Pinhole> cameras(6,k); // last view deliberately disconnected
    bool rejected=false;
    try { ur::reconstruct(cameras,synthetic(true)); }
    catch (const std::runtime_error& e) {rejected=std::string(e.what()).find("parallax")!=std::string::npos;}
    require(rejected,"Pure rotation generated a map");
    auto extension=synthetic(false);
    for (auto& e:extension) e.trackOnly=true;
    rejected=false;
    try { ur::reconstruct(cameras,extension); }
    catch (const std::runtime_error&) { rejected=true; }
    require(rejected,"Track-only matches seeded a reconstruction");
    extension.front().trackOnly=false;
    auto grown=ur::reconstruct(cameras,extension);
    require(grown.seedA==0 && grown.seedB==1 && grown.poses[4],"Track-only extension failed");
    const auto model=ur::reconstruct(cameras,synthetic(false));
    require(model.poses.size()==6 && !model.poses.back(),"Disconnected view registered");
    require(model.adjustments>0 && model.medianError<0.25 && model.p95Error<0.5,"Refinement failed");
    require(model.points.size()>=150,"Lost valid points");
    require(model.focalScale==1.,"Unexpected calibration change");
    std::vector<Silhouette> masks(cameras.size());
    for (auto& m : masks) m.pixels.fill(1);
    const auto guided=ur::reconstruct(cameras,synthetic(false),false,masks);
    require(guided.points.size()==model.points.size(),"Full silhouettes changed reconstruction");
    auto ambiguous=synthetic(false);
    auto& wrong=ambiguous.back(); // 3 -> 4, both views also linked to earlier frames
    for (size_t i=0;i<wrong.links.size()/2;++i)
        std::swap(wrong.links[i].b,wrong.links[wrong.links.size()-1-i].b);
    const auto cleaned=ur::reconstruct(cameras,std::move(ambiguous),false,masks);
    require(cleaned.rejectedPairs==std::vector<std::array<size_t,2>>{{3,4}},
            "Inconsistent pair was not isolated");
    require(cleaned.points.size()>=150 && cleaned.poses[4] && cleaned.medianError<0.25,
            "Track rebuild damaged consistent points");
    masks[2].pixels.fill(0);
    const auto blocked=ur::reconstruct(cameras,synthetic(false),false,masks);
    require(!blocked.poses[2] && blocked.poses[4],"Pose outside silhouette was accepted");
    masks.pop_back();
    bool invalid=false;
    try {ur::reconstruct(cameras,synthetic(false),false,masks);}
    catch (const std::invalid_argument&) {invalid=true;}
    require(invalid,"Missing silhouette accepted");
    auto biased=cameras;
    for (auto& cam : biased) cam.fx=cam.fy=1260;
    const auto refined=ur::reconstruct(biased,synthetic(false,0.13),true);
    require(std::abs(refined.focalScale*1260-1200)<12,"Failed to recover known focal length");
    require(refined.poses[4] && refined.medianError<0.25,"Calibration lost observations");
    auto split=synthetic(false);
    Edge isolated=split.front();
    isolated.first=5;
    isolated.second=6;
    for (auto& link : isolated.links) {
        link.a.frame=5;
        link.b.frame=6;
    }
    split.insert(split.begin(),isolated);
    auto recovered=ur::reconstruct(std::vector<Pinhole>(7,k),std::move(split));
    require(recovered.seedAttempts==2 && !recovered.poses[5] && recovered.poses[4],
            "Failed to select the larger independent reconstruction");
    const double baseline=double(model.seedB-model.seedA);
    for (size_t i=0;i<5;++i) {
        const auto& pose=model.poses.at(i).value();
        const auto& r=pose.rotation;
        const auto t=pose.translation;
        const double x=-(r[0]*t.x+r[3]*t.y+r[6]*t.z);
        const double z=-(r[2]*t.x+r[5]*t.y+r[8]*t.z);
        const double offset=(double(i)-model.seedA)/baseline;
        require(std::abs(x-offset*std::cos(0.04*model.seedA))<0.04,"Incorrect camera center X");
        require(std::abs(z+offset*std::sin(0.04*model.seedA))<0.04,"Incorrect camera center Z");
        require(std::abs(r[2]-std::sin(0.04*(double(i)-model.seedA)))<0.01,"Incorrect rotation");
    }
    for (const auto& point : model.points) {
        std::set<size_t> frames;
        for (const auto& o : point.observations) {
            require(frames.insert(o.frame).second,"Duplicate view in track");
            require(o.frame!=3 || o.feature%7!=0,"Outlier survived");
        }
        require(frames.size()>=2,"Single-view landmark");
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
