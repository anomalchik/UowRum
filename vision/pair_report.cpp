#include <uowrum/pair_report.hpp>
#include <uowrum/io.hpp>
#include <uowrum/gpu_match.hpp>
#include "workers.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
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
// Text of earlier results: lines of a pair of photographs.
class PairStore {
public:
    struct Entry { std::string summary;std::streamoff begin=0,end=0; };
    explicit PairStore(const EarlierPairs& source):index(source.index) {
        if (index.empty()) return;
        std::ifstream in(source.directory/"pairs.csv",std::ios::binary);
        std::string line;
        std::getline(in,line);
        while (std::getline(in,line)) {
            const auto [key,rest]=split(line);
            entries[key].summary=line.substr(rest);
        }
        observations.open(source.directory/"observations.csv",std::ios::binary);
        if (entries.empty() || !observations) throw std::runtime_error("Cannot read the earlier pairs");
    }
    // Numbers in the earlier series, in the order that it used.
    const Entry* find(size_t i,size_t j,bool& swapped) const {
        if (index.empty() || index.at(i)<0 || index.at(j)<0) return nullptr;
        for (bool s:{false,true}) {
            const auto found=entries.find({index[s?j:i],index[s?i:j]});
            if (found!=entries.end()) { swapped=s;return &found->second; }
        }
        return nullptr;
    }
    // New pairs refer to features by number: those found again have to be the same. Otherwise nothing is reused.
    bool open(const std::vector<Features>& views) {
        if (index.empty()) return true;
        std::map<int,const Features*> again;
        for (size_t i=0;i<views.size();++i) if (index[i]>=0 && views[i].original.width) again[index[i]]=&views[i];
        std::string line;
        std::getline(observations,line);
        auto at=std::streamoff(observations.tellg());
        std::pair<int,int> previous{-1,-1};
        while (std::getline(observations,line)) {
            const auto [key,rest]=split(line);
            auto& e=entries[key];
            if (key!=previous) { e.begin=at;previous=key; }
            at+=std::streamoff(line.size())+1;
            e.end=at;
            const auto f=fields(line);
            for (int side=0;side<2;++side) {
                const auto found=again.find(side?key.second:key.first);
                if (found==again.end()) continue;
                const auto& points=found->second->points;
                const auto id=size_t(std::stoul(f.at(2+side)));
                if (id>=points.size() || std::abs(points[id].x-std::stod(f.at(4+2*side)))>1e-3 ||
                    std::abs(points[id].y-std::stod(f.at(5+2*side)))>1e-3) { index.clear();return false; }
            }
        }
        observations.clear();
        return true;
    }
    // Returns the state of the pair.
    std::string copy(const Entry& e,size_t i,size_t j,bool swapped,std::ostream& summary,std::ostream& out) {
        auto s=fields(e.summary);
        if (swapped) std::swap(s.at(0),s.at(1));
        summary<<i+1<<','<<j+1;
        for (const auto& value:s) summary<<','<<value;
        summary<<'\n';
        observations.clear();
        observations.seekg(e.begin);
        std::string line;
        for (auto at=e.begin;at<e.end && std::getline(observations,line);at+=std::streamoff(line.size())+1) {
            auto f=fields(line);
            if (swapped) { std::swap(f.at(2),f.at(3));std::swap(f.at(4),f.at(6));std::swap(f.at(5),f.at(7)); }
            out<<i+1<<','<<j+1;
            for (size_t k=2;k<f.size();++k) out<<','<<f[k];
            out<<'\n';
        }
        return s.back();
    }
private:
    static std::pair<std::pair<int,int>,size_t> split(const std::string& line) {
        const auto a=line.find(','),b=line.find(',',a+1);
        if (b==std::string::npos) throw std::runtime_error("Damaged list of pairs");
        return {{std::stoi(line)-1,std::stoi(line.substr(a+1))-1},b+1};
    }
    static std::vector<std::string> fields(const std::string& line) {
        std::vector<std::string> list;
        for (size_t from=0;;) {
            const auto to=line.find(',',from);
            list.push_back(line.substr(from,to-from));
            if (to==std::string::npos) return list;
            from=to+1;
        }
    }
    std::vector<int> index;
    std::map<std::pair<int,int>,Entry> entries;
    std::ifstream observations;
};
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
                           const fs::path& output,MatchProfile profile,Progress progress,const SearchOptions& search,
                           const EarlierPairs& earlier) {
    const auto count=project.views.size();
    if (count<2 || count>500) throw std::invalid_argument("Expected 2 to 500 frames");
    if (options.closedLoop && !options.window)
        throw std::invalid_argument("Full enumeration already includes the seam");
    if (fs::exists(output)) throw std::runtime_error("Choose a new result directory");
    if (!earlier.index.empty() && earlier.index.size()!=count) throw std::invalid_argument("Wrong list of earlier photographs");
    PairStore store(earlier);
    // Only photographs of new pairs are searched for features.
    std::vector<char> needed(count,0);
    visitPairs(count,options,[&](CandidatePair pair) {
        bool swapped;
        if (!store.find(pair.first,pair.second,swapped)) needed[pair.first]=needed[pair.second]=1;
        return true;
    });
    std::vector<Features> views(count);
    const auto detect=[&] {
        size_t done=0;
        const auto all=size_t(std::ranges::count(needed,1));
        std::mutex guard;
        // Every photograph takes up to half a gigabyte while its features are searched.
#ifdef __ANDROID__
        Workers workers(std::min(3u,cores()),1);
#else
        Workers workers(std::min(8u,cores()),1);
#endif
        for (size_t i=0;i<count;++i) if (needed[i] && !views[i].original.width) workers.add([&,i] {
            auto input=loadImage(project.views[i],useMasks);
            views[i]=sift(project.views[i].size,input.rgb,input.mask,profile,search);
            std::lock_guard lock(guard);
            progress(.4*double(++done)/double(all));
        });
        workers.finish();
    };
    detect();
    if (!store.open(views)) {
        std::ranges::fill(needed,1);
        detect();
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
    struct Job { size_t i,j;const PairStore::Entry* known;bool swapped;std::optional<Verification> result; };
    std::deque<Job> jobs; // in the order of the lists
    std::mutex guard;
    const auto write=[&](const Job& job) {
        const auto [i,j]=std::pair{job.i,job.j};
        if (job.known) {
            const auto state=store.copy(*job.known,i,j,job.swapped,summary,observations);
            ++(state=="PLANAR_OR_ROTATION"?report.planar:state=="EPIPOLAR_SUPPORT"?report.epipolar:report.insufficient);
            ++report.reused;
        } else {
            const auto& a=views[i];
            const auto& b=views[j];
            const auto& g=*job.result;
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
        }
        matching.count(++processed,total);
    };
    withMatcher([&](const MatchFunction& match){
        // The GPU compares descriptors, all processor cores check the geometry of the pairs compared before.
        Workers workers(cores(),2*size_t(cores()));
        const double ratio=search.ratio>0 ? search.ratio : profile==MatchProfile::thorough ? 0.84 : 0.78;
        const auto flush=[&] {
            for (;;) {
                {
                    std::lock_guard lock(guard);
                    if (jobs.empty() || (!jobs.front().known && !jobs.front().result)) return;
                }
                write(jobs.front());
                std::lock_guard lock(guard);
                jobs.pop_front();
            }
        };
        report.pairs=visitPairs(count,options,[&](CandidatePair pair){
            bool swapped=false;
            const auto* known=store.find(pair.first,pair.second,swapped);
            Job* job;
            {
                std::lock_guard lock(guard);
                job=&jobs.emplace_back(Job{pair.first,pair.second,known,swapped,{}});
            }
            if (!known) {
                const auto& a=views[pair.first];
                const auto& b=views[pair.second];
                workers.add([&,job,near=std::make_shared<Neighbors>(match(a.descriptors,b.descriptors))] {
                    auto g=verify(a,b,mutualMatches(*near,ratio));
                    if (profile==MatchProfile::thorough && search.guided) g=guide(a,b,std::move(g));
                    std::lock_guard lock(guard);
                    job->result=std::move(g);
                });
            }
            flush();
            return true;
        });
        workers.finish();
        flush();
    });
    observations.close();
    summary.close();
    return report;
}
}
