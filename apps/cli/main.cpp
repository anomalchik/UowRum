#include "../common/series.hpp"
#include <uowrum/segment.hpp>
#include <uowrum/gpu.hpp>
#include <uowrum/io.hpp>
#include <uowrum/pairs.hpp>
#include <uowrum/pair_report.hpp>
#include <uowrum/sfm.hpp>
#include <uowrum/depth.hpp>
#include <uowrum/mesh.hpp>
#include <cmath>
#include <algorithm>
#include <charconv>
#include <iostream>
#include <map>
#include <tuple>
#include <stdexcept>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

namespace {
// Photographs are unpacked for the time of the command.
ur::Project load(const std::string& path) {
    static std::vector<app::Series> opened;
    return opened.emplace_back(app::openSeries(ur::pathFromUtf8(path))).project;
}
void help() {
    std::cout << R"(UowRum 0.1 | Vulkan photogrammetry toolkit
  uowrum probe
  uowrum cameras PROJECT
  uowrum pairs PROJECT [--window N [--loop] | --all]
  uowrum match PROJECT FRAME1 FRAME2 NEW_DIR [--use-masks]
  uowrum match-series PROJECT NEW_DIR [--window N [--loop] | --all] [--use-masks] [--thorough] [--side N] [--features N]
  uowrum align PROJECT MATCH_SERIES_DIR NEW_DIR [--refine-focal | --calibrate] [--check-masks] [--guide-masks] [--exclude-pairs CSV] [--solver free|constrained|hybrid]
  uowrum background PROJECT NEW_DIR [--empty PHOTO]
  uowrum segment PROJECT NEW_DIR NETWORK.uwm
  uowrum calibrate PROJECT ALIGN_DIR NEW_DIR
  uowrum depth PROJECT ALIGN_DIR FRAME NEW_DIR [--use-masks [--guide-depth]] [--detail] [--slanted] [--patchmatch] [--shadows]
  uowrum dense PROJECT ALIGN_DIR NEW_DIR [--use-masks [--guide-depth]] [--detail] [--slanted] [--patchmatch] [--shadows]
  uowrum dense PROJECT ALIGN_DIR NEW_DIR [--use-masks] --stereo [--side N] [--sources N] [--rounds N] [--min-views N]
  uowrum filter-hull PROJECT ALIGN_DIR DENSE_DIR NEW_DIR --use-masks
  uowrum filter-visibility PROJECT ALIGN_DIR DENSE_DIR NEW_DIR
  uowrum refine-gaps PROJECT ALIGN_DIR DEPTH_DIR NEW_DIR [--use-masks]
  uowrum refine-region PROJECT ALIGN_DIR DEPTH_DIR NEW_DIR X Y WIDTH HEIGHT [--use-masks]
  uowrum refine-series PROJECT ALIGN_DIR DENSE_DIR NEW_DIR [--use-masks] [--limit N]
  uowrum mesh PROJECT ALIGN_DIR DENSE_DIR NEW_DIR [--refined DIR] [--voxel SIZE] [--min-faces N] [--adaptive [--relief] [--multiscale] | --tsdf [--tsdf-cache DIR] | --poisson [--holes none|small|all] [--subject]] [--denoise] [--refine 1|2] [--max-faces N] [--photo-colors]
  uowrum texture PROJECT ALIGN_DIR DENSE_DIR MESH_DIR NEW_DIR [--size N] [--reduce-glare]
  uowrum scan PHOTOS [--masks-dir DIR] [--template "{stem}_msk.png"]
  uowrum import PHOTOS NEW_PROJECT [--mode object|turntable]
                [--masks-dir DIR] [--template "mask_{stem}.png"] [--use-masks]
  uowrum preview PROJECT FRAME_NUMBER NEW_FILE.png [--invert]
PROJECT is a .uow file or its folder. Frame numbers start at 1. Import copies the photos into the cache
folder of the project. Masks are opt-in.
)";
}
void device(const ur::DeviceInfo& d) {
    std::cout << "GPU: " << d.name << "\nVulkan: " << d.api
              << "\nLocal heaps: " << d.localBytes/(1024*1024)
              << " MiB\nMax storage buffer: " << d.maxStorageBytes << " bytes\n";
}
void cameras(const std::vector<ur::View>& views) {
    using Key=std::tuple<std::string,std::string,std::string,std::optional<double>,
                         std::optional<double>,std::optional<double>,uint32_t,uint32_t>;
    std::map<Key,std::vector<size_t>> groups;
    for (size_t i=0;i<views.size();++i) {
        const auto& v=views[i];
        const auto& m=v.metadata;
        groups[{m.make,m.model,m.lens,m.focalMm,m.equivalent35Mm,m.digitalZoom,
                v.size.width,v.size.height}].push_back(i);
    }
    std::cout<<"Capture profiles: "<<groups.size()<<'\n';
    for (const auto& group : groups) {
        const auto& v=views[group.second.front()];
        const auto& m=v.metadata;
        std::cout<<group.second.size()<<" frames | "<<v.size.width<<'x'<<v.size.height
                 <<" | "<<(m.model.empty() ? "unknown camera" : m.model);
        if (!m.lens.empty()) std::cout<<" | "<<m.lens;
        if (m.focalMm) std::cout<<" | "<<*m.focalMm<<" mm";
        if (m.digitalZoom) std::cout<<" | zoom "<<*m.digitalZoom;
        if (auto k=ur::estimatePinhole(v.size,m))
            std::cout<<" | "<<*m.equivalent35Mm<<" mm equiv. | estimated f="<<k->fx
                     <<" px, center=("<<k->cx<<", "<<k->cy<<")";
        else std::cout<<" | focal length in pixels unknown";
        std::cout<<'\n';
    }
}
size_t positiveNumber(const std::string& s) {
    size_t n{};
    auto end=s.data()+s.size();
    auto [ptr,ec]=std::from_chars(s.data(),end,n);
    if (ec!=std::errc{} || ptr!=end || n==0) throw std::invalid_argument("Expected positive integer");
    return n;
}
void pairs(const std::vector<std::string>& args) {
    const bool series=args[0]=="match-series";
    bool masks=false;
    auto profile=ur::MatchProfile::standard;
    ur::PairOptions opts;
    ur::SearchOptions search;
    bool specified=false;
    for (size_t i=series ? 3 : 2;i<args.size();++i) {
        if (args[i]=="--loop") opts.closedLoop=true;
        else if (series && args[i]=="--use-masks") masks=true;
        else if (series && args[i]=="--thorough") profile=ur::MatchProfile::thorough;
        else if (series && args[i]=="--side" && i+1<args.size()) search.side=uint32_t(positiveNumber(args[++i]));
        else if (series && args[i]=="--features" && i+1<args.size()) search.features=positiveNumber(args[++i]);
        else if (args[i]=="--all" && !specified) {
            opts.window.reset();
            specified=true;
        } else if (args[i]=="--window" && !specified && i+1<args.size()) {
            opts.window=positiveNumber(args[++i]);
            specified=true;
        } else throw std::invalid_argument("Invalid or conflicting pair options");
    }
    const auto p=load(args[1]);
    if (p.views.size()<2) throw std::invalid_argument("Need at least two views");
    if (series) {
        const auto report=ur::analyzeSeries(p,opts,masks,ur::pathFromUtf8(args[2]),profile,{},search);
        std::cout<<"Pairs: "<<report.pairs<<"\nEpipolar support: "<<report.epipolar
                 <<"\nPlanar or rotation: "<<report.planar
                 <<"\nInsufficient support: "<<report.insufficient<<'\n';
        return;
    }
    bool header=true;
    const auto n=ur::visitPairs(p.views.size(),opts,[&](ur::CandidatePair pair) {
        if (header) {
            std::cout<<"first,second,source\n";
            header=false;
        }
        std::cout<<pair.first+1<<','<<pair.second+1<<','
                 <<(!opts.window ? "all" : pair.crossesSeam ? "loop" : "sequence")<<'\n';
        return bool(std::cout);
    });
    if (!std::cout.flush()) throw std::runtime_error("Cannot write pairs");
    std::cerr<<"Candidate pairs: "<<n<<'\n';
}
int run(const std::vector<std::string>& args) {
    if (args.empty() || args[0]=="--help") { help(); return 0; }
    const auto& cmd=args[0];
    if (cmd=="segment" && args.size()==4) {
        const auto dest=ur::pathFromUtf8(args[2]);
        const auto project=ur::segmentPhotos(load(args[1]),dest,ur::pathFromUtf8(args[3]));
        app::saveSeries(project,dest/"project");
        std::cout<<"Masked project: "<<args[2]<<"/project\n";
        return 0;
    }
    if (cmd=="background" && (args.size()==3 || (args.size()==5 && args[3]=="--empty"))) {
        std::optional<ur::fs::path> empty;
        if (args.size()==5) empty=ur::pathFromUtf8(args[4]);
        const auto dest=ur::pathFromUtf8(args[2]);
        app::saveSeries(ur::subtractBackground(load(args[1]),dest,empty),dest/"project");
        std::cout<<"Masked project: "<<args[2]<<"/project\n";
        return 0;
    }
    if (cmd=="calibrate" && args.size()==4) {
        const auto dest=ur::pathFromUtf8(args[3]);
        const auto corrected=ur::calibrate(load(args[1]),ur::pathFromUtf8(args[2]),dest);
        app::saveSeries(corrected,dest,true);
        for (const auto& v:corrected.views) {
            ur::fs::remove(v.photo);
            if (v.mask) ur::fs::remove(*v.mask);
        }
        return 0;
    }
    if (cmd=="mesh" && args.size()>=5) {
        ur::MeshOptions options;
        bool minimum=false;
        for (size_t i=5;i<args.size();++i) {
            if (args[i]=="--adaptive" && !options.adaptive) { options.adaptive=true; continue; }
            if (args[i]=="--subject" && !options.subject) { options.subject=true; continue; }
            if (args[i]=="--denoise" && !options.denoise) { options.denoise=true; continue; }
            if (args[i]=="--photo-colors" && !options.photoColors) { options.photoColors=true; continue; }
            if (args[i]=="--relief" && !options.relief) { options.relief=true; continue; }
            if (args[i]=="--multiscale" && !options.multiscale) { options.multiscale=true; continue; }
            if (args[i]=="--poisson" && !options.poisson) { options.poisson=true; continue; }
            if (args[i]=="--tsdf" && !options.tsdf) { options.tsdf=true; continue; }
            if (i+1>=args.size()) throw std::invalid_argument("Missing mesh option value");
            const auto& flag=args[i];
            const auto& value=args[++i];
            if (flag=="--refined" && !options.refined) options.refined=ur::pathFromUtf8(value);
            else if (flag=="--tsdf-cache" && !options.tsdfCache) options.tsdfCache=ur::pathFromUtf8(value);
            else if (flag=="--min-faces" && !minimum) {
                options.minFaces=positiveNumber(value);
                minimum=true;
            } else if (flag=="--voxel" && !options.voxel) {
                const auto end=value.data()+value.size();
                const auto [ptr,ec]=std::from_chars(value.data(),end,options.voxel);
                if (ec!=std::errc{} || ptr!=end || !(options.voxel>0 && std::isfinite(options.voxel)))
                    throw std::invalid_argument("Invalid voxel size");
            } else if (flag=="--holes") {
                const std::array<std::string,3> names{"none","small","all"};
                options.holes=int(std::find(names.begin(),names.end(),value)-names.begin());
            } else if (flag=="--max-faces" && !options.maxFaces) options.maxFaces=positiveNumber(value);
            else if (flag=="--refine" && !options.refine) options.refine=int(positiveNumber(value));
            else throw std::invalid_argument("Invalid mesh option");
        }
        const auto r=ur::reconstructMesh(load(args[1]),ur::pathFromUtf8(args[2]),
                                         ur::pathFromUtf8(args[3]),ur::pathFromUtf8(args[4]),options);
        std::cout<<"Voxel: "<<r.voxel<<"\nVertices: "<<r.vertices<<"\nFaces: "<<r.faces
                 <<"\nComponents: "<<r.components<<'\n';
        return 0;
    }
    if (cmd=="texture" && args.size()>=6) {
        size_t size=0;
        bool glare=false;
        for (size_t i=6;i<args.size();++i) {
            if (args[i]=="--reduce-glare" && !glare) glare=true;
            else if (args[i]=="--size" && !size && i+1<args.size()) size=positiveNumber(args[++i]);
            else throw std::invalid_argument("Invalid texture option");
        }
        const auto r=ur::textureMesh(load(args[1]),ur::pathFromUtf8(args[2]),
            ur::pathFromUtf8(args[3]),ur::pathFromUtf8(args[4]),ur::pathFromUtf8(args[5]),
            size?size:4096,{},glare);
        std::cout<<"Faces: "<<r.faces<<"\nPhoto texels: "<<r.photographic<<" / "<<r.texels;
        if (glare) std::cout<<"\nGlare avoided at vertices: "<<r.glare<<", too few views to check: "<<r.unchecked;
        std::cout
                 <<"\nScale is arbitrary: 1 reconstruction unit exported as 1 metre.\n";
        return 0;
    }
    if (cmd=="refine-series" && args.size()>=5) {
        bool masks=false;
        size_t limit=0;
        for (size_t i=5;i<args.size();++i) {
            if (args[i]=="--use-masks" && !masks) masks=true;
            else if (args[i]=="--limit" && !limit && i+1<args.size()) limit=positiveNumber(args[++i]);
            else throw std::invalid_argument("Invalid refinement option");
        }
        const auto r=ur::refineSeries(load(args[1]),ur::pathFromUtf8(args[2]),
                                      ur::pathFromUtf8(args[3]),ur::pathFromUtf8(args[4]),masks,limit?limit:12);
        std::cout<<"Selected frames: "<<r.frames<<"\nAdded: "<<r.added<<"\nTotal: "<<r.input+r.added<<'\n';
        return 0;
    }
    if (cmd=="refine-region" && (args.size()==9 || (args.size()==10 && args[9]=="--use-masks"))) {
        auto number=[&](size_t i) {
            uint32_t n{};
            const auto end=args[i].data()+args[i].size();
            const auto [ptr,ec]=std::from_chars(args[i].data(),end,n);
            if (ec!=std::errc{} || ptr!=end) throw std::invalid_argument("Invalid region coordinate");
            return n;
        };
        const ur::DepthRegion roi{number(5),number(6),number(7),number(8)};
        const auto count=ur::refineGaps(load(args[1]),ur::pathFromUtf8(args[2]),
                    ur::pathFromUtf8(args[3]),ur::pathFromUtf8(args[4]),args.size()==10,roi);
        std::cout<<"Refined points: "<<count<<'\n';
        return 0;
    }
    if (cmd=="refine-gaps" && (args.size()==5 || (args.size()==6 && args[5]=="--use-masks"))) {
        const auto count=ur::refineGaps(load(args[1]),ur::pathFromUtf8(args[2]),
                                        ur::pathFromUtf8(args[3]),ur::pathFromUtf8(args[4]),args.size()==6);
        std::cout<<"Additional points: "<<count<<'\n';
        return 0;
    }
    if (cmd=="filter-visibility" && args.size()==5) {
        const auto r=ur::filterVisibility(load(args[1]),ur::pathFromUtf8(args[2]),
                                          ur::pathFromUtf8(args[3]),ur::pathFromUtf8(args[4]));
        std::cout<<"Kept: "<<r.kept<<" / "<<r.input<<"\nNo votes: "<<r.unobserved<<'\n';
        return 0;
    }
    if (cmd=="filter-hull" && args.size()==6 && args[5]=="--use-masks") {
        const auto r=ur::filterHull(load(args[1]),ur::pathFromUtf8(args[2]),
                                    ur::pathFromUtf8(args[3]),ur::pathFromUtf8(args[4]));
        std::cout<<"Kept: "<<r.kept<<" / "<<r.input<<"\nInsufficient views: "<<r.untested<<'\n';
        return 0;
    }
    if ((cmd=="dense" && args.size()>=4) || (cmd=="depth" && args.size()>=5)) {
        bool masks=false,detail=false,slanted=false,guide=false,patchmatch=false,shadows=false;
        ur::StereoOptions stereo;
        for (size_t i=cmd=="dense"?4:5;i<args.size();++i) {
            if (args[i]=="--use-masks" && !masks) masks=true;
            else if (args[i]=="--detail" && !detail) detail=true;
            else if (args[i]=="--slanted" && !slanted) slanted=true;
            else if (args[i]=="--guide-depth" && !guide) guide=true;
            else if (args[i]=="--patchmatch" && !patchmatch) patchmatch=true;
            else if (args[i]=="--stereo" && cmd=="dense" && !stereo.side) { stereo.side=1600;detail=true; }
            else if (stereo.side && args[i]=="--side" && i+1<args.size()) stereo.side=uint32_t(positiveNumber(args[++i]));
            else if (stereo.side && args[i]=="--sources" && i+1<args.size()) stereo.sources=positiveNumber(args[++i]);
            else if (stereo.side && args[i]=="--rounds" && i+1<args.size()) stereo.rounds=int(positiveNumber(args[++i]));
            else if (stereo.side && args[i]=="--min-views" && i+1<args.size()) stereo.minViews=positiveNumber(args[++i]);
            else if (args[i]=="--shadows" && !shadows) shadows=true;
            else throw std::invalid_argument("Invalid depth option");
        }
        const auto project=load(args[1]);
        if (cmd=="dense") {
            const auto r=ur::reconstructDense(project,ur::pathFromUtf8(args[2]),ur::pathFromUtf8(args[3]),
                                              masks,detail,slanted,guide,patchmatch,shadows,ur::DensePass::all,{},0,stereo);
            std::cout<<"Depth maps: "<<r.maps<<" / "<<project.views.size()<<"\nFused points: "<<r.points<<'\n';
            return 0;
        }
        const auto d=ur::estimateDepth(project,ur::pathFromUtf8(args[2]),positiveNumber(args[3])-1,
                                       ur::pathFromUtf8(args[4]),masks,detail,slanted,guide,patchmatch,shadows);
        std::cout<<"Sources:";
        for (auto i : d.sources) std::cout<<' '<<i+1;
        std::cout<<"\nDepth: "<<d.size.width<<'x'<<d.size.height<<"\nValid pixels: "<<d.valid<<'\n';
        return 0;
    }
    if (cmd=="align" && args.size()>=4) {
        ur::AlignOptions options;
        for (size_t i=4;i<args.size();++i) {
            if (args[i]=="--refine-focal") options.refineFocal=true;
            else if (args[i]=="--calibrate") options.calibrate=true;
            else if (args[i]=="--check-masks") options.checkMasks=true;
            else if (args[i]=="--guide-masks") options.guideMasks=true;
            else if (args[i]=="--solver" && !options.solver && i+1<args.size()) {
                const auto& name=args[++i];
                if (name=="free") options.solver=ur::TableSolver::free;
                else if (name=="constrained") options.solver=ur::TableSolver::constrained;
                else if (name=="hybrid") options.solver=ur::TableSolver::hybrid;
                else throw std::invalid_argument("Unknown turntable solver");
            }
            else if (args[i]=="--exclude-pairs" && !options.excludePairs && i+1<args.size())
                options.excludePairs=ur::pathFromUtf8(args[++i]);
            else throw std::invalid_argument("Invalid align option");
        }
        const auto project=load(args[1]);
        const auto model=ur::alignProject(project,ur::pathFromUtf8(args[2]),ur::pathFromUtf8(args[3]),options);
        if (model.table) std::cout<<"Turntable: "<<model.table->reason<<'\n';
        const auto registered=std::count_if(model.poses.begin(),model.poses.end(),
                                           [](const auto& p){return p.has_value();});
        std::cout<<"Seed: "<<model.seedA+1<<" / "<<model.seedB+1
                 <<"\nSeed attempts: "<<model.seedAttempts
                 <<"\nRegistered cameras: "<<registered<<" / "<<model.poses.size()
                 <<"\nTracks: "<<model.trackCount<<"\nPoints: "<<model.points.size()
                 <<"\nBA steps: "<<model.adjustments<<"\nFocal scale: "<<model.focalScale
                 <<"\nReprojection error (px): median "
                 <<model.medianError<<", p95 "<<model.p95Error<<'\n';
        if (options.guideMasks) std::cout<<"Automatically rejected pairs: "<<model.rejectedPairs.size()<<'\n';
        if (options.checkMasks || options.guideMasks)
            std::cout<<"Views with >10% of projections outside mask: "<<model.maskWarnings<<'\n';
        return 0;
    }
    if (cmd=="match" && (args.size()==5 || (args.size()==6 && args[5]=="--use-masks"))) {
        auto project=load(args[1]);
        const bool useMasks=args.size()==6;
        const auto report=ur::analyzePair(project,positiveNumber(args[2])-1,
            positiveNumber(args[3])-1,useMasks,ur::pathFromUtf8(args[4]));
        const auto& g=report.verification;
        std::cout<<"Mask filter: "<<(useMasks?"on":"off")
                 <<"\nSIFT features: "<<report.firstCount<<" / "<<report.secondCount
                 <<"\nUnique mutual ratio matches: "<<g.matches.size()
                 <<"\nFundamental inliers: "<<g.fundamentalCount
                 <<"\nHomography inliers: "<<g.homographyCount
                 <<"\nGeometry: "<<(g.planarOrRotation ? "PLANAR_OR_ROTATION" :
                    g.supported ? "EPIPOLAR_SUPPORT" : "INSUFFICIENT_SUPPORT")<<'\n';
        return 0;
    }
    if ((cmd=="pairs" && args.size()>=2) || (cmd=="match-series" && args.size()>=3)) {
        pairs(args);
        return 0;
    }
    if (cmd=="cameras" && args.size()==2) {
        cameras(load(args[1]).views);
        return 0;
    }
    if (cmd=="probe" && args.size()==1) {
        std::vector<uint32_t> pixels(513*257);
        for (size_t i=0;i<pixels.size();++i)
            pixels[i]=uint32_t(i*2654435761u);
        const auto original=pixels;
        device(ur::applyMask(pixels,true));
        for (size_t i=0;i<pixels.size();++i) {
            auto expected=original[i]^0xff000000u;
            if ((expected>>24)==0) expected=0;
            if (pixels[i]!=expected) throw std::runtime_error("GPU mismatch at "+std::to_string(i));
        }
        std::cout << "Mask compute: PASS (" << pixels.size() << " exact CPU/GPU matches)\n";
        return 0;
    }
    if (cmd=="preview" && (args.size()==4 || (args.size()==5 && args[4]=="--invert"))) {
        auto p=load(args[1]);
        const auto frame=positiveNumber(args[2]);
        if (frame>p.views.size()) throw std::invalid_argument("Invalid frame number");
        const auto& v=p.views[frame-1];
        auto pixels=ur::loadMaskedPixels(v);
        device(ur::applyMask(pixels,args.size()==5));
        ur::writePreview(ur::pathFromUtf8(args[3]),v.orientation().displaySize(),pixels);
        std::cout << ur::utf8(v.photo.filename()) << " -> " << args[3] << '\n';
        return 0;
    }
    const bool importing=cmd=="import";
    const size_t first=importing ? 3 : 2;
    if ((!importing && cmd!="scan") || args.size()<first) { help(); return 2; }
    ur::ScanOptions opts;
    opts.photos=ur::pathFromUtf8(args[1]);
    bool masks=false;
    auto mode=ur::Mode::object;
    for (size_t i=first;i<args.size();++i) {
        const auto& flag=args[i];
        auto value=[&]() -> const std::string& {
            if (++i==args.size()) throw std::invalid_argument("Missing value for "+flag);
            return args[i];
        };
        if (flag=="--masks-dir") opts.masks=ur::pathFromUtf8(value());
        else if (flag=="--template") opts.pattern=value();
        else if (importing && flag=="--use-masks") masks=true;
        else if (importing && flag=="--mode") {
            auto m=value();
            if (m=="turntable") mode=ur::Mode::turntable;
            else if (m!="object") throw std::invalid_argument("Unsupported mode: "+m);
        } else throw std::invalid_argument("Unknown option: "+flag);
    }
    auto scan=ur::scanDirectory(opts);
    cameras(scan.views);
    for (const auto& warning : scan.warnings) std::cerr << "Warning: " << warning << '\n';
    std::cout << "Photos: " << scan.views.size() << "\nMasks: " << scan.matched
              << "\nMissing: " << scan.views.size()-scan.matched
              << "\nUnused masks: " << scan.unused << "\nTemplate: " << opts.pattern << '\n';
    for (const auto& v : scan.views) if (v.mask) {
        std::cout << "Pair: " << ur::utf8(v.photo.filename()) << " -> "
                  << ur::utf8(v.mask->filename()) << " (" << v.size.width << "x" << v.size.height << ")\n";
        break;
    }
    if (!importing) {
        if (scan.matched) std::cout << "Use --use-masks on import to activate matching masks.\n";
        return 0;
    }
    auto project=ur::selectPhotos(std::move(scan),mode,masks);
    const auto file=app::saveSeries(project,ur::pathFromUtf8(args[2]));
    std::cout << "Project: " << ur::utf8(file) << " | masks " << (masks?"enabled":"disabled") << '\n';
    return 0;
}
}

#ifdef _WIN32
int wmain(int argc, wchar_t** argv) {
    SetConsoleOutputCP(CP_UTF8);
#else
int main(int argc, char** argv) {
#endif
    try {
        app::activeLanguage=app::findLanguage("en");
        std::vector<std::string> args;
        for (int i=1;i<argc;++i) {
#ifdef _WIN32
            auto text=ur::fs::path(argv[i]).u8string();
            args.emplace_back(reinterpret_cast<const char*>(text.data()),text.size());
#else
            args.emplace_back(argv[i]);
#endif
        }
        return run(args);
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << '\n';
        return 1;
    }
}
