#pragma once
// Parameters of the stages and their meaning: one for the desktop and the phone, so that both build the same clouds.
#include "archive.hpp"
#include <uowrum/depth.hpp>
#include <uowrum/matching.hpp>
#include <uowrum/mesh.hpp>
#include <uowrum/pair_report.hpp>
#include <uowrum/sfm.hpp>
#include <uowrum/gpu.hpp>

namespace app {
// Values of projects made before a parameter existed; for an empty object all defaults.
inline Json upgradeQuality(Json q,bool legacySurface=false,Mode mode=Mode::object) {
    const bool fresh=q.empty();
    const auto fill=[&](const char* key,Json value) {if (!q.contains(key)) q[key]=std::move(value);};
    fill("photoSide",2400);fill("pairMode",0);fill("tableSolver",0);
    // The wide window of former projects of places.
    fill("pairNeighbours",mode==Mode::environment && q.at("pairMode")==1?20:5);
    fill("mesh",4);
    fill("lens",q.value("refineFocal",false)?1:2);
    fill("matchRatio",84);fill("guided",true);
    fill("sparseLimit",0);fill("sparseViews",2);
    fill("depthSide",1600);fill("depthSources",8);fill("depthRounds",2);
    fill("denseLimit",0);fill("denseViews",3);
    const int detail=q.value("meshDetail",1);
    fill("meshCell",detail==0?180:detail==2?70:100);
    fill("refine",legacySurface?0:1);
    fill("refineSide",q.at("refine")==2?3072:2048);
    fill("holes",1);
    fill("smooth",q.value("denoise",true)?3:0);
    fill("photoColors",true);fill("minFaces",500);
    fill("maxFaces",legacySurface || fresh?2500000:1000000);
    // Around an object photographed by hand lies a room that nobody wants.
    fill("subject",fresh);
    fill("texture",legacySurface?2048:4096);fill("reduceGlare",false);
    // Zero used to mean the largest allowed amount.
    if (q.value("maxFeatures",0)==0) q["maxFeatures"]=8192;
    if (q.at("maxFaces")==0) q["maxFaces"]=2500000;
    return q;
}
inline const std::vector<std::pair<int,const char*>> parameterStages{
    {1,"pairWindow"},{1,"photoSide"},{1,"maxFeatures"},{1,"tableSolver"},{1,"lens"},{1,"matchRatio"},{1,"guided"},
    {2,"sparseLimit"},{2,"sparseViews"},{3,"depthSide"},{3,"depthSources"},{3,"depthRounds"},{4,"denseLimit"},{4,"denseViews"},
    {5,"meshQuality"},{5,"meshCell"},{5,"refine"},{5,"refineSide"},{5,"holes"},{5,"smooth"},{5,"maxFaces"},{5,"photoColors"},{5,"minFaces"},{5,"subject"},
    {6,"texture"},{6,"reduceGlare"}};
// q: complete choices of the user, for instance after upgradeQuality.
inline Json runParameters(const Json& q,Mode mode,size_t count) {
    // Zero: all pairs. Automatically short series compare everything, a turntable only its neighbours.
    const int pairs=q.at("pairMode");
    const size_t automatic=mode==Mode::turntable?2:count<=100?0:mode==Mode::environment?10:5;
    const size_t window=pairs==2?0:pairs==1?q.at("pairNeighbours").get<size_t>():automatic;
    Json result{{"pairWindow",window},{"pairing",2},{"meshQuality",q.value("mesh",4)}};
    for (auto [step,key]:parameterStages) if (!result.contains(key)) result[key]=q.at(key);
    if (mode==Mode::environment) result["subject"]=false;
    return result;
}
// Completed stages of a run that still match the chosen parameters; saved: those of the project, empty without a choice.
inline int usableStages(const Json& run,const Json& saved,const Json& chosen,Mode mode) {
    const int completed=run.value("stage",0);
    if (saved.empty()) return completed;
    const auto wanted=runParameters(chosen,mode,run.at("inputs").size());
    // Older runs may lack the newer parameters.
    auto made=upgradeQuality(run,!run.contains("refine"));
    if (!made.contains("pairWindow")) made["pairWindow"]=5;
    if (!made.contains("meshQuality")) made["meshQuality"]=1;
    for (auto [step,key]:parameterStages) {
        if (step>completed) break;
        if (run.contains("source") && step<5) continue;
        // The automatic choice used to compare neighbours only; keep results made that way.
        if (std::string_view(key)=="pairWindow" && !run.contains("pairing") && saved.value("pairMode",0)==0) continue;
        if (made.at(key)!=wanted.at(key)) return step-1;
    }
    return completed;
}
// Parameters of the stages that are still to be calculated.
inline void updateRun(Json& run,const Json& wanted) {
    for (auto [step,key]:parameterStages)
        if (step>run.at("stage").get<int>() && !(run.contains("source") && step<5)) run[key]=wanted.at(key);
}

// What the user may choose for a stage. Texts are keys of res/strings; numbers have limits, choices have values.
inline Json parameterList(Mode mode) {
    const auto choice=[](int stage,const char* key,const char* title,Json values,Json texts) {
        return Json{{"stage",stage},{"key",key},{"title",title},{"values",values},{"texts",texts}};
    };
    const auto number=[](int stage,const char* key,const char* title,size_t low,size_t high) {
        return Json{{"stage",stage},{"key",key},{"title",title},{"low",low},{"high",high}};
    };
    const auto flag=[](int stage,const char* key,const char* title) { return Json{{"stage",stage},{"key",key},{"title",title}}; };
    const auto pixels=[&](int stage,const char* key,const char* title,Json values) { return choice(stage,key,title,values,"pixels"); };
    Json list=Json::array();
    list.push_back(pixels(1,"photoSide","photo_side",{1200,1600,2400,3200,4800}));
    list.push_back(number(1,"maxFeatures","max_features",500,8192));
    list.push_back(choice(1,"pairMode","pair_selection",{0,1,2},{"pairs_auto","pairs_sequential","pairs_all"}));
    list.push_back(number(1,"pairNeighbours","pair_neighbours",1,100));
    list.back()["only"]={{"key","pairMode"},{"value",1}}; // shown with this choice
    if (mode==Mode::turntable) list.push_back(choice(1,"tableSolver","table_solver",{0,1,2},{"solver_auto","solver_free","solver_fixed"}));
    list.push_back(choice(1,"lens","lens_calibration",{0,1,2},{"no","lens_focal","lens_full"}));
    list.push_back(number(1,"matchRatio","match_ratio",50,95));
    list.push_back(flag(1,"guided","guided_search"));
    list.push_back(number(2,"sparseLimit","max_points",0,100000000));
    list.push_back(number(2,"sparseViews","min_views",2,10));
    list.push_back(pixels(3,"depthSide","photo_side",{800,1200,1600,2400,3200}));
    list.push_back(number(3,"depthSources","depth_sources",2,8));
    list.push_back(number(3,"depthRounds","depth_rounds",1,5));
    list.push_back(number(4,"denseLimit","max_points",0,100000000));
    list.push_back(number(4,"denseViews","min_views",2,8));
    list.push_back(choice(5,"mesh","mesh_method",{4,1,2,3,0},{"mesh_poisson","mesh_adaptive","mesh_relief","mesh_tsdf","fast"}));
    list.push_back(number(5,"meshCell","mesh_cell",50,400));
    list.push_back(number(5,"maxFaces","max_faces",1000,maxMeshFaces));
    list.push_back(choice(5,"refine","photo_refine",{0,1,2},{"no","refine_move","refine_split"}));
    list.push_back(pixels(5,"refineSide","refine_side",{1024,2048,3072,4096}));
    list.push_back(choice(5,"holes","close_holes",{0,1,2},{"no","holes_small","holes_all"}));
    list.push_back(number(5,"smooth","smooth_passes",0,20));
    list.push_back(number(5,"minFaces","min_faces",1,100000000));
    list.push_back(flag(5,"photoColors","photo_colors"));
    if (mode!=Mode::environment) list.push_back(flag(5,"subject","subject_only"));
    list.push_back(pixels(6,"texture","texture_size",{1024,2048,4096,8192}));
    list.push_back(flag(6,"reduceGlare","reduce_glare"));
    return list;
}

// share: part of the progress taken by the matching.
inline void matchStage(const Project& p,const fs::path& run,const Json& cfg,bool masks,const Progress& progress,double share=.65) {
    const bool table=p.mode==Mode::turntable;
    PairOptions pairs{cfg.value("pairWindow",5u),table};
    if (!pairs.window.value()) {
        // Half of a circle on both sides is everything, and the pairs across the seam keep their mark.
        if (table) pairs.window=std::max<size_t>(1,p.views.size()/2);
        else pairs.window.reset();
    }
    const SearchOptions search{cfg.value("maxFeatures",0u),cfg.value("photoSide",0u),cfg.value("matchRatio",84)/100.,cfg.value("guided",true)};
    analyzeSeries(p,pairs,masks,run/"pairs",MatchProfile::thorough,progress.range(0,share),search);
    AlignOptions options;
    options.progress=progress.range(share,1);
    options.guideMasks=masks;
    const int lens=cfg.value("lens",2);
    options.refineFocal=lens==1;options.calibrate=lens==2;
    const int ts=cfg.value("tableSolver",0);
    if (table) options.solver=ts==1?TableSolver::free:ts==2?TableSolver::constrained:TableSolver::hybrid;
    options.deferCloud=true;
    alignProject(p,run/"pairs",run/"poses",options);
    progress(1);
}
inline void sparseStage(const Project& p,const fs::path& run,const Json& cfg,const Progress& progress) {
    buildSparseCloud(p,run/"poses",progress,cfg.value("sparseLimit",0u),cfg.value("sparseViews",2u));
}
inline void denseStage(const Project& p,const fs::path& run,const Json& cfg,bool masks,DensePass pass,const Progress& progress) {
    const StereoOptions stereo{cfg.value("depthSide",1600u),cfg.value("depthSources",8u),cfg.value("depthRounds",2),cfg.value("denseViews",3u)};
    reconstructDense(p,run/"poses",run/"dense",masks,cfg.value("detail",true),false,false,cfg.value("patchmatch",true),cfg.value("shadows",true),
                     pass,progress,pass==DensePass::fusion?cfg.value("denseLimit",0u):0,stereo);
}
inline MeshOptions meshOptions(const Json& cfg,bool masks) {
    MeshOptions surface;
    const int mq=cfg.value("meshQuality",1);
    surface.adaptive=mq==1 || mq==2;
    surface.relief=mq==2;
    surface.tsdf=mq==3;
    surface.poisson=mq==4;
    surface.subject=surface.poisson && !masks && cfg.value("subject",false);
    const int fine=cfg.value("meshDetail",1);
    surface.coarseness=cfg.contains("meshCell")?cfg.at("meshCell").get<double>()/100:fine==0?1.8:fine==2?.7:1;
    surface.refine=cfg.value("refine",0);
    surface.holes=cfg.value("holes",1);
    const auto limit=cfg.value("maxFaces",size_t(0));
    if (mq==4 || limit) surface.maxFaces=limit?std::min(limit,maxMeshFaces):2500000;
    surface.refineSide=cfg.value("refineSide",0u);
    surface.smooth=cfg.value("smooth",3);
    surface.denoise=surface.smooth>0 && cfg.value("denoise",true);
    surface.photoColors=cfg.value("photoColors",true);
    surface.minFaces=std::max<size_t>(1,cfg.value("minFaces",500u));
    return surface;
}
}
