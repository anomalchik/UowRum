#include "models.hpp"
#include <uowrum/segment.hpp>
#include "dialogs.hpp"
#include "poses.hpp"
#include <uowrum/io.hpp>
#include <uowrum/preview.hpp>
#include <uowrum/pair_report.hpp>
#include <uowrum/sfm.hpp>
#include <uowrum/depth.hpp>
#include <uowrum/mesh.hpp>
#include <atomic>
#include <chrono>
#include <future>
#include <iostream>
#include <cstring>
#ifdef _WIN32
#include <windows.h>
#include <commdlg.h>
#include <dwmapi.h>
#endif
namespace {
using namespace ur;
using namespace desktop;
using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;
using Model=std::shared_ptr<PreviewMesh>;

struct ViewState {
    uint32_t w,h;
    float yaw,pitch,zoom;
    int mode;
    float dx,dy;
    bool vsync;
    bool operator==(const ViewState&) const=default;
};
Frame render(Model mesh,ViewState s) {
    auto start=Clock::now();
    // Every edit creates a new object, so its identity tells whether the mesh has changed.
    static std::weak_ptr<PreviewMesh> previous;
    static uint64_t stamp=0;
    if (previous.lock()!=mesh) {previous=mesh;++stamp;}
    auto pixels=renderPreview(*mesh,s.w,s.h,s.yaw,s.pitch,s.zoom,s.mode==1,s.mode==2,s.dx,s.dy,stamp);
    auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-start).count();
#ifdef _WIN32
    if (s.vsync) DwmFlush();
#endif
    return {s.w,s.h,std::move(pixels),ms};
}
Model demo() {
    auto mesh=std::make_shared<PreviewMesh>();
    // A torus with alternating bands makes both shading and orientation visible.
    constexpr int n=96,m=36;
    for (int i=0;i<n;++i) for (int j=0;j<m;++j) {
        float u=i*6.2831853f/n,v=j*6.2831853f/m,r=.64f+.24f*std::cos(v);
        mesh->vertices.push_back({r*std::cos(u),r*std::sin(u),.24f*std::sin(v),
                                  i%24<3?0x96daffu:0xbdd055u});
        auto id=[](int a,int b){return uint32_t(a%n*m+b%m);};
        auto a=id(i,j),b=id(i+1,j),c=id(i+1,j+1),d=id(i,j+1);
        mesh->triangles.push_back({a,b,c}); mesh->triangles.push_back({a,c,d});
    }
    return mesh;
}
// Publish step and fraction together so a new segment never inherits the previous fill.
struct StageProgress {
    struct State { int step,permille; };
    std::atomic<State> state{State{}};
    void operator=(int step) { state.store({step,0}); }
    Progress work(int step) {
        return {[this,step](double value){
            // Reserve the last few percent for writing and verifying the checkpoint.
            State next{step,int(value*970)};
            auto current=state.load();
            while (current.step==step && current.permille<next.permille &&
                   !state.compare_exchange_weak(current,next)) {}
        }};
    }
};
fs::path surfaceFrom(Document& job,Images p,fs::path poses,fs::path dense,fs::path run,std::vector<bool> excluded,int goal,
                     StageProgress& stage,std::atomic<bool>& cancel) {
    job.inherit(run);
    if (job.managed() && job.runs.back().contains("source")) {
        job.store.restore("depth",utf8(dense.lexically_relative(job.work()))+"/");
        if (job.runs.back().at("stage")==5) job.store.restore("models",utf8(run.filename())+"/");
    }
    // A positive stage lets the UI start reading the restored preview.
    const auto& cfg=job.runs.back();
    stage=cfg.at("stage")<5?5:6;
    MeshOptions surface;
    surface.excluded=std::move(excluded);
    const int mq=cfg.value("meshQuality",1);
    surface.adaptive=mq==1 || mq==2;
    surface.relief=mq==2;
    surface.tsdf=mq==3;
    surface.poisson=mq==4;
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
    surface.progress=stage.work(5);
    if (cfg.at("stage")<5) {
        reconstructMesh(*p,poses,dense,run/"mesh",surface);
        job.checkpoint(5,p,run);
    }
    if (cancel) return {};
    if (goal==5) return run;
    stage=6;
    const size_t texSize=cfg.value("texture",2048);
    textureMesh(*p,poses,dense,run/"mesh",run/"export",texSize,stage.work(6),cfg.value("reduceGlare",false));
    job.checkpoint(6,p,run);
    job.trimScratch(run/"export/model.glb");
    return run;
}
fs::path reconstructProject(Document& job,Images p,fs::path run,int pause,StageProgress& stage,std::atomic<bool>& cancel) {
    const auto& cfg=job.runs.back();
    const auto completed=cfg.at("stage").get<int>();
    if (!completed) {
        if (!fs::create_directory(run)) throw std::runtime_error("Cannot create result folder");
        saveProject(*p,run/"input");
    } else {
        job.inherit(run);
        if (job.managed()) {
            auto prefix=utf8(run.filename())+"/";
            if (completed==2 || completed==3) job.store.restore("sparse",prefix);
            if (completed>=3) job.store.restore("depth",prefix);
            if (completed==4) job.store.restore("dense",prefix);
            if (completed==5) job.store.restore("models",prefix);
        }
        stage=completed+1;
    }
    const bool masks=std::ranges::all_of(p->views,[](auto& v){return bool(v.mask);});
    if (!masks && std::ranges::any_of(p->views,[](auto& v){return bool(v.mask);}))
        throw std::runtime_error("Incomplete set of masks");
    const bool table=p->mode==Mode::turntable;
    if (completed<1) {
        stage=1;
        PairOptions pairs{cfg.value("pairWindow",5u),table};
        const bool exhaustive=cfg.value("pairWindow",5)==0;
        if (exhaustive) pairs.window.reset();
        const SearchOptions search{cfg.value("maxFeatures",0u),cfg.value("photoSide",0u),cfg.value("matchRatio",84)/100.,cfg.value("guided",true)};
        analyzeSeries(*p,pairs,masks,run/"pairs",MatchProfile::thorough,stage.work(1).range(0,.65),search);
        AlignOptions options;
        options.progress=stage.work(1).range(.65,1);
        options.guideMasks=masks;
        const int lens=cfg.value("lens",2);
        options.refineFocal=lens==1;options.calibrate=lens==2;
        const int ts=cfg.value("tableSolver",0);
        if (table) options.solver=ts==1?TableSolver::free:ts==2?TableSolver::constrained:TableSolver::hybrid;
        options.deferCloud=true;
        alignProject(*p,run/"pairs",run/"poses",options);
        stage.work(1)(1);
        job.checkpoint(1,p,run);
    }
    if (cancel) return {};
    if (pause==1) return run;
    if (completed<2) {
        stage=2;
        buildSparseCloud(*p,run/"poses",stage.work(2),cfg.value("sparseLimit",0u),cfg.value("sparseViews",2u));
        job.checkpoint(2,p,run);
    }
    if (cancel) return {};
    if (pause==2) return run;
    const bool detail=cfg.value("detail",true);
    const bool patchmatch=cfg.value("patchmatch",true);
    const bool shadows=cfg.value("shadows",true);
    const StereoOptions stereo{cfg.value("depthSide",1600u),cfg.value("depthSources",8u),cfg.value("depthRounds",2),cfg.value("denseViews",3u)};
    if (completed<3) {
        stage=3;
        reconstructDense(*p,run/"poses",run/"dense",masks,detail,false,false,patchmatch,shadows,DensePass::maps,stage.work(3),0,stereo);
        job.checkpoint(3,p,run);
    }
    if (cancel) return {};
    if (pause==3) return run;
    if (completed<4) {
        stage=4;
        reconstructDense(*p,run/"poses",run/"dense",masks,detail,false,false,patchmatch,shadows,
                         DensePass::fusion,stage.work(4),cfg.value("denseLimit",0u),stereo);
        job.checkpoint(4,p,run);
    }
    if (cancel) return {};
    if (pause==4) return run;
    return surfaceFrom(job,p,run/"poses",run/"dense",run,{},pause,stage,cancel);
}
template<class T> bool ready(std::future<T>& job) {
    return job.valid() && job.wait_for(0ms)==std::future_status::ready;
}
}
#ifdef _WIN32
int wmain(int argc,wchar_t** argv) try {
#else
int main(int argc,char** argv) try {
#endif
#ifdef _WIN32
    CoInitializeEx(nullptr,COINIT_APARTMENTTHREADED);
#endif
    auto ui=Viewer::create();
    Document doc,job;
    Workspace workspace(*ui);
    Registration registration;
    Layers layers{*ui};
    Model cloud;
    fs::path pendingFile;
    Images runInput;
    int targetStep=1;
    bool fromCloud=false;
    Model model,original;
    std::vector<unsigned> selectedFaces;
    std::optional<Placement> preview;
    int baseAxis=2;
    bool flipped=false;
    std::map<size_t,std::vector<std::optional<fs::path>>> maskHistory;
    Images project;
    fs::path directory,snapshot,output;
    StageProgress stage;
    std::atomic<bool> cancel{};
    bool meshQueued=false,openingFile=false;
    std::future<fs::path> build;
    std::atomic<int> savedPercent{};
    std::future<Document> saving;
    std::atomic<int> openedPercent{};
    std::future<std::pair<Document,Registration>> opening;
    bool interactiveOpen=false;
    std::atomic<int> maskedPercent{};
    std::future<Project> masking;
    std::atomic<int> fetchedPercent{};
    std::future<void> fetching;
    // Generated masks are shown for review before they replace the current ones.
    struct MaskReview { Images before; std::vector<bool> excluded; fs::path folder; };
    std::optional<MaskReview> maskReview;
    std::future<Model> loading;
    std::future<Frame> frame;
    std::optional<ViewState> last;
    size_t index=0,generation=0,rendering=0;
    bool failed=false,automate=false;
    int rotations=0;
    int shown=0;
    auto error=[&](const std::exception& e) {
        ui->set_message(e.what()); std::cerr<<e.what()<<'\n';
        if (!snapshot.empty()) { failed=true; slint::quit_event_loop(); }
    };
    auto showModel=[&] {
        if (ui->get_photo()) ui->invoke_reset_view();
        ui->set_photo(false);ui->set_group(-1);last.reset();++generation;
        if (ui->get_camera_scene()) {
            ui->set_model_info(Text(tr(S::cameras_info,registration.cams.size())));
            ui->set_selected_count(0);ui->set_removed(0);ui->set_meshable(false);
            return;
        }
        if (cloud && layers.active>=0) {
            auto& layer=layers.items[layers.active];
            auto& e=layer.edits;
            ui->set_selected_count(e.marked);ui->set_removed(e.removed);
            ui->set_meshable(bool(layer.input));
            auto n=std::to_string(cloud->vertices.size()-e.removed),s=std::to_string(e.marked),r=std::to_string(e.removed);
            ui->set_model_info(Text(tr(S::cloud_info,n,s,r)));
            ui->set_fields(std::make_shared<Rows<Field>>(std::vector<Field>{
                {tr(S::cloud),Text(layer.label())},{tr(S::points),Text(n)},{tr(S::selected),Text(s)},{tr(S::removed),Text(r)}}));
            return;
        }
        ui->set_selected_count(int(selectedFaces.size()));ui->set_removed(0);ui->set_meshable(false);
        const auto n=std::to_string(model->vertices.size()),m=std::to_string(model->triangles.size());
        ui->set_model_info(Text(tr(S::mesh_info,n,m,selectedFaces.size())));
        ui->set_fields(std::make_shared<Rows<Field>>(std::vector<Field>{
            {tr(S::vertices),Text(n)},{tr(S::faces),Text(m)},{tr(S::scale),tr(S::scale_relative)}}));
    };
    auto refreshMesh=[&]{
        auto& layer=layers.items.at(layers.active);
        auto placement=preview.value_or(layer.placement);
        model=std::make_shared<PreviewMesh>(*original);
        if (placement.largest) model->triangles=largestComponent(*original);
        for (auto& p:model->vertices) {
            auto q=placement.rotate(xyz(p));
            p={float(q[0]),float(q[1]),float(q[2]),p.rgb};
        }
        if (!selectedFaces.empty()) {
            model->side=0;
            for (auto i:selectedFaces) for (auto j:model->triangles.at(i)) model->vertices[j].rgb=0x189fff;
        }
        layer.count=model->triangles.size();layers.refresh();
        showModel();
    };
    auto showCameras=[&]{
        if (registration.cams.empty()) return;
        original.reset();cloud.reset();preview.reset();selectedFaces.clear();
        layers.active=-1;layers.refresh();
        model=registration.cameraScene();
        ui->set_pending_base(false);ui->set_camera_scene(true);ui->set_has_model(true);
        ui->set_has_faces(false);ui->set_tool(0);ui->set_mode(2);ui->invoke_reset_view();showModel();
        // A single-height turntable orbit is often edge-on in the seed camera frame.
        ui->set_yaw(.25f);ui->set_pitch(-.84f);
    };
    auto setModel=[&](Model m) {
        ui->set_camera_scene(false);
        selectedFaces.clear();preview.reset();original.reset();
        ui->set_pending_base(false);
        ui->set_tool(0);
        cloud.reset();
        float sparseZoom=1;
        if (m->triangles.empty()) {
            cloud=m;
            if (layers.items.at(layers.active).file==registration.poses/"sparse.ply")
                sparseZoom=registration.frameSparse(*cloud);
            model=layers.items.at(layers.active).edits.preview(*cloud);
        } else {
            original=model=std::move(m);
            if (layers.active>=0) refreshMesh();
        }
        ui->set_has_model(true); ui->set_has_faces(!model->triangles.empty());
        ui->set_mode(model->triangles.empty()?2:0);
        ui->invoke_reset_view(); showModel();
        if (model->side) ui->set_pitch(3.14159265f);
        if (cloud && layers.active>=0 && layers.items[layers.active].file==registration.poses/"sparse.ply") {
            double radius=cloud->radius;
            for (auto& c:registration.cams) {
                auto r=c.at("R").get<std::array<double,9>>();
                auto t=c.at("t").get<std::array<double,3>>();
                double sum=0;
                for (int k=0;k<3;++k) {
                    double d=cloud->center[k]+t[0]*r[k]+t[1]*r[k+3]+t[2]*r[k+6];sum+=d*d;
                }
                radius=std::max(radius,std::sqrt(sum));
            }
            ui->set_zoom(float(std::max(.25,sparseZoom*cloud->radius/radius)));
            if (!registration.cams.empty()) {ui->set_yaw(.25f);ui->set_pitch(-.84f);}
        }
    };
    auto browse=[&](int dir) {
        if (!dir && model) {showModel();return;}
        if (!project || project->views.empty()) return;
        auto n=project->views.size();
        if (dir==1 || dir==-1) index=(index+(dir==1?1:n-1))%n;
        ui->set_tool(0);ui->set_photo(true); ++generation;ui->invoke_reset_view();
        workspace.select(int(index));
        ui->set_frame({});
        ui->set_performance("");
    };
    auto parseLimit=[](const Text& raw,size_t fallback=0) -> size_t {
        std::string digits;
        for (char c:str(raw)) if (c>='0' && c<='9') digits.push_back(c);
        if (digits.empty()) return fallback;
        try {return size_t(std::stoull(digits));} catch (...) {return fallback;}
    };
    static const std::vector<int> photoSides{1200,1600,2400,3200,4800},depthSides{800,1200,1600,2400,3200},
        refineSides{1024,2048,3072,4096},textureSides{1024,2048,4096,8192},meshMethods{4,1,2,3,0};
    // Values of projects made before a parameter existed.
    auto upgrade=[](Json q,bool legacySurface) -> Json {
        const auto fill=[&](const char* key,Json value) {if (!q.contains(key)) q[key]=std::move(value);};
        fill("photoSide",2400);fill("pairMode",0);fill("tableSolver",0);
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
        fill("maxFaces",legacySurface?2500000:1000000);
        fill("texture",legacySurface?2048:4096);fill("reduceGlare",false);
        // Zero used to mean the largest allowed amount.
        if (q.value("maxFeatures",0)==0) q["maxFeatures"]=8192;
        if (q.at("maxFaces")==0) q["maxFaces"]=2500000;
        return q;
    };
    auto readQuality=[&]() -> Json {
        const auto number=[&](const Text& text,size_t low,size_t high,size_t fallback) {
            return std::clamp(parseLimit(text,fallback),low,high);
        };
        const auto item=[](const std::vector<int>& values,int index) {return values[std::clamp(index,0,int(values.size())-1)];};
        return {{"photoSide",item(photoSides,ui->get_q_photo_side())},{"maxFeatures",number(ui->get_q_max_features(),500,8192,8192)},
                {"pairMode",ui->get_q_pair_mode()},{"tableSolver",ui->get_q_table_solver()},{"lens",ui->get_q_lens()},
                {"matchRatio",number(ui->get_q_match_ratio(),50,95,84)},{"guided",ui->get_q_guided()},
                {"sparseLimit",parseLimit(ui->get_q_sparse_limit(),0)},{"sparseViews",number(ui->get_q_sparse_views(),2,10,2)},
                {"depthSide",item(depthSides,ui->get_q_depth_side())},{"depthSources",number(ui->get_q_depth_sources(),2,8,8)},
                {"depthRounds",number(ui->get_q_depth_rounds(),1,5,2)},
                {"denseLimit",parseLimit(ui->get_q_dense_limit(),0)},{"denseViews",number(ui->get_q_dense_views(),2,8,3)},
                {"mesh",item(meshMethods,ui->get_q_mesh())},{"meshCell",number(ui->get_q_mesh_cell(),50,400,100)},
                {"refine",ui->get_q_refine()},{"refineSide",item(refineSides,ui->get_q_refine_side())},
                {"holes",ui->get_q_holes()},{"smooth",number(ui->get_q_smooth(),0,20,3)},
                {"maxFaces",number(ui->get_q_max_faces(),1000,maxMeshFaces,1000000)},
                {"minFaces",std::max<size_t>(1,parseLimit(ui->get_q_min_faces(),500))},{"photoColors",ui->get_q_photo_colors()},
                {"texture",item(textureSides,ui->get_q_texture())},{"reduceGlare",ui->get_q_reduce_glare()}};
    };
    auto applyQuality=[&](const Json& saved) {
        // Projects saved before these options existed keep their finished surfaces.
        const auto q=upgrade(saved,saved.contains("mesh") && !saved.contains("refine"));
        const auto number=[&](const char* key) {return Text(std::to_string(q.at(key).get<size_t>()));};
        const auto position=[&](const std::vector<int>& values,const char* key) {
            const int value=q.at(key);
            return int(std::ranges::min_element(values,{},[&](int v){return std::abs(v-value);})-values.begin());
        };
        ui->set_q_photo_side(position(photoSides,"photoSide"));ui->set_q_max_features(number("maxFeatures"));
        ui->set_q_pair_mode(q.at("pairMode"));ui->set_q_table_solver(q.at("tableSolver"));ui->set_q_lens(q.at("lens"));
        ui->set_q_match_ratio(number("matchRatio"));ui->set_q_guided(q.at("guided"));
        ui->set_q_sparse_limit(number("sparseLimit"));ui->set_q_sparse_views(number("sparseViews"));
        ui->set_q_depth_side(position(depthSides,"depthSide"));ui->set_q_depth_sources(number("depthSources"));
        ui->set_q_depth_rounds(number("depthRounds"));
        ui->set_q_dense_limit(number("denseLimit"));ui->set_q_dense_views(number("denseViews"));
        const auto method=std::ranges::find(meshMethods,q.value("mesh",4));
        ui->set_q_mesh(method==meshMethods.end()?0:int(method-meshMethods.begin()));
        ui->set_q_mesh_cell(number("meshCell"));ui->set_q_refine(q.at("refine"));
        ui->set_q_refine_side(position(refineSides,"refineSide"));ui->set_q_holes(q.at("holes"));
        ui->set_q_smooth(number("smooth"));ui->set_q_max_faces(number("maxFaces"));ui->set_q_min_faces(number("minFaces"));
        ui->set_q_photo_colors(q.at("photoColors"));
        ui->set_q_texture(position(textureSides,"texture"));ui->set_q_reduce_glare(q.at("reduceGlare"));
    };
    static const std::vector<std::pair<int,const char*>> parameterStages{
        {1,"pairWindow"},{1,"photoSide"},{1,"maxFeatures"},{1,"tableSolver"},{1,"lens"},{1,"matchRatio"},{1,"guided"},
        {2,"sparseLimit"},{2,"sparseViews"},{3,"depthSide"},{3,"depthSources"},{3,"depthRounds"},{4,"denseLimit"},{4,"denseViews"},
        {5,"meshQuality"},{5,"meshCell"},{5,"refine"},{5,"refineSide"},{5,"holes"},{5,"smooth"},{5,"maxFaces"},{5,"photoColors"},{5,"minFaces"},
        {6,"texture"},{6,"reduceGlare"}};
    auto runParameters=[&](const Json& q,size_t count) -> Json {
        const int pairs=q.at("pairMode");
        int window=2;
        if (project->mode==Mode::object) window=pairs==2?0:pairs==1?5:count<=100?0:5;
        else if (project->mode==Mode::environment) window=pairs==2?0:pairs==1?20:count<=100?0:10;
        Json result{{"pairWindow",window},{"pairing",2},{"meshQuality",q.at("mesh")}};
        for (auto [step,key]:parameterStages) if (!result.contains(key)) result[key]=q.at(key);
        return result;
    };
    // Completed stages of a run that still match the chosen parameters.
    auto usable=[&](const Json& run) -> int {
        const int completed=run.value("stage",0);
        if (doc.quality.empty()) return completed;
        const auto wanted=runParameters(readQuality(),run.at("inputs").size());
        // Older runs may lack the newer parameters.
        auto made=upgrade(run,!run.contains("refine"));
        if (!made.contains("pairWindow")) made["pairWindow"]=5;
        if (!made.contains("meshQuality")) made["meshQuality"]=1;
        for (auto [step,key]:parameterStages) {
            if (step>completed) break;
            if (run.contains("source") && step<5) continue;
            // The automatic choice used to compare neighbours only; keep results made that way.
            if (std::string_view(key)=="pairWindow" && !run.contains("pairing") && doc.quality.value("pairMode",0)==0) continue;
            if (made.at(key)!=wanted.at(key)) return step-1;
        }
        return completed;
    };
    auto updateRun=[&](Json& run,const Json& wanted) {
        for (auto [step,key]:parameterStages)
            if (step>run.at("stage").get<int>() && !(run.contains("source") && step<5)) run[key]=wanted.at(key);
    };
    bool refreshSteps=false;
    ui->on_quality_ok([&]{
        doc.quality=readQuality();
        applyQuality(doc.quality);
        refreshSteps=true;
    });
    ui->on_quality_cancel([&]{
        applyQuality(doc.quality);
    });
    auto modeTitle=[&]{
        return project->mode==Mode::turntable?S::mode_table:project->mode==Mode::environment?S::mode_scene:S::mode_object;
    };
    auto install=[&](Document next,Registration poses) {
        shown=0;
        ui->set_goal(1);ui->set_completed(0);ui->set_stopped_step(0);refreshSteps=true;
        maskHistory.clear();
        ui->set_camera_scene(false);
        doc=std::move(next);project=doc.photos;
        ui->set_project_mode(project->mode==Mode::turntable?1:project->mode==Mode::environment?2:0);
        applyQuality(doc.quality);
        ++generation;ui->set_frame({});ui->set_photo(false);ui->set_tool(0);ui->set_performance("");
        ui->set_pending_base(false);preview.reset();selectedFaces.clear();
        workspace.reset(project,doc.disabled);
        directory=doc.work();
        original.reset();cloud.reset();model.reset();ui->set_has_model(false);ui->set_has_faces(false);
        layers.items=std::move(doc.layers);layers.active=-1;layers.refresh();
        ui->set_model_info("");
        index=0;
        ui->set_has_project(true);ui->set_message(tr(S::project_opened));
        ui->set_name(doc.draft()?Text(tr(S::untitled)):Text(utf8(doc.name())));
        if (project->views.empty()) {
            ui->set_model_info(tr(modeTitle()));
            ui->set_message(tr(S::add_data_hint));
        }
        registration=std::move(poses);
        registration.apply(*ui,workspace);
        browse(2);
        if (!doc.runs.empty() && doc.runs.back().at("stage")==1) showCameras();
    };
    auto open=[&](fs::path path,bool interactive=false,bool restoreLayer=false) {
        if (path.empty() || build.valid() || loading.valid() || opening.valid() || saving.valid()) return;
        try {
            path=fs::absolute(path);
            if (fs::is_directory(path)) path/=fs::exists(path/"project.json")?"project.json":"mesh.ply";
            if (isProjectFile(path) || isPackedProject(path) || path.filename()=="project.json") {
                openedPercent=0;cancel=false;interactiveOpen=interactive;
                opening=std::async(std::launch::async,[path,&openedPercent,&cancel] {
                    Document next;
                    const Progress progress{[&](double fraction) {
                        if (cancel) throw std::runtime_error(tr(S::opening_cancelled));
                        openedPercent=int(fraction*98);
                    }};
                    if (isPackedProject(path)) {
                        const auto file=openPacked(path,progress.range(0,.5));
                        next.load(file,progress.range(.5,1));
                    } else next.load(path,progress);
                    if (!next.managed()) next.layers=Layers::discover(next.location,next.photos);
                    Registration poses;
                    poses.readProject(next);
                    return std::pair{std::move(next),std::move(poses)};
                });
                ui->set_busy(true);ui->set_cancellable(true);
                ui->set_message(tr(S::opening_project));
                return;
            } else {
                if (path.extension()==".json") throw std::runtime_error(tr(S::err_choose_project));
                ui->set_message(tr(S::reading_model)); ui->set_busy(true);
                openingFile=true;
                pendingFile=path;
                loading=std::async(std::launch::async,[path,restoreLayer,&doc]{
                    if (restoreLayer) doc.prepare(path);
                    return std::make_shared<PreviewMesh>(
                    path.extension()==".glb"?Glb(path).load():loadPreview(path,true));});
            }
            if (!project) ui->set_name(Text(utf8(path.parent_path().filename()/path.filename())));
        } catch (const std::exception& e) {
            if (interactive) throw;
            error(e);
        }
    };
    auto save=[&](fs::path dest) {
        if (!project) throw std::runtime_error(tr(S::err_need_project));
        Document next=doc;
        next.photos=project;next.disabled=workspace.excluded();
        // Selection and undo stacks belong to the viewer and can be very large.
        for (const auto& layer:layers.items) {
            Layer item{layer.file,layer.poses,layer.dense,layer.input};
            item.id=layer.id;item.count=layer.count;item.placement=layer.placement;
            item.edits.removed=layer.edits.removed;
            item.edits.revision=layer.edits.revision;
            if (item.edits.removed) item.edits.erased=layer.edits.erased;
            next.layers.push_back(std::move(item));
        }
        savedPercent=0;
        saving=std::async(std::launch::async,[next=std::move(next),current=doc,dest=fs::absolute(dest),&savedPercent]() mutable {
            const Progress progress{[&](double p){savedPercent=int(p*100);}};
            if (isPackedProject(dest)) {
                // A copy to hand over; the work goes on in the project itself.
                TempFolder folder;
                auto manifest=folder.dir/dest.stem();
                manifest+=".uow";
                next.save(manifest,progress.range(0,.6));
                packProject(manifest,dest,progress.range(.6,1));
                return std::move(current);
            }
            next.save(dest,progress);
            next.layers.clear();
            return std::move(next);
        });
        ui->set_busy(true);ui->set_message(tr(S::save_preparing));
    };
    auto snapshotJob=[&]{
        job=doc;job.layers=layers.items;job.photos=project;job.disabled=workspace.excluded();
    };
    auto start=[&](int pause) {
        if (!project || build.valid() || loading.valid() || saving.valid() || opening.valid()) return;
        auto selected=workspace.selected();
        if (selected->views.size()<3 || ui->get_checked()!=int(project->views.size())) {
            error(std::runtime_error(tr(S::err_three_shots)));return;
        }
        const auto count=std::ranges::count_if(selected->views,[](const View& v){return bool(v.mask);});
        if (count && size_t(count)!=selected->views.size()) {
            ui->set_stopped_step(1);
            error(std::runtime_error(tr(S::err_partial_masks)));return;
        }
        stage=1;
        targetStep=pause;fromCloud=false;runInput=selected;
        openingFile=false;
        cancel=false; meshQueued=false;
        ui->set_busy(true);
        output=directory/("run-"+std::to_string(Clock::now().time_since_epoch().count()));
        snapshotJob();
        auto inputs=job.ids(selected);
        const auto q=readQuality();
        const auto wanted=runParameters(q,inputs.size());
        bool resume=false;
        int parent=-1,kept=0;
        if ((doc.managed() || doc.draft()) && !job.runs.empty()) {
            for (int i=int(job.runs.size())-1;i>=0;--i) {
                const auto& prev=job.runs[i];
                if (prev.contains("source") || prev.value("revision",0u)!=doc.revision || prev.at("inputs")!=inputs) continue;
                const int steps=usable(prev);
                const bool whole=steps==prev.at("stage").get<int>();
                // A fork repeats fusion: its cloud layer stays with the parent.
                const int value=whole?steps:std::min(steps,3);
                if (value<=0 || value>=pause || (!whole && prev.contains("parent"))) continue;
                if (value>kept || (value==kept && whole && !resume)) {parent=i;kept=value;resume=whole;}
            }
        }
        if (resume) {
            auto found=job.runs[parent];
            job.runs.erase(job.runs.begin()+parent);
            job.runs.push_back(std::move(found));
            output=local(directory,job.runs.back().at("id"));
        } else {
            Json run{{"id",utf8(output.filename())},{"pipeline",2},{"stage",0},{"inputs",inputs},
                {"revision",doc.revision},{"masks",count>0}};
            updateRun(run,wanted);
            if (parent>=0) {run["stage"]=kept;run["parent"]=job.runs[parent].at("id");}
            job.runs.push_back(std::move(run));
            doc.quality=q;
        }
        updateRun(job.runs.back(),wanted);
        const int completed=job.runs.back().value("stage",0);
        // Negative while restoring: do not preview files still being extracted.
        stage=completed?-(completed+1):1;
        ui->set_completed(completed);ui->set_stopped_step(0);
        build=std::async(std::launch::async,reconstructProject,std::ref(job),selected,output,pause,std::ref(stage),std::ref(cancel));
    };
    ui->on_pick_layer([&](int i) {
        if (i<0 || size_t(i)>=layers.items.size() || ui->get_busy()) return;
        if (i==layers.active && model) showModel();
        else open(layers.items[i].file,false,true);
    });
    auto orient=[&](int i,bool flip){
        constexpr float halfPi=1.5707963268f;
        ui->set_yaw(i==0?(flip?-halfPi:halfPi):i==2 && !flip?2*halfPi:0);
        ui->set_pitch(i==1?(flip?halfPi:-halfPi):0);
    };
    ui->on_axis([&](int i){
        Projection p(ui->get_yaw(),ui->get_pitch());
        orient(i,p.z[i]<-.999f);
    });
    ui->on_cube_click([&](float x,float y){
        auto faces=ui->get_faces();
        for (size_t i=0;i<faces->row_count();++i) {
            auto f=*faces->row_data(i);
            float a=x-f.x,b=y-f.y,d=std::abs(f.ux*f.vy-f.uy*f.vx);
            if (std::abs(a*f.vy-b*f.vx)<=d && std::abs(b*f.ux-a*f.uy)<=d) {
                orient(f.axis,f.sign<0);break;
            }
        }
    });
    auto change=[&](auto fn){
        if (!cloud || layers.active<0 || ui->get_busy() || ui->get_photo()) return;
        auto& e=layers.items[layers.active].edits;
        const auto removed=e.removed;
        fn(e);
        if (removed!=e.removed) {
            e.revision=e.removed?serial():"";
            refreshSteps=true;
        }
        model=e.preview(*cloud);layers.refresh();showModel();
    };
    auto replaceMask=[&](std::optional<fs::path> file){
        auto state=workspace.excluded();
        auto updated=std::make_shared<Project>(*project);
        updated->views[index].mask=file;
        project=doc.photos=updated;++doc.revision;refreshSteps=true;
        workspace.reset(project,state);workspace.select(int(index));registration.restore(*ui,workspace,doc);
        ui->set_masks(true);++generation;
        ui->set_message(tr(S::mask_changed));
    };
    auto selectRegion=[&](float x,float y,float a,float b,const Lasso* polygon){
        if (saving.valid() || opening.valid()) return;
        if (ui->get_photo() && project && ui->get_tool()>=4) {
            try {
                auto v=project->views[index];
                const auto o=v.orientation();
                auto [w,h]=o.displaySize();
                float scale=ui->get_zoom()*std::min(ui->get_view_width()/w,ui->get_view_height()/h);
                auto col=[&](float u){return std::clamp(int((u-ui->get_view_width()/2)/scale+w*.5f),0,int(w));};
                auto row=[&](float u){return std::clamp(int((u-ui->get_view_height()/2)/scale+h*.5f),0,int(h));};
                int left=col(std::min(x,a)),right=col(std::max(x,a)),top=row(std::min(y,b)),bottom=row(std::max(y,b));
                if (left==right || top==bottom) return;
                auto pixels=v.mask?loadMask(v):std::vector<uint8_t>(size_t(w)*h,255);
                for(int j=top;j<bottom;++j) for(int i=left;i<right;++i) {
                    auto p=o.toRaw({double(i),double(j)});
                    pixels[size_t(p.y)*v.size.width+size_t(p.x)]=ui->get_tool()==4?0:255;
                }
                auto file=doc.store.work()/("mask-"+serial()+".png");
                writePng(file,v.size,pixels,1);
                maskHistory[index].push_back(v.mask);replaceMask(file);
            } catch (const std::exception& e){error(e);}
            return;
        }
        if (original && layers.active>=0 && !preview) {
            Projection p(ui->get_yaw(),ui->get_pitch());
            float w=ui->get_view_width(),h=ui->get_view_height(),s=.47f*std::min(w,h)*ui->get_zoom();
            float rx=std::max(1.f,std::abs(a-x)*.5f),ry=std::max(1.f,std::abs(b-y)*.5f);
            const int operation=ui->get_selection_op();
            const bool ellipse=ui->get_tool()==2;
            const float dx=ui->get_dx(),dy=ui->get_dy();
            auto previous=std::move(selectedFaces);
            selectedFaces.clear();
            auto next=previous.begin();
            for (unsigned i=0;i<model->triangles.size();++i) {
                float u=(w-x-a)/2,v=(h-y-b)/2;
                for (auto j:model->triangles[i]) {
                    auto q=xyz(model->vertices[j]);
                    for (int k=0;k<3;++k) {u+=float(q[k])*p.x[k]*s/3;v+=float(q[k])*p.y[k]*s/3;}
                }
                bool inside=polygon?polygon->contains(u+dx,v+dy):
                    ellipse?u*u/(rx*rx)+v*v/(ry*ry)<=1:std::abs(u)<=rx && std::abs(v)<=ry;
                bool wasSelected=next!=previous.end() && *next==i;
                if (wasSelected) ++next;
                if (combineSelection(operation,wasSelected,inside)) selectedFaces.push_back(i);
            }
            refreshMesh();return;
        }
        change([&](Edits& e){e.select(*cloud,*ui,x,y,a,b,polygon);});
    };
    ui->on_region([&](float x,float y,float a,float b){selectRegion(x,y,a,b,nullptr);});
    std::vector<StrokeEdge> contour;
    auto edges=std::make_shared<Rows<StrokeEdge>>();
    float penX{},penY{};
    ui->on_trace([&](int phase,float x,float y){
        if (phase==0) {
            contour.clear();penX=x;penY=y;
            edges=std::make_shared<Rows<StrokeEdge>>();
            ui->set_stroke_edges(edges);
            return;
        }
        if (std::hypot(x-penX,y-penY)>=2 || (phase==2 && (x!=penX || y!=penY))) {
            contour.push_back({penX,penY,x,y});
            edges->push_back(contour.back());
            penX=x;penY=y;
        }
        if (phase!=2 || contour.size()<2) return;
        auto first=contour.front();
        contour.push_back({x,y,first.x0,first.y0});
        // A click or a straight drag should preserve the previous selection.
        if (std::ranges::none_of(contour,[&](auto e){
            return std::abs((e.x1-first.x0)*(first.y1-first.y0)-(e.y1-first.y0)*(first.x1-first.x0))>0.5f;
        })) return;
        Lasso polygon(contour,ui->get_view_height());
        selectRegion(0,0,0,0,&polygon);
    });
    ui->on_edit([&](int action){
        if (original && layers.active>=0 && action==0) {
            selectedFaces.clear();preview.reset();ui->set_pending_base(false);refreshMesh();return;
        }
        change([&](Edits& e){
            e.change(action);
            if (action==1 && e.marked) ui->set_message(tr(S::err_all_points));
        });
    });
    auto meshFrom=[&](Layer& source,int goal,int resumeIndex,int parent=-1){
        if (ui->get_busy()) return;
        if (!source.input) return;
        if (doc.managed() || doc.draft()) for (const auto& run:doc.runs)
            if (run.at("id")==utf8(source.dense.parent_path().filename()) && run.value("revision",0u)!=doc.revision) {
                error(std::runtime_error(tr(S::err_inputs_changed)));return;
            }
        const bool resume=resumeIndex>=0;
        if (resume) {
            output=local(directory,doc.runs[resumeIndex].at("id"));
        } else {
            output=directory/("surface-"+std::to_string(Clock::now().time_since_epoch().count()));
            std::error_code ec;
            if (!fs::create_directory(output,ec)) {error(std::runtime_error(tr(S::err_mesh_folder)));return;}
        }
        fromCloud=true;targetStep=goal;openingFile=false;meshQueued=false;cancel=false;stage=resume || parent>=0?-6:-5;
        ui->set_completed(resume || parent>=0?5:4);ui->set_stopped_step(0);
        snapshotJob();
        if (resume) {
            auto found=job.runs[resumeIndex];
            job.runs.erase(job.runs.begin()+resumeIndex);
            job.runs.push_back(std::move(found));
        } else {
            Json run{{"id",utf8(output.filename())},{"pipeline",2},{"stage",4},{"source",source.id},{"revision",doc.revision},
                     {"inputs",job.ids(source.input)},{"editRevision",source.edits.revision}};
            if (parent>=0) run["parent"]=job.runs[parent].at("id");
            job.runs.push_back(std::move(run));
        }
        updateRun(job.runs.back(),runParameters(readQuality(),source.input->views.size()));
        if (parent>=0) job.runs.back()["stage"]=5;
        ui->set_busy(true);ui->set_tool(0);
        build=std::async(std::launch::async,surfaceFrom,std::ref(job),source.input,source.poses,source.dense,output,
                         source.edits.erased,goal,std::ref(stage),std::ref(cancel));
    };
    ui->on_make_mesh([&]{
        if (cloud && layers.active>=0) meshFrom(layers.items[layers.active],6,-1);
    });
    fs::path form;
    int request=-1;
    int deferred=-1;
    int afterSave=-1;
    auto protectDraft=[&](int action) {
        if (!doc.draft() || (project->views.empty() && layers.items.empty())) return false;
        deferred=action;ui->set_dialog(5);return true;
    };
    ui->on_command([&](int id){request=id;});
    std::string confirmed;
    auto command=[&](int id) {
        if (ui->get_busy()) return;
        if (id==44) {
            id=std::exchange(deferred,-1);
            ui->set_dialog(0);
            if (id==43) {slint::quit_event_loop();return;}
        } else if ((id==1 || (id>=40 && id<=42)) && protectDraft(id)) return;
        if (id==31 || id==32) {
            ui->set_tool(id-27);ui->set_masks(true);
            ui->set_message(tr(S::mask_select));return;
        }
        if (id==14) {
            if (!project) throw std::runtime_error(tr(S::err_need_project));
            if (ui->get_included()<3 || ui->get_checked()!=int(project->views.size()))
                throw std::runtime_error(tr(S::err_three_shots));
            ui->set_mask_method(0);ui->set_dialog(8);return;
        }
        if (id==50 || id==51) {
            std::optional<fs::path> source;
            if (id==51) {
                std::vector<fs::path> file;
                if (!snapshot.empty() && !form.empty()) file={pathFromUtf8(readJson(form).at("model"))};
                else file=choose(51);
                if (file.empty()) return;
                source=file.front();
            }
            ui->set_dialog(0);
            fetchedPercent=0;cancel=false;
            ui->set_busy(true);ui->set_cancellable(true);
            fetching=std::async(std::launch::async,[source,&fetchedPercent,&cancel] {
                installNetwork(objectNetwork,source,{[&](double p){
                    if (cancel) throw std::runtime_error(tr(S::download_cancelled));
                    fetchedPercent=int(p*100);
                }});
            });
            return;
        }
        if (id==52) {
            fs::remove(networkPath(objectNetwork));
            ui->set_model_ready(false);return;
        }
        if (id==15) {
            std::vector<fs::path> file;
            if (!snapshot.empty() && !form.empty()) file={pathFromUtf8(readJson(form).at("empty"))};
            else file=choose(15);
            if (!file.empty()) ui->set_empty_frame(Text(utf8(file.front())));
            return;
        }
        if (id==16) {
            const bool neural=project->mode!=Mode::turntable || ui->get_mask_method()==1;
            if (neural && !installed(objectNetwork)) throw std::runtime_error(tr(S::err_need_model));
            const auto text=neural?std::string{}:str(ui->get_empty_frame());
            std::optional<fs::path> empty;
            if (!text.empty()) {
                empty=pathFromUtf8(text);
                if (!fs::is_regular_file(*empty)) throw std::runtime_error(tr(S::err_open_file,text));
            }
            ui->set_dialog(0);
            maskReview=MaskReview{project,workspace.excluded(),directory/("masks-"+serial())};
            maskedPercent=0;cancel=false;
            ui->set_busy(true);ui->set_cancellable(true);
            masking=std::async(std::launch::async,[input=*workspace.selected(),dest=maskReview->folder,empty,neural,&maskedPercent,&cancel] {
                const Progress progress{[&](double p){
                    if (cancel) throw std::runtime_error("cancelled");
                    maskedPercent=int(p*100);
                }};
                if (!neural) return subtractBackground(input,dest,empty,progress);
                const auto model=networkPath(objectNetwork);
                checkNetwork(model,objectNetwork);
                return segmentPhotos(input,dest,model,progress);
            });
            return;
        }
        if (id==33) {
            auto& history=maskHistory[index];
            if (!history.empty()) {replaceMask(history.back());history.pop_back();}
            return;
        }
        if (id==35) {
            if (!doc.managed()) {ui->set_message(tr(S::cache_managed_only));return;}
            auto keep=layers.active>=0?layers.items[layers.active].file:fs::path{};
            auto freed=doc.trimScratch(keep);
            auto mb=int((freed+524288)/1048576);
            ui->set_message(freed?Text(tr(S::cache_cleared,mb)):Text(tr(S::cache_empty)));
            return;
        }
        if (id==34) {
            change([&](Edits& e){
                if (!e.marked) throw std::runtime_error(tr(S::err_select_volume));
                Vec lo{INFINITY,INFINITY,INFINITY},hi=mul(lo,-1);
                for(size_t i=0;i<e.selected.size();++i) if (e.selected[i]) {
                    auto p=xyz(cloud->vertices[i]);
                    for(int k=0;k<3;++k){lo[k]=std::min(lo[k],p[k]);hi[k]=std::max(hi[k],p[k]);}
                }
                e.marked=0;
                for(size_t i=0;i<e.selected.size();++i) if (!e.erased[i]) {
                    auto p=xyz(cloud->vertices[i]);
                    bool outside=false;
                    for(int k=0;k<3;++k) outside|=p[k]<lo[k] || p[k]>hi[k];
                    e.selected[i]=outside;e.marked+=outside;
                }
                e.change(1);
            });
            ui->set_message(tr(S::volume_limited));return;
        }
        if (id>=20 && id<=30) {
            if (!original || layers.active<0 || ui->get_photo()) throw std::runtime_error(tr(S::err_open_model));
            auto& layer=layers.items[layers.active];
            if (id<=23) {
                if (selectedFaces.empty()) throw std::runtime_error(tr(S::err_select_base));
                if (id==23) flipped=!flipped;
                else {baseAxis=id-20;flipped=false;}
                auto placement=layer.placement;
                auto source=*original;
                source.triangles=model->triangles;
                auto deviation=alignBase(placement,source,selectedFaces,baseAxis,flipped);
                auto offset=placement.apply(source.center)[baseAxis];
                bool crosses=false;
                for (auto& p:source.vertices)
                    if (offset+placement.rotate(xyz(p))[baseAxis]*source.radius*placement.scale < -1e-6*source.radius*placement.scale) crosses=true;
                preview=placement;ui->set_pending_base(true);ui->set_tool(0);
                ui->set_message(Text(tr(crosses?S::base_crosses:S::base_touches,deviation)));
            } else if (id==25) {
                if (!preview && !layer.history.empty()) {layer.placement=layer.history.back();layer.history.pop_back();}
                else if (!preview) layer.placement={};
                preview.reset();ui->set_pending_base(false);selectedFaces.clear();
            } else if (id==29) {
                if (!layer.textured()) throw std::runtime_error(tr(S::err_textured_layer));
                if (preview) throw std::runtime_error(tr(S::err_apply_first));
                if (doc.draft()) throw std::runtime_error(tr(S::err_save_first));
                auto dir=project?doc.location:layer.file.parent_path();
                auto dest=dir/("model-"+serial()+".glb");
                Glb(layer.file).save(dest,layer.placement,*model);
                ui->set_message(Text(tr(S::exported,utf8(dest))));return;
            } else {
                if (id==24 && !preview) return;
                auto p=preview.value_or(layer.placement);
                if (id==26) p.largest=!p.largest;
                if (id==27 || id==28) p.scale=std::clamp(p.scale*(id==27?2.:.5),1e-6,1e6);
                layer.history.push_back(layer.placement);layer.placement=p;
                preview.reset();ui->set_pending_base(false);selectedFaces.clear();
                ui->set_message(Text(tr(S::scale_changed,p.scale)));
            }
            refreshMesh();return;
        }
        if (id==1 || id==5 || (id==7 && project) || id==12) {
            auto paths=choose(id);
            if (paths.empty()) return;
            if (id==1 || id==5) {open(paths.front(),true);return;}
            if (id==7 && project) {
                ui->set_dialog(0);ui->set_masks_dir("");
                auto p=review(*ui,project,paths);
                auto state=workspace.excluded();
                project=doc.photos=p;++doc.revision;refreshSteps=true;
                workspace.reset(project,state);registration.restore(*ui,workspace,doc);browse(2);ui->set_message(ui->get_notice());
                return;
            }
            if (id==12) ui->set_masks_dir(Text(utf8(paths.front())));
            ui->set_reviewed(false);return;
        }
        if (id==8) {
            if (!project) throw std::runtime_error(tr(S::err_need_project));
            fs::path folder;
            if (!snapshot.empty() && !form.empty()) folder=pathFromUtf8(readJson(form).value("photos",""));
            else if (auto paths=choose(8); !paths.empty()) folder=paths.front();
            if (folder.empty()) return;
            ui->set_dialog(0);ui->set_masks_dir("");
            auto p=review(*ui,project,{},folder);
            auto state=workspace.excluded();
            project=doc.photos=p;++doc.revision;refreshSteps=true;
            workspace.reset(project,state);registration.restore(*ui,workspace,doc);browse(2);ui->set_message(ui->get_notice());
            return;
        }
        if (id>=40 && id<=42) {
            Document next;
            next.photos=std::make_shared<Project>();
            next.photos->mode=id==40?Mode::object:id==41?Mode::turntable:Mode::environment;
            install(std::move(next),{});ui->set_dialog(0);return;
        }
        if (!project && (id==2 || id==3 || id==6)) throw std::runtime_error(tr(S::err_need_project));
        if (id==2 || id==3) {
            fs::path dest;
            if (id==2 && isProjectFile(doc.store.manifest)) dest=doc.store.manifest;
            else if (!snapshot.empty() && !form.empty()) {
                dest=pathFromUtf8(readJson(form).value("target",""));
                if (fs::exists(dest)) throw std::runtime_error("Test output already exists");
            } else dest=saveDialog(doc);
            if (dest.empty()) return;
            save(dest);
            afterSave=ui->get_dialog()==5?std::exchange(deferred,-1):-1;
            ui->set_dialog(0);return;
        }
        if (id==13) {
            auto p=review(*ui,project);
            std::string key=str(ui->get_masks_dir())+"\n"+str(ui->get_pattern())+str(ui->get_notice());
            if (!ui->get_reviewed() || confirmed!=key) {
                confirmed=key;ui->set_reviewed(true);return;
            }
            auto state=workspace.excluded();project=doc.photos=p;++doc.revision;refreshSteps=true;
            workspace.reset(project,state);registration.restore(*ui,workspace,doc);browse(2);ui->set_message(tr(S::changes_applied));
            ui->set_dialog(0);return;
        }
        ui->set_dialog(id==6?3:1);
        ui->set_masks_dir("");ui->set_reviewed(false);
        ui->set_notice(tr(S::mask_instructions));
    };
    ui->on_review_masks([&](bool accept){
        if (!maskReview || masking.valid()) return;
        auto review=std::move(*maskReview);
        maskReview.reset();
        ui->set_mask_review(false);ui->set_busy(false);
        if (accept) {
            doc.photos=project;++doc.revision;refreshSteps=true;
            maskHistory.clear();
        } else {
            project=review.before;
            workspace.reset(project,review.excluded);
            std::error_code ec;
            fs::remove_all(review.folder,ec);
        }
        registration.restore(*ui,workspace,doc);browse(2);
        ui->set_message(tr(accept?S::changes_applied:S::masks_discarded));
    });
    ui->on_browse(browse);
    ui->on_select_shot([&](int i) {
        if (project && i>=0 && size_t(i)<project->views.size()) {index=i;browse(2);}
    });
    ui->on_select_camera([&](int g,bool fold){workspace.camera(g,fold);});
    ui->on_toggle([&](int i){
        int before=ui->get_included();
        workspace.toggle(i);
        refreshSteps=true;
        if (before!=ui->get_included() && project && !registration.cams.empty()) {
            registration.load(*ui,workspace,project,registration.poses,registration.ids,true);
            last.reset();
        }
    });
    auto findBaseRun=[&](const std::vector<size_t>& inputs) {
        int best=-1;
        for (int i=int(doc.runs.size())-1;i>=0;--i) {
            const auto& r=doc.runs[i];
            if (!r.contains("source") && r.value("revision",0u)==doc.revision && r.at("inputs")==inputs)
                if (best<0 || usable(r)>usable(doc.runs[best])) best=i;
        }
        return best;
    };
    auto denseLayerFor=[&](int baseIndex) -> Layer* {
        if (baseIndex<0) return nullptr;
        const auto& id=doc.runs[baseIndex].at("id");
        for (auto& layer:layers.items) if (layer.input && id==utf8(layer.dense.parent_path().filename())) return &layer;
        return nullptr;
    };
    auto findSurfaceRun=[&](const Layer& source,const std::vector<size_t>& inputs) {
        int best=-1;
        for (int i=int(doc.runs.size())-1;i>=0;--i) {
            const auto& r=doc.runs[i];
            if (r.contains("source") && r.value("revision",0u)==doc.revision && r.at("inputs")==inputs &&
                r.at("source")==source.id && r.value("editRevision","legacy")==source.edits.revision)
                if (best<0 || usable(r)>usable(doc.runs[best])) best=i;
        }
        return best;
    };
    auto completedSteps=[&]{
        if (!project || doc.runs.empty()) return 0;
        auto inputs=doc.ids(workspace.selected());
        int base=findBaseRun(inputs);
        if (base<0) return 0;
        int completed=usable(doc.runs[base]);
        if (completed>=4) if (auto source=denseLayerFor(base)) {
            int surface=findSurfaceRun(*source,inputs);
            if (surface>=0) return std::max(completed>=5 && source->edits.revision.empty()?completed:4,
                                            usable(doc.runs[surface]));
            if (completed>=5 && !source->edits.revision.empty()) return 4;
        }
        return completed;
    };
    // Continue the texture stage, reuse a mesh whose texture settings changed, or rebuild the surface.
    auto surfaceRun=[&](Layer& source,const std::vector<size_t>& inputs,int base,int goal){
        int run=findSurfaceRun(source,inputs);
        if (run<0 || usable(doc.runs[run])<5) run=source.edits.revision.empty()?base:-1;
        if (goal<6 || run<0 || usable(doc.runs[run])!=5) return meshFrom(source,goal,-1);
        const bool resume=doc.runs[run].at("stage")==5 && doc.runs[run].contains("source");
        meshFrom(source,goal,resume?run:-1,resume?-1:run);
    };
    ui->on_build([&](int goal){
        try {
            auto inputs=doc.ids(workspace.selected());
            if (goal>=5 && ui->get_meshable() && cloud && !ui->get_photo() && layers.active>=0) {
                auto& source=layers.items[layers.active];
                int base=-1;
                for (size_t i=0;i<doc.runs.size();++i)
                    if (source.input && doc.runs[i].at("id")==utf8(source.dense.parent_path().filename())) base=int(i);
                // An unedited cloud with outdated parameters is rebuilt together with its surface.
                const bool outdated=base>=0 && usable(doc.runs[base])<4 && source.edits.revision.empty();
                const bool same=doc.ids(source.input)==inputs;
                if ((same && !outdated) || ui->get_included()<3)
                    return surfaceRun(source,doc.ids(source.input),base,goal);
            }
            if (goal>=5) {
                const int base=findBaseRun(inputs);
                const int completed=base<0?0:usable(doc.runs[base]);
                if (completed>=4) if (auto source=denseLayerFor(base)) {
                    const int surface=findSurfaceRun(*source,inputs);
                    if ((surface>=0 && usable(doc.runs[surface])==5 && goal==6) || !source->edits.revision.empty() ||
                        source->edits.removed || completed<doc.runs[base].at("stage").get<int>())
                        return surfaceRun(*source,inputs,base,goal);
                }
            }
            start(goal);
        } catch (const std::exception& e) {ui->set_busy(false);ui->set_stopped_step(goal);error(e);}
    });
    ui->on_cancel([&]{cancel=true;});
    ui->window().on_close_requested([&] {
        if (build.valid() || opening.valid() || masking.valid() || fetching.valid()) cancel=true;
        return fetching.valid() || masking.valid() || build.valid() || loading.valid() || saving.valid() || opening.valid() || protectDraft(43)?
            slint::CloseRequestResponse::KeepWindowShown:slint::CloseRequestResponse::HideWindow;
    });
    fs::path initial,extra,dense,settings;
    bool stopAtCloud=false,exercise=false,meshAfterEdit=false;
    bool timing=false;
    fs::path progressSnapshot;
    struct Gesture {
        bool hold=false;
        std::vector<float> path;
        slint::PointerEventButton button=slint::PointerEventButton::Left;
        std::optional<Text> modifier;
    };
    std::vector<Gesture> drags;
    Gesture gesture;
    std::optional<Clock::time_point> hoverUntil;
    bool overlay=false,requestedMasks=false;
    int selectedShot=-1,exclude=-1;
    for (int i=1;i<argc;++i) {
        fs::path arg(argv[i]);
        if (arg=="--snapshot" && i+1<argc) snapshot=argv[++i];
        else if (arg=="--progress-snapshot" && i+1<argc) progressSnapshot=argv[++i];
        else if (arg=="--build") automate=true;
        else if (arg=="--cloud-only") automate=stopAtCloud=true;
        else if (arg=="--dense" && i+1<argc) dense=fs::absolute(argv[++i]);
        else if (arg=="--settings" && i+1<argc) settings=argv[++i];
        else if (arg=="--form" && i+1<argc) form=argv[++i];
        else if (arg=="--exercise-edit") exercise=true;
        else if (arg=="--mesh-after-edit") meshAfterEdit=true;
        else if (arg=="--ctrl") gesture.modifier=Text(slint::platform::key_codes::Control);
        else if (arg=="--shift") gesture.modifier=Text(slint::platform::key_codes::Shift);
        else if (arg=="--middle") gesture.button=slint::PointerEventButton::Middle;
        else if (arg=="--hold") gesture.hold=true;
        else if ((arg=="--drag" && i+4<argc) || (arg=="--hover" && i+2<argc)) {
            auto& drag=drags.emplace_back(std::exchange(gesture,Gesture{})).path;
            drag.resize(arg=="--hover"?2:4);
            for (auto& value:drag) value=std::stof(fs::path(argv[++i]).string());
        }
        else if (arg=="--stroke" && i+1<argc) {
            std::istringstream input(utf8(argv[++i]));
            auto& drag=drags.emplace_back(std::exchange(gesture,Gesture{})).path;
            float value;
            while (input>>value) drag.push_back(value);
            if (drag.size()<6 || drag.size()%2) throw std::invalid_argument("Expected stroke coordinates");
        }
        else if (arg=="--rotate") rotations=10;
        else if (arg=="--timing") timing=true;
        else if (arg=="--masks") requestedMasks=true;
        else if (arg=="--shot" && i+1<argc) selectedShot=std::stoi(fs::path(argv[++i]).string())-1;
        else if (arg=="--exclude" && i+1<argc) exclude=std::stoi(fs::path(argv[++i]).string())-1;
        else if (arg=="--demo") {setModel(demo());ui->set_pitch(-.72f);ui->set_name(tr(S::demo_mesh));}
        else if (!initial.empty()) extra=arg;
        else initial=arg;
    }
    if (settings.empty() && snapshot.empty()) settings=settingsPath();
    std::optional<Clock::time_point> idle;
    auto previousFrame=Clock::now();
    if (timing && !snapshot.empty()) {
        rotations=90;
        auto unavailable=ui->window().set_rendering_notifier(
            [previous=Clock::now()](slint::RenderingState state,slint::GraphicsAPI) mutable {
                if (state!=slint::RenderingState::AfterRendering) return;
                auto now=Clock::now();
                std::cout<<"slint_us="<<std::chrono::duration_cast<std::chrono::microseconds>(now-previous).count()<<'\n';
                previous=now;
            });
        if (unavailable) std::cout<<"Slint rendering notifier unavailable\n";
    }
    panels(*ui,settings,false);
    const auto& strings=ui->global<Strings>();
    strings.on_fmt([](Text text,Text a,Text b){return Text(format(str(text),{str(a),str(b)}));});
    std::vector<Text> names;
    for (const auto& language:languages) names.push_back(language.name);
    ui->set_languages(std::make_shared<Rows<Text>>(std::move(names)));
    ui->set_language(int(activeLanguage));
    ui->set_model_ready(installed(objectNetwork));
    fillStrings(strings);
    ui->set_message(tr(S::ready));
    ui->on_settings_ok([&]{
        activeLanguage=std::clamp<size_t>(ui->get_language(),0,std::size(languages)-1);
        fillStrings(ui->global<Strings>());
        workspace.retranslate();layers.refresh();
        if (project && doc.draft()) ui->set_name(tr(S::untitled));
        if (project && project->views.empty() && !model) ui->set_model_info(tr(modeTitle()));
        if (model && !ui->get_photo() && ui->get_group()<0) showModel();
        ui->set_message(tr(S::settings_applied));
        panels(*ui,settings,true);
    });
    bool pendingPhoto=false;
    slint::Timer tick(16ms,[&] {
        try {
            if (saving.valid()) {
                if (ready(saving)) {
                    ui->set_busy(false);
                    int action=std::exchange(afterSave,-1);
                    try {doc=saving.get();}
                    catch (const std::exception& e) {
                        ui->set_message(Text(tr(S::save_failed,std::string(e.what()))));
                        std::cerr<<e.what()<<'\n';
                        return;
                    }
                    directory=doc.work();
                    ui->set_name(doc.draft()?Text(tr(S::untitled)):Text(utf8(doc.name())));
                    ui->set_message(tr(S::project_saved));
                    if (action==43) {slint::quit_event_loop();return;}
                    if (action>=0) request=action;
                } else {
                    int percent=savedPercent.load();
                    ui->set_message(percent>=97?Text(tr(S::save_verifying)):
                        Text(tr(S::save_percent,percent)));
                    if (!snapshot.empty()) std::cout<<"saving="<<percent<<'\n';
                }
            }
            if (request>=0) {
                auto id=std::exchange(request,-1);
                try {command(id);} catch (const std::exception& e) {
                    ui->set_reviewed(false);ui->set_notice(e.what());ui->set_message(e.what());
                    std::cerr<<e.what()<<'\n';
                }
                if (ui->get_dialog()==3 && id!=13 && !form.empty() && !snapshot.empty()) {
                    auto fields=readJson(form);
                    ui->set_masks_dir(Text(fields.value("masks","")));
                    ui->set_pattern(Text(fields.value("pattern","{stem}_msk.png")));
                }
                return;
            }
            if (!initial.empty()) {
                open(initial);initial.clear();
            }
            if (opening.valid()) {
                if (!ready(opening)) {
                    int percent=openedPercent.load();
                    ui->set_message(cancel?Text(tr(S::opening_cancelling)):Text(tr(S::opening_percent,percent)));
                    if (!snapshot.empty()) std::cout<<"opening="<<percent<<'\n';
                } else {
                    ui->set_busy(false);ui->set_cancellable(false);
                    try {
                        auto [next,poses]=opening.get();
                        if (cancel) throw std::runtime_error(tr(S::opening_cancelled));
                        install(std::move(next),std::move(poses));
                    } catch (const std::exception& e) {
                        if (!interactiveOpen && !cancel) error(e);
                        else ui->set_message(e.what());
                        automate=false;
                        return;
                    }
                    if (!interactiveOpen) {
                        if (!dense.empty()) layers.results(directory,dense,project);
                        if (!extra.empty()) open(extra);
                        if (requestedMasks) ui->set_masks(ui->get_has_masks());
                        if (selectedShot>=0) ui->invoke_select_shot(selectedShot);
                    }
                }
            }
            if (fetching.valid()) {
                if (!ready(fetching)) ui->set_message(Text(tr(S::downloading,fetchedPercent.load())));
                else {
                    ui->set_busy(false);ui->set_cancellable(false);
                    try {fetching.get();ui->set_message(tr(S::model_installed));}
                    catch (const std::exception& e) {ui->set_message(e.what());}
                    ui->set_model_ready(installed(objectNetwork));
                }
            }
            if (masking.valid()) {
                if (!ready(masking)) ui->set_message(Text(tr(S::masks_percent,maskedPercent.load())));
                else {
                    ui->set_cancellable(false);
                    try {
                        const auto result=masking.get();
                        auto next=std::make_shared<Project>(*project);
                        for (const auto& v:result.views)
                            std::ranges::find(next->views,v.photo,&View::photo)->mask=v.mask;
                        project=next;
                        workspace.reset(project,maskReview->excluded);
                        ui->set_masks(true);ui->set_mask_review(true);
                        browse(2);
                        ui->set_message(tr(S::masks_check));
                    } catch (const std::exception& e) {
                        std::error_code ec;
                        fs::remove_all(maskReview->folder,ec);
                        maskReview.reset();ui->set_busy(false);
                        ui->set_message(cancel?Text(tr(S::masks_discarded)):Text(tr(S::masks_failed,std::string(e.what()))));
                    }
                }
            }
            workspace.tick();
#ifdef _WIN32
            // Scripted runs replay their own gestures; the real mouse must not interfere.
            if (!snapshot.empty()) EnumThreadWindows(GetCurrentThreadId(),[](HWND window,LPARAM)->BOOL {
                wchar_t name[16]{};
                GetClassNameW(window,name,16);
                if (std::wstring_view(name)!=L"#32770" && IsWindowVisible(window) && IsWindowEnabled(window))
                    EnableWindow(window,FALSE);
                return TRUE;
            },0);
#endif
            const bool scanned=!opening.valid() && (!project || ui->get_checked()==int(project->views.size()));
            if (scanned && project && exclude>=0 && !loading.valid()) {
                ui->invoke_toggle(exclude);exclude=-1;
            }
            if (refreshSteps && scanned && project && !build.valid()) {
                refreshSteps=false;
                ui->set_completed(completedSteps());
                ui->set_stopped_step(0);
            }
            if (automate && scanned && !loading.valid()) {automate=false;start(stopAtCloud?4:6);}
            if (overlay!=ui->get_masks()) {
                overlay=ui->get_masks();
                if (ui->get_photo()) ++generation;
            }
            if (build.valid()) {
                constexpr S steps[]{S::ready,S::matching,S::sparse_cloud,S::depth_maps,S::dense_cloud,S::mesh,S::texture_glb};
                const bool done=ready(build);
                const auto [progress,permille]=stage.state.load();
                const int current=std::abs(progress);
                ui->set_running_step(current);ui->set_completed(current-1);
                ui->set_step_progress(permille/1000.f);
                if (!fromCloud && current>=2 && registration.poses!=output/"poses") {
                    registration.load(*ui,workspace,project,output/"poses",doc.ids(runInput));
                    if (!done) showCameras();
                }
                if (!fromCloud && progress==3 && !done && !loading.valid() && pendingFile!=output/"poses/sparse.ply") {
                    pendingFile=output/"poses/sparse.ply";
                    loading=std::async(std::launch::async,[file=pendingFile]{return std::make_shared<PreviewMesh>(loadPreview(file,true));});
                }
                ui->set_cancellable(!cancel && current<6);
                ui->set_message(cancel && current<6?Text(tr(S::stopping)):
                    Text(tr(S::stage_percent,std::string(tr(steps[current])),permille/10)));
                if (!done && !snapshot.empty() && !progressSnapshot.empty() && permille>=300 && permille<=800) {
                    auto image=ui->window().take_snapshot();
                    if (image) {
                        auto w=image->width(),h=image->height();
                        writePng(progressSnapshot,{w,h},{reinterpret_cast<const uint8_t*>(image->begin()),size_t(w)*h*4},4);
                        std::cout<<"progress="<<current<<":"<<permille<<'\n';
                        progressSnapshot.clear();
                    }
                }
                if (progress==6 && !meshQueued && !loading.valid() && !done) {
                    meshQueued=true;
                    pendingFile=output/"mesh/mesh.ply";
                    loading=std::async(std::launch::async,[dir=output]{return std::make_shared<PreviewMesh>(loadPreview(dir/"mesh/mesh.ply"));});
                }
                if (done) {
                    ui->set_running_step(0);
                    ui->set_cancellable(false);
                    auto applyJob=[&] {
                        doc.store=job.store;doc.runs=job.runs;
                        if (doc.managed() || doc.draft()) {
                            auto active=layers.active<0?fs::path{}:layers.items[layers.active].file;
                            layers.items=std::move(job.layers);layers.active=-1;
                            for (size_t i=0;i<layers.items.size();++i) if (layers.items[i].file==active) layers.active=int(i);
                            layers.refresh();
                        }
                    };
                    fs::path dir;
                    try {dir=build.get();} catch (...) {ui->set_stopped_step(current);applyJob();throw;}
                    applyJob();
                    ui->set_completed(doc.runs.back().value("stage",0));
                    if (dir.empty()) ui->set_stopped_step(std::min(current+1,targetStep));
                    if (!fromCloud && fs::exists(output/"poses/cameras.json"))
                        registration.load(*ui,workspace,project,output/"poses",doc.ids(runInput));
                    ui->set_busy(loading.valid());
                    if (dir.empty()) {
                        if (!fromCloud && current==1) showCameras();
                        ui->set_message(tr(S::stopped));
                    }
                    else if (targetStep==1) {showCameras();ui->set_message(tr(S::matching_done));}
                    else if (targetStep==3) ui->set_message(tr(S::depth_done));
                    else {
                        if (!fromCloud) layers.results(dir/"poses",dir/"dense",runInput);
                        if (targetStep<6) open(dir/(targetStep==2?"poses/sparse.ply":targetStep==4?"dense/dense.ply":"mesh/mesh.ply"));
                        else {
                            pendingFile=dir/"export/model.glb";
                            loading=std::async(std::launch::async,[file=pendingFile]{return std::make_shared<PreviewMesh>(Glb(file).load());});
                            ui->set_busy(true);
                            ui->set_message((doc.draft() || (doc.managed() && !isProjectFile(doc.store.manifest)))?Text(tr(S::model_done_unsaved)):
                                doc.managed()?Text(tr(S::model_done_saved)):Text(tr(S::model_done_file,utf8(dir/"export/model.glb"))));
                        }
                    }
                }
            }
            if (ready(loading)) {
                auto data=loading.get();
                auto folder=pendingFile.parent_path();
                if (project && pendingFile.filename()=="dense.ply" && fs::exists(directory/"cameras.json") &&
                    fs::exists(folder/"dense.json")) layers.active=layers.add({pendingFile,directory,folder,project});
                else {
                    Layer layer{pendingFile};layer.count=data->triangles.empty()?data->vertices.size():data->triangles.size();
                    layers.active=layers.add(std::move(layer));
                }
                if (layers.active<0) throw std::runtime_error(tr(S::err_model_missing));
                layers.refresh();
                setModel(data); ui->set_busy(build.valid());
                if (openingFile) ui->set_message(tr(S::model_opened));
                if (exercise && cloud) {
                    exercise=false;
                    float w=ui->get_view_width(),h=ui->get_view_height();
                    ui->set_tool(1);ui->invoke_region(0,0,w*.5f,h);
                    int count=ui->get_selected_count();
                    ui->invoke_edit(1);int removed=ui->get_removed();
                    ui->invoke_edit(2);
                    std::cout<<"rectangle="<<count<<" deleted="<<removed<<" undo="<<ui->get_removed();
                    ui->set_tool(2);ui->invoke_region(w*.42f,h*.42f,w*.58f,h*.58f);
                    std::cout<<" ellipse="<<ui->get_selected_count()<<'\n';
                    if (meshAfterEdit) {ui->invoke_edit(1);ui->invoke_make_mesh();}
                }
            }
            if (ready(frame)) {
                auto result=frame.get();
                if (rendering==generation) {
                    auto copyStart=Clock::now();
                    ui->set_frame(display(result));
                    if (timing && !pendingPhoto) {
                        auto now=Clock::now();
                        std::cout<<"handoff_us="<<std::chrono::duration_cast<std::chrono::microseconds>(now-previousFrame).count();
                        previousFrame=now;
#ifdef _WIN32
                        DWM_TIMING_INFO info{};info.cbSize=sizeof(info);
                        if (SUCCEEDED(DwmGetCompositionTimingInfo(nullptr,&info))) {
                            LARGE_INTEGER freq{}; QueryPerformanceFrequency(&freq);
                            double periodUs=freq.QuadPart?info.qpcRefreshPeriod*1e6/freq.QuadPart:0;
                            std::cout<<" refresh="<<info.cRefresh<<" composed="<<info.cFrame
                                     <<" displayed="<<info.cFramesDisplayed<<" dropped="<<info.cFramesDropped
                                     <<" missed="<<info.cFramesMissed<<" period_us="<<periodUs;
                        }
#endif
                        std::cout<<'\n';
                    }
                    if (!snapshot.empty()) std::cout<<"frame_ms="<<result.ms<<" copy_us="
                        <<std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-copyStart).count()<<'\n';
                    if (!pendingPhoto) ui->set_performance(slint::SharedString("Vulkan   ·   "+tr(S::milliseconds,result.ms)));
                    shown=1;
                }
            }
            if (frame.valid()) return;
            if (hoverUntil && Clock::now()<*hoverUntil) return;
            if (shown && scanned && !masking.valid() && !fetching.valid() && !loading.valid() && !build.valid() && !saving.valid() && !drags.empty()) {
                auto action=std::move(drags.front());
                auto& path=action.path;
                drags.erase(drags.begin());
                auto& window=ui->window();
                auto point=[&](size_t n){return slint::LogicalPosition({path[n],path[n+1]});};
                auto first=point(0),end=point(path.size()-2);
                window.dispatch_pointer_move_event(first);
                if (path.size()==2) {hoverUntil=Clock::now()+650ms;return;}
                if (action.modifier) window.dispatch_key_press_event(*action.modifier);
                window.dispatch_pointer_press_event(first,action.button);
                if (path.size()==4) window.dispatch_pointer_move_event(slint::LogicalPosition({
                    (path[0]+path[2])/2,(path[1]+path[3])/2}));
                for (size_t j=2;j<path.size();j+=2) window.dispatch_pointer_move_event(point(j));
                if (!action.hold) window.dispatch_pointer_release_event(end,action.button);
                if (action.modifier) window.dispatch_key_release_event(*action.modifier);
                shown=1;return;
            }
            if (rotations && shown && !opening.valid() && !loading.valid() && !ui->get_photo()) {
                ui->set_yaw(ui->get_yaw()+.038f);
                ui->set_mode(1);
                --rotations;
            }
            if (ui->get_photo()) {
                if (rendering!=generation) {
                    rendering=generation; pendingPhoto=true;
                    frame=std::async(std::launch::async,photo,project->views[index],overlay);
                }
            } else if (model) {
                auto dpi=ui->window().scale_factor();
                float w=ui->get_view_width(),h=ui->get_view_height();
                if (w<1 || h<1) return;
                float scale=std::min(dpi,1800.f/std::max(w,h));
                ViewState state{uint32_t(w*scale),uint32_t(h*scale),ui->get_yaw(),ui->get_pitch(),
                                 ui->get_zoom(),ui->get_mode(),ui->get_dx()*scale,ui->get_dy()*scale,ui->get_vsync()};
                if (last!=state) {
                    if (preview && original) {
                        Projection p(state.yaw,state.pitch);
                        auto center=preview->rotate(original->center);
                        double height=-(center[baseAxis]+preview->shift[baseAxis])/original->radius;
                        std::vector<StrokeEdge> edges;
                        auto point=[&](double a,double b) {
                            Vec q{};q[baseAxis]=height;q[(baseAxis+1)%3]=a;q[(baseAxis+2)%3]=b;
                            float x=w/2+ui->get_dx(),y=h/2+ui->get_dy();
                            for(int k=0;k<3;++k) {
                                auto s=float(q[k])*.47f*std::min(w,h)*state.zoom;
                                x+=p.x[k]*s;y+=p.y[k]*s;
                            }
                            return std::pair{x,y};
                        };
                        for (int i=-5;i<=5;++i) {
                            auto [x,y]=point(i*.2,-1);auto [u,v]=point(i*.2,1);
                            edges.push_back({x,y,u,v});
                            auto [a,b]=point(-1,i*.2);auto [c,d]=point(1,i*.2);
                            edges.push_back({a,b,c,d});
                        }
                        ui->set_plane(std::make_shared<Rows<StrokeEdge>>(std::move(edges)));
                    }
                    if (ui->get_camera_scene()) registration.project(*ui,*model,{});
                    else if (cloud && layers.active>=0) registration.project(*ui,*cloud,layers.items[layers.active].file);
                    if (!last || last->yaw!=state.yaw || last->pitch!=state.pitch)
                        Projection(state.yaw,state.pitch).cube(*ui);
                    last=state;rendering=generation;pendingPhoto=false;
                    frame=std::async(std::launch::async,render,model,state);
                }
            } else if (!opening.valid() && !loading.valid() && !shown) shown=1;
            if (!snapshot.empty() && scanned && shown && !masking.valid() && !fetching.valid() && !frame.valid() && !loading.valid() && !build.valid() && !saving.valid() && ++shown>5) {
                if (timing) {
                    if (!idle) idle=Clock::now();
#ifdef _WIN32
                    auto cpu=[](){
                        FILETIME a,b,k,u;
                        if (!GetProcessTimes(GetCurrentProcess(),&a,&b,&k,&u)) throw std::runtime_error("GetProcessTimes");
                        return (uint64_t(k.dwHighDateTime)<<32)+k.dwLowDateTime+(uint64_t(u.dwHighDateTime)<<32)+u.dwLowDateTime;
                    };
                    static const auto initialCpu=cpu();
                    double seconds=std::chrono::duration<double>(Clock::now()-*idle).count();
                    if (seconds<3) return;
                    std::cout<<"idle_core_percent="<<(cpu()-initialCpu)*1e-5/seconds<<" vsync="<<ui->get_vsync()<<'\n';
#endif
                }
                auto image=ui->window().take_snapshot();
                if (!image) throw std::runtime_error("Cannot snapshot Slint window");
                if (project) std::cout<<"checked="<<ui->get_checked()<<" included="<<ui->get_included()
                                      <<" selected="<<ui->get_current()+1<<" rows="<<ui->get_tree()->row_count()<<'\n';
                std::cout<<"layers="<<layers.items.size()<<" marked="<<ui->get_selected_count()
                         <<" removed="<<ui->get_removed()<<" yaw="<<ui->get_yaw()<<'\n';
                std::cout<<"pan="<<ui->get_dx()<<","<<ui->get_dy()<<'\n';
                std::cout<<"goal="<<ui->get_goal()<<" completed="<<ui->get_completed()<<" stopped="<<ui->get_stopped_step()<<'\n';
                std::cout<<"camera_scene="<<ui->get_camera_scene()<<" pins="<<(ui->get_pins()?ui->get_pins()->row_count():0)<<'\n';
                std::cout<<"language="<<languages[activeLanguage].code<<" vsync="<<ui->get_vsync()<<'\n';
                std::cout<<"dialog="<<ui->get_dialog()<<" quality_step="<<ui->get_quality_step()
                         <<" notice="<<str(ui->get_notice())<<" message="<<str(ui->get_message())<<'\n';
                std::cout<<"registered="<<registration.cams.size()<<" pairs="<<(ui->get_pairs()?ui->get_pairs()->row_count():0)<<'\n';
                if (project) for (size_t i=0;i<project->views.size();++i) {
                    auto row=*ui->get_shots()->row_data(i);
                    std::cout<<i<<": "<<row.pose<<" "<<str(row.reason)<<" "<<str(row.warning)<<'\n';
                }
                auto w=image->width(),h=image->height();
                writePng(snapshot,{w,h},{reinterpret_cast<const uint8_t*>(image->begin()),size_t(w)*h*4},4);
                slint::quit_event_loop();
            }
        } catch (const std::exception& e) {
            ui->set_busy(build.valid() || loading.valid() || saving.valid() || opening.valid() || fetching.valid() || maskReview);
            error(e);
        }
    });
    ui->run();
    panels(*ui,settings,true);
    return failed?1:0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';return 1;
}
