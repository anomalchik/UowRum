#include "workspace.hpp"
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
    bool operator==(const ViewState&) const=default;
};
Frame render(Model mesh,ViewState s) {
    auto start=Clock::now();
    auto pixels=renderPreview(*mesh,s.w,s.h,s.yaw,s.pitch,s.zoom,s.mode==1,s.mode==2);
    return {s.w,s.h,std::move(pixels),std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-start).count()};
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
fs::path reconstructProject(Images p,fs::path run,std::atomic<int>& stage,std::atomic<bool>& cancel) {
    if (!fs::create_directory(run)) throw std::runtime_error("Cannot create result folder");
    const bool masks=std::ranges::all_of(p->views,[](auto& v){return bool(v.mask);});
    if (!masks && std::ranges::any_of(p->views,[](auto& v){return bool(v.mask);}))
        throw std::runtime_error("Incomplete set of masks");
    const bool table=p->mode==Mode::turntable;
    stage=1;
    analyzeSeries(*p,{table?2u:5u,table},masks,run/"pairs");
    if (cancel) return {};
    stage=2;
    AlignOptions options;
    options.guideMasks=masks;
    alignProject(*p,run/"pairs",run/"poses",options);
    if (cancel) return {};
    stage=3;
    reconstructDense(*p,run/"poses",run/"dense",masks,true,false,false,true,true);
    if (cancel) return {};
    stage=4;
    MeshOptions surface;
    surface.adaptive=surface.denoise=surface.photoColors=true;
    reconstructMesh(*p,run/"poses",run/"dense",run/"mesh",surface);
    if (cancel) return {};
    stage=5;
    textureMesh(*p,run/"poses",run/"dense",run/"mesh",run/"export",2048);
    return run;
}
template<class T> bool ready(std::future<T>& job) {
    return job.valid() && job.wait_for(0ms)==std::future_status::ready;
}
fs::path selectFile() {
#ifdef _WIN32
    wchar_t path[32768]{};
    OPENFILENAMEW dialog{};
    dialog.lStructSize=sizeof(dialog);
    dialog.hwndOwner=GetActiveWindow();
    dialog.lpstrFile=path;
    dialog.nMaxFile=std::size(path);
    dialog.lpstrFilter=L"UowRum\0project.json;*.ply\0\0";
    dialog.Flags=OFN_FILEMUSTEXIST|OFN_NOCHANGEDIR;
    if (GetOpenFileNameW(&dialog)) return path;
#endif
    return {};
}
}
#ifdef _WIN32
int wmain(int argc,wchar_t** argv) try {
#else
int main(int argc,char** argv) try {
#endif
    auto ui=Viewer::create();
    Workspace workspace(*ui);
    Model model;
    Images project;
    fs::path directory,snapshot,output;
    std::atomic<int> stage{};
    std::atomic<bool> cancel{};
    bool meshQueued=false,openingFile=false;
    std::future<fs::path> build;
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
        const auto n=std::to_string(model->vertices.size()),m=std::to_string(model->triangles.size());
        ui->set_model_info(Text(n+" вершин   ·   "+m+" треугольников"));
        ui->set_fields(std::make_shared<Rows<Field>>(std::vector<Field>{
            {"Вершины",Text(n)},{"Грани",Text(m)},{"Масштаб","Условный"}}));
    };
    auto setModel=[&](Model m) {
        model=std::move(m);
        ui->set_has_model(true); ui->set_has_faces(!model->triangles.empty());
        ui->set_mode(model->triangles.empty()?2:0);
        ui->invoke_reset_view(); showModel();
    };
    auto browse=[&](int dir) {
        if (!dir && model) {showModel();return;}
        if (!project) return;
        auto n=project->views.size();
        if (dir==1 || dir==-1) index=(index+(dir==1?1:n-1))%n;
        ui->set_photo(true); ++generation;ui->invoke_reset_view();
        workspace.select(int(index));
        ui->set_frame({});
        ui->set_performance("");
    };
    auto open=[&](fs::path path) {
        if (path.empty() || build.valid() || loading.valid()) return;
        try {
            path=fs::absolute(path);
            if (fs::is_directory(path)) path/=fs::exists(path/"project.json")?"project.json":"mesh.ply";
            if (path.filename()=="project.json") {
                project=std::make_shared<Project>(loadProject(path.parent_path()));
                workspace.reset(project);
                directory=fs::absolute(path).parent_path();
                model.reset();ui->set_has_model(false);ui->set_has_faces(false);
                ui->set_model_info("");
                index=0;
                ui->set_has_project(true); ui->set_message("Проект открыт");
                browse(2);
            } else {
                ui->set_message("Чтение модели…"); ui->set_busy(true);
                openingFile=true;
                loading=std::async(std::launch::async,[path]{return std::make_shared<PreviewMesh>(loadPreview(path));});
            }
            ui->set_name(Text(utf8(project?directory.filename():path.parent_path().filename()/path.filename())));
        } catch (const std::exception& e) { error(e); }
    };
    auto start=[&] {
        if (!project || build.valid() || loading.valid()) return;
        auto selected=workspace.selected();
        if (selected->views.size()<3 || ui->get_checked()!=int(project->views.size())) {
            error(std::runtime_error("Нужно минимум три проверенных снимка"));return;
        }
        const auto count=std::ranges::count_if(selected->views,[](const View& v){return bool(v.mask);});
        if (count && size_t(count)!=selected->views.size()) {
            error(std::runtime_error("Маски есть только у части выбранных снимков"));return;
        }
        stage=1;
        openingFile=false;
        cancel=false; meshQueued=false;
        ui->set_busy(true);
        output=directory/("run-"+std::to_string(Clock::now().time_since_epoch().count()));
        build=std::async(std::launch::async,reconstructProject,selected,output,std::ref(stage),std::ref(cancel));
    };
    ui->on_open_file([&]{open(selectFile());});
    ui->on_browse(browse);
    ui->on_select_shot([&](int i) {
        if (project && i>=0 && size_t(i)<project->views.size()) {index=i;browse(2);}
    });
    ui->on_select_camera([&](int g,bool fold){workspace.camera(g,fold);});
    ui->on_toggle([&](int i){workspace.toggle(i);});
    ui->on_build(start);
    ui->on_cancel([&]{cancel=true;});
    ui->window().on_close_requested([&] {
        if (build.valid()) cancel=true;
        return build.valid()?slint::CloseRequestResponse::KeepWindowShown:slint::CloseRequestResponse::HideWindow;
    });
    ui->set_message("Готово");
    fs::path initial,extra;
    bool overlay=false,requestedMasks=false;
    int selectedShot=-1,exclude=-1;
    for (int i=1;i<argc;++i) {
        fs::path arg(argv[i]);
        if (arg=="--snapshot" && i+1<argc) snapshot=argv[++i];
        else if (arg=="--build") automate=true;
        else if (arg=="--rotate") rotations=10;
        else if (arg=="--masks") requestedMasks=true;
        else if (arg=="--shot" && i+1<argc) selectedShot=std::stoi(fs::path(argv[++i]).string())-1;
        else if (arg=="--exclude" && i+1<argc) exclude=std::stoi(fs::path(argv[++i]).string())-1;
        else if (arg=="--demo") {setModel(demo());ui->set_pitch(-.72f);ui->set_name("Тестовая сетка");}
        else if (!initial.empty()) extra=arg;
        else initial=arg;
    }
    bool pendingPhoto=false;
    slint::Timer tick(16ms,[&] {
        try {
            if (!initial.empty()) {
                open(initial);initial.clear();
                if (!extra.empty()) open(extra);
                if (requestedMasks) ui->set_masks(ui->get_has_masks());
                if (selectedShot>=0) ui->invoke_select_shot(selectedShot);
            }
            workspace.tick();
            const bool scanned=!project || ui->get_checked()==int(project->views.size());
            if (scanned && project && exclude>=0 && !loading.valid()) {
                ui->invoke_toggle(exclude);exclude=-1;
            }
            if (automate && scanned) {automate=false;start();}
            if (overlay!=ui->get_masks()) {
                overlay=ui->get_masks();
                if (ui->get_photo()) ++generation;
            }
            if (build.valid()) {
                const char* steps[]{"","1/5   Сопоставление фотографий","2/5   Положения камер",
                                    "3/5   Карты глубины","4/5   Поверхность","5/5   Текстура и GLB"};
                const bool done=ready(build);
                const int current=stage.load();
                ui->set_cancellable(!cancel && current<5);
                ui->set_message(cancel && current<5?"Остановка после текущего этапа…":steps[current]);
                if (current==5 && !meshQueued) {
                    meshQueued=true;
                    loading=std::async(std::launch::async,[dir=output]{return std::make_shared<PreviewMesh>(loadPreview(dir/"mesh/mesh.ply"));});
                }
                if (done) {
                    ui->set_cancellable(false);
                    auto dir=build.get();
                    ui->set_busy(loading.valid());
                    if (dir.empty()) ui->set_message("Расчёт остановлен");
                    else ui->set_message(slint::SharedString("Готово: "+utf8(dir/"export/model.glb")));
                }
            }
            if (ready(loading)) {
                setModel(loading.get()); ui->set_busy(build.valid());
                if (openingFile) ui->set_message("Модель открыта");
            }
            if (ready(frame)) {
                auto result=frame.get();
                if (rendering==generation) {
                    auto copyStart=Clock::now();
                    ui->set_frame(display(result));
                    if (!snapshot.empty()) std::cout<<"frame_ms="<<result.ms<<" copy_us="
                        <<std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-copyStart).count()<<'\n';
                    if (!pendingPhoto) ui->set_performance(slint::SharedString("Vulkan   ·   "+std::to_string(result.ms)+" мс"));
                    shown=1;
                }
            }
            if (frame.valid()) return;
            if (rotations && shown && !loading.valid() && !ui->get_photo()) {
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
                                ui->get_zoom(),ui->get_mode()};
                if (last!=state) {
                    last=state;rendering=generation;pendingPhoto=false;
                    frame=std::async(std::launch::async,render,model,state);
                }
            } else if (!loading.valid() && !shown) shown=1;
            if (!snapshot.empty() && scanned && shown && !frame.valid() && !loading.valid() && !build.valid() && ++shown>5) {
                auto image=ui->window().take_snapshot();
                if (!image) throw std::runtime_error("Cannot snapshot Slint window");
                if (project) std::cout<<"checked="<<ui->get_checked()<<" included="<<ui->get_included()
                                      <<" selected="<<ui->get_current()+1<<" rows="<<ui->get_tree()->row_count()<<'\n';
                auto w=image->width(),h=image->height();
                writePng(snapshot,{w,h},{reinterpret_cast<const uint8_t*>(image->begin()),size_t(w)*h*4},4);
                slint::quit_event_loop();
            }
        } catch (const std::exception& e) {
            ui->set_busy(build.valid() || loading.valid());
            error(e);
        }
    });
    ui->run();
    return failed?1:0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';return 1;
}
