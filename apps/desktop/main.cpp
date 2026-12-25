#include "view.h"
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
using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;
using Model=std::shared_ptr<PreviewMesh>;
using Images=std::shared_ptr<Project>;

struct ViewState {
    uint32_t w,h;
    float yaw,pitch,zoom;
    int mode;
    bool operator==(const ViewState&) const=default;
};
struct Frame {
    uint32_t w,h;
    std::vector<uint32_t> pixels;
    long long ms;
};
Frame render(Model mesh,ViewState s) {
    auto start=Clock::now();
    auto pixels=renderPreview(*mesh,s.w,s.h,s.yaw,s.pitch,s.zoom,s.mode==1,s.mode==2);
    return {s.w,s.h,std::move(pixels),std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-start).count()};
}
Frame photo(View v) {
    const auto o=v.orientation();
    auto [w,h]=o.displaySize();
    auto image=loadImage(v,false);
    const uint32_t stride=(std::max(w,h)+1599)/1600;
    Frame result{(w+stride-1)/stride,(h+stride-1)/stride,{},0};
    result.pixels.reserve(result.w*result.h);
    for (unsigned y=0;y<result.h;++y) for (unsigned x=0;x<result.w;++x) {
        auto p=o.toRaw({double(x*stride),double(y*stride)});
        const auto rgb=image.rgb.data()+3*(size_t(p.y)*v.size.width+size_t(p.x));
        result.pixels.push_back(0xff000000u|rgb[0]|rgb[1]<<8|rgb[2]<<16);
    }
    return result;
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
    Model model;
    Images project;
    fs::path directory,snapshot,output;
    std::atomic<int> stage{};
    std::atomic<bool> cancel{};
    bool meshQueued=false;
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
    auto setModel=[&](Model m) {
        ++generation;
        model=std::move(m);
        ui->set_has_model(true); ui->set_has_faces(!model->triangles.empty());
        ui->set_mode(model->triangles.empty()?2:0);
        ui->set_photo(false); ui->invoke_reset_view(); last.reset();
        ui->set_details(slint::SharedString("Вершины: "+std::to_string(model->vertices.size())+
                        "\nТреугольники: "+std::to_string(model->triangles.size())));
    };
    auto browse=[&](int dir) {
        if (!dir && model) {
            ui->set_photo(false); last.reset(); ++generation;
            ui->set_details(slint::SharedString("Вершины: "+std::to_string(model->vertices.size())+
                            "\nТреугольники: "+std::to_string(model->triangles.size())));
            return;
        }
        if (!project) return;
        auto n=project->views.size();
        if (dir==1 || dir==-1) index=(index+(dir==1?1:n-1))%n;
        ui->set_photo(true); ++generation;
        const auto& v=project->views[index];
        ui->set_details(slint::SharedString("Снимок "+std::to_string(index+1)+" из "+std::to_string(n)+"\n"+utf8(v.photo.filename())));
        ui->set_performance("");
    };
    auto open=[&](fs::path path) {
        if (path.empty() || build.valid() || loading.valid()) return;
        try {
            if (fs::is_directory(path)) path/=fs::exists(path/"project.json")?"project.json":"mesh.ply";
            if (path.filename()=="project.json") {
                project=std::make_shared<Project>(loadProject(path.parent_path()));
                directory=fs::absolute(path).parent_path();
                model.reset();ui->set_has_model(false);ui->set_has_faces(false);
                index=0;
                ui->set_has_project(true); ui->set_message("Проект открыт");
                browse(2);
            } else {
                ui->set_message("Чтение модели…"); ui->set_busy(true);
                loading=std::async(std::launch::async,[path]{return std::make_shared<PreviewMesh>(loadPreview(path));});
                project.reset();ui->set_has_project(false);
            }
            ui->set_name(slint::SharedString(utf8(path.parent_path().filename()/path.filename())));
        } catch (const std::exception& e) { error(e); }
    };
    auto start=[&] {
        if (!project || build.valid() || loading.valid()) return;
        stage=1;
        cancel=false; meshQueued=false;
        ui->set_busy(true);
        output=directory/("run-"+std::to_string(Clock::now().time_since_epoch().count()));
        build=std::async(std::launch::async,reconstructProject,project,output,std::ref(stage),std::ref(cancel));
    };
    ui->on_open_file([&]{open(selectFile());});
    ui->on_browse(browse);
    ui->on_build(start);
    ui->on_cancel([&]{cancel=true;});
    ui->window().on_close_requested([&] {
        if (build.valid()) cancel=true;
        return build.valid()?slint::CloseRequestResponse::KeepWindowShown:slint::CloseRequestResponse::HideWindow;
    });
    setModel(demo());
    ui->set_pitch(-.72f); ui->set_name("Тестовая сетка"); ui->set_message("Готово");
    fs::path initial;
    for (int i=1;i<argc;++i) {
        fs::path arg(argv[i]);
        if (arg=="--snapshot" && i+1<argc) snapshot=argv[++i];
        else if (arg=="--build") automate=true;
        else if (arg=="--rotate") rotations=10;
        else initial=arg;
    }
    bool pendingPhoto=false;
    slint::Timer tick(16ms,[&] {
        try {
            if (!initial.empty()) {open(initial);initial.clear();}
            if (automate) {automate=false; start();}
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
                if (!project) ui->set_message("Модель открыта");
            }
            if (ready(frame)) {
                auto result=frame.get();
                if (rendering==generation) {
                    slint::SharedPixelBuffer<slint::Rgba8Pixel> buffer(result.w,result.h);
                    auto copyStart=Clock::now();
                    std::memcpy(buffer.begin(),result.pixels.data(),result.pixels.size()*4);
                    ui->set_frame(slint::Image(buffer));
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
                    frame=std::async(std::launch::async,photo,project->views[index]);
                }
            } else {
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
            }
            if (!snapshot.empty() && shown && !frame.valid() && !loading.valid() && !build.valid() && ++shown>5) {
                auto image=ui->window().take_snapshot();
                if (!image) throw std::runtime_error("Cannot snapshot Slint window");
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
