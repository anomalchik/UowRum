#pragma once
#include "workspace.hpp"
#include "model.hpp"
#include <uowrum/preview.hpp>
#include <cmath>
#include <cstdlib>
#include <fstream>

namespace desktop {
struct Projection {
    float x[3],y[3],z[3];
    Projection(float yaw,float pitch) {
        float c=std::cos(yaw),s=std::sin(yaw),a=std::cos(pitch),b=std::sin(pitch);
        x[0]=c; x[1]=0; x[2]=s;
        y[0]=b*s; y[1]=a; y[2]=-b*c;
        z[0]=-a*s; z[1]=b; z[2]=a*c;
    }
    void cube(Viewer& ui) const {
        std::vector<Face> faces;
        for (int i=0;i<3;++i) {
            if (std::abs(z[i])<.001f) continue;
            int sign=z[i]<0?1:-1,u=(i+1)%3,v=(i+2)%3;
            faces.push_back({50+22*sign*x[i],44+22*sign*y[i],22*x[u],22*y[u],22*x[v],22*y[v],i,sign});
        }
        ui.set_faces(std::make_shared<Rows<Face>>(std::move(faces)));
    }
};
// Bucket edges by screen row so each projected point tests only nearby edges.
struct Lasso {
    std::vector<std::vector<StrokeEdge>> rows;
    explicit Lasso(const std::vector<StrokeEdge>& edges,float height):rows(size_t(std::ceil(height))) {
        for (auto edge:edges) {
            if (edge.y0>edge.y1) {std::swap(edge.x0,edge.x1);std::swap(edge.y0,edge.y1);}
            if (edge.y0==edge.y1) continue;
            for (int y=std::max(0,int(std::floor(edge.y0)));y<edge.y1 && y<int(rows.size());++y)
                rows[y].push_back(edge);
        }
    }
    bool contains(float x,float y) const {
        if (y<0 || y>=rows.size()) return false;
        bool inside=false;
        for (auto e:rows[size_t(y)]) {
            if (y>=e.y0 && y<e.y1 && x<e.x0+(e.x1-e.x0)*(y-e.y0)/(e.y1-e.y0)) inside=!inside;
        }
        return inside;
    }
};
inline bool combineSelection(int operation,bool previous,bool inside) {
    if (operation>0) return previous || inside;
    if (operation<0) return previous && !inside;
    return inside;
}
struct Edits {
    std::vector<bool> erased,selected;
    std::vector<std::vector<unsigned>> undo;
    int marked{},removed{};
    std::string revision;
    void select(const PreviewMesh& cloud,Viewer& ui,float x0,float y0,float x1,float y1,const Lasso* lasso=nullptr) {
        Projection p(ui.get_yaw(),ui.get_pitch());
        float w=ui.get_view_width(),h=ui.get_view_height(),s=.47f*std::min(w,h)*ui.get_zoom();
        float rx=std::max(1.f,std::abs(x1-x0)/2),ry=std::max(1.f,std::abs(y1-y0)/2);
        bool ellipse=ui.get_tool()==2;
        const int operation=ui.get_selection_op();
        float dx=ui.get_dx(),dy=ui.get_dy();
        marked=0;
        for (size_t i=0;i<cloud.vertices.size();++i) {
            if (erased[i]) continue;
            auto v=cloud.vertices[i];
            auto dot=[&](const float* a){return a[0]*v.x+a[1]*v.y+a[2]*v.z;};
            float x=s*dot(p.x)+w/2,y=s*dot(p.y)+h/2;
            bool inside;
            if (lasso) inside=lasso->contains(x+dx,y+dy);
            else {
                x=(x-(x0+x1)/2)/rx;y=(y-(y0+y1)/2)/ry;
                inside=ellipse?x*x+y*y<=1:std::abs(x)<=1 && std::abs(y)<=1;
            }
            selected[i]=combineSelection(operation,selected[i],inside);
            marked+=selected[i];
        }
    }
    void change(int action) {
        if (action==1 && marked) {
            if (size_t(removed+marked)==erased.size()) return;
            auto& batch=undo.emplace_back();
            for (unsigned i=0;i<selected.size();++i) if (selected[i]) {
                erased[i]=true;batch.push_back(i);
            }
            removed+=marked;
        } else if (action==2 && !undo.empty()) {
            for (auto i:undo.back()) {erased[i]=false;--removed;}
            undo.pop_back();
        }
        selected.assign(erased.size(),false);marked=0;
    }
    std::shared_ptr<PreviewMesh> preview(const PreviewMesh& cloud) {
        size_t n=cloud.vertices.size();
        if (erased.size()!=n) {
            if (removed) throw std::runtime_error(tr(S::err_point_count));
            *this={};erased.resize(n);selected.resize(n);
        }
        auto result=std::make_shared<PreviewMesh>();
        size_t stride=(n-removed+999999)/1000000;
        result->vertices.reserve((n-removed+stride-1)/stride);
        size_t j=0;
        for (size_t i=0;i<n;++i) {
            if (erased[i] || j++%stride) continue;
            auto v=cloud.vertices[i];
            if (selected[i]) v.rgb=0x189fff;
            result->vertices.push_back(v);
        }
        return result;
    }
};
struct Layer {
    fs::path file,poses,dense;
    Images input;
    Edits edits;
    size_t count{};
    std::string id;
    void inspectCount() {
        if (count) return;
        std::ifstream in(file,std::ios::binary);
        std::string line;
        for (int i=0;i<20 && std::getline(in,line);++i) {
            std::istringstream fields(line);
            std::string tag,kind;size_t n;
            if (fields>>tag>>kind>>n && tag=="element" && kind==(mesh()?"face":"vertex")) {
                count=n;return;
            }
            if (line.starts_with("end_header")) break;
        }
    }
    Placement placement;
    std::vector<Placement> history;
    bool textured() const {return file.extension()==".glb";}
    bool mesh() const {return file.filename()=="mesh.ply" || textured();}
    std::string label() const {
        if (textured()) return tr(S::model)+std::string(" · GLB");
        if (mesh()) return tr(S::model);
        if (file.filename()=="sparse.ply") return tr(S::sparse_cloud);
        if (file.filename()=="dense.ply") return tr(S::dense_cloud);
        return utf8(file.filename());
    }
};
struct Layers {
    Viewer& ui;
    std::vector<Layer> items;
    int active=-1;
    void refresh() {
        std::vector<Field> labels;
        for (auto& item:items) {
            item.inspectCount();
            if (item.id.empty()) item.id=std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
            auto n=std::to_string(item.count-item.edits.removed);
            for (int i=int(n.size())-3;i>0;i-=3) n.insert(i," ");
            labels.push_back({Text(item.label()),Text(n)});
        }
        ui.set_layers(std::make_shared<Rows<Field>>(std::move(labels)));
        ui.set_layer(active);
    }
    int add(Layer layer) {
        if (!fs::is_regular_file(layer.file)) return -1;
        for (size_t i=0;i<items.size();++i) {
            if (items[i].file==layer.file) return int(i);
        }
        items.push_back(std::move(layer));refresh();return int(items.size()-1);
    }
    int results(const fs::path& poses,const fs::path& dense,Images p) {
        add({poses/"sparse.ply"});
        return add({dense/"dense.ply",poses,dense,std::move(p)});
    }
    static std::vector<Layer> discover(const fs::path& dir,Images p) {
        std::vector<Layer> items;
        auto add=[&](Layer layer) {
            if (!fs::is_regular_file(layer.file)) return;
            layer.inspectCount();
            items.push_back(std::move(layer));
        };
        auto results=[&](const fs::path& poses,const fs::path& dense,Images input) {
            add({poses/"sparse.ply"});
            add({dense/"dense.ply",poses,dense,std::move(input)});
        };
        results(dir,dir,p);
        std::vector<fs::path> folders;
        for (auto& e:fs::directory_iterator(dir)) {
            auto path=e.path();
            if (utf8(path.filename()).starts_with("surface-") || utf8(path.filename()).starts_with("run-"))
                folders.push_back(path);
        }
        std::sort(folders.begin(),folders.end());
        for (const auto& path:folders) {
            auto input=p;
            if (fs::exists(path/"input/project.json")) input=std::make_shared<Project>(loadProject(path/"input"));
            results(path/"poses",path/"dense",input);
            add({path/"mesh/mesh.ply"});
            if (fs::exists(path/"export/model.glb")) {
                Layer glb{path/"export/model.glb"};
                if (!items.empty()) glb.count=items.back().count;
                add(std::move(glb));
            }
        }
        return items;
    }
};
inline fs::path settingsPath() {
#ifdef _WIN32
    if (auto home=_wgetenv(L"LOCALAPPDATA")) return fs::path(home)/"UowRum/panels.txt";
#else
    if (auto home=std::getenv("XDG_CONFIG_HOME")) return fs::path(home)/"UowRum/panels.txt";
    if (auto home=std::getenv("HOME")) return fs::path(home)/".config/UowRum/panels.txt";
#endif
    return {};
}
inline void panels(Viewer& ui,const fs::path& path,bool save) {
    if (path.empty()) return;
    if (save) {
        std::error_code ec;
        fs::create_directories(path.parent_path(),ec);
        std::ofstream(path)<<ui.get_sidebar()<<' '<<ui.get_film()<<' '<<ui.get_right_side()<<' '
                           <<ui.get_side_size()<<' '<<ui.get_info_size()<<' '<<ui.get_film_size()<<' '
                           <<ui.get_vsync()<<' '<<languages[activeLanguage].code<<'\n';
    } else {
        bool side,film,right;
        float width,info,height;
        std::ifstream in(path);
        if (in>>side>>film>>right>>width>>info>>height &&
            width>=220 && info>=64 && height>=148 && std::max({width,info,height})<20000) {
            ui.set_sidebar(side);ui.set_film(film);ui.set_right_side(right);
            ui.set_side_size(width);ui.set_info_size(info);ui.set_film_size(height);
            // Files written before 0.6 end here.
            bool vsync;std::string language;
            if (in>>vsync>>language) {ui.set_vsync(vsync);activeLanguage=findLanguage(language);}
        }
    }
}
}
