#pragma once
#include "document.hpp"

namespace desktop {
struct Registration {
    Json cams=Json::array();
    std::vector<size_t> ids;
    fs::path poses;
    bool stale=false;
    void load(Viewer& ui,Workspace& workspace,Images photos,fs::path path,std::vector<size_t> inputs,bool outdated=false) {
        poses=path;ids=std::move(inputs);stale=outdated;
        cams=Json::array();
        std::vector<int> state(photos->views.size());
        std::vector<Field> pairs;
        if (!poses.empty() && fs::is_regular_file(poses/"cameras.json")) {
            auto data=readJson(poses/"cameras.json").at("cameras");
            if (ids.empty() && data.size()==photos->views.size())
                for (size_t i=0;i<data.size();++i) ids.push_back(i);
            if (ids.size()==data.size()) {
                for (size_t i=0;i<data.size();++i) {
                    auto id=ids[i];
                    if (id>=state.size() || data[i].at("file")!=utf8(photos->views[id].photo.filename())) continue;
                    state[id]=stale?2:data[i].at("registered").get<bool>()?1:-1;
                    if (state[id]==1) {
                        auto& c=data[i];
                        if (c.at("R").size()!=9 || c.at("t").size()!=3) continue;
                        c["index"]=id;cams.push_back(c);
                    }
                }
                auto csv=poses.parent_path()/"pairs/pairs.csv";
                std::ifstream in(csv);
                std::string line;std::getline(in,line);
                while (std::getline(in,line)) {
                    std::replace(line.begin(),line.end(),',',' ');
                    size_t a,b,fa,fb,m,f;
                    if (!(std::istringstream(line)>>a>>b>>fa>>fb>>m>>f) || !a || !b || a>ids.size() || b>ids.size()) continue;
                    pairs.push_back({Text(data[a-1].at("file").get<std::string>()+"  ↔  "+data[b-1].at("file").get<std::string>()),
                                     Text(std::to_string(m)+" / "+std::to_string(f))});
                }
            }
        }
        ui.set_pairs(std::make_shared<Rows<Field>>(std::move(pairs)));
        workspace.poses(state);
    }
    void restore(Viewer& ui,Workspace& workspace,Document& doc) {
        for (auto it=doc.runs.rbegin();it!=doc.runs.rend();++it) if (!it->contains("source") && it->at("stage")>=1) {
            auto inputs=it->at("inputs").get<std::vector<size_t>>();
            bool old=it->value("revision",0u)!=doc.revision;
            for (auto i:inputs) if (i<doc.disabled.size() && doc.disabled[i]) old=true;
            load(ui,workspace,doc.photos,local(doc.work(),it->at("id"))/"poses",inputs,old);
            return;
        }
        auto path=doc.work();
        load(ui,workspace,doc.photos,path,{});
    }
    std::shared_ptr<PreviewMesh> cameraScene() const {
        auto scene=std::make_shared<PreviewMesh>();
        for (auto& c:cams) {
            auto r=c.at("R").get<std::array<double,9>>();
            auto t=c.at("t").get<std::array<double,3>>();
            auto& v=scene->vertices.emplace_back();
            auto axis=[&](int k){return float(-t[0]*r[k]-t[1]*r[k+3]-t[2]*r[k+6]);};
            v={axis(0),axis(1),axis(2),0xffcf8e};
            scene->center[0]+=v.x;scene->center[1]+=v.y;scene->center[2]+=v.z;
        }
        for (auto& x:scene->center) x/=std::max<size_t>(1,cams.size());
        scene->radius=1e-8;
        for (auto& v:scene->vertices) {
            v.x-=scene->center[0];v.y-=scene->center[1];v.z-=scene->center[2];
            scene->radius=std::max(scene->radius,double(std::hypot(v.x,v.y,v.z)));
        }
        scene->radius*=1.15;
        for (auto& v:scene->vertices) {v.x/=scene->radius;v.y/=scene->radius;v.z/=scene->radius;}
        return scene;
    }
    void project(Viewer& ui,const PreviewMesh& model,const fs::path& layer) const {
        std::vector<CameraPin> pins;
        Projection p(ui.get_yaw(),ui.get_pitch());
        float w=ui.get_view_width(),h=ui.get_view_height();
        auto scale=.47*std::min(w,h)*ui.get_zoom()/model.radius;
        if ((layer.empty() || layer==poses/"sparse.ply") && !stale) for (const auto& camera:cams) {
            auto r=camera.at("R").get<std::array<double,9>>();
            auto t=camera.at("t").get<std::array<double,3>>();
            auto project=[&](double u,double v,double z) {
                double x=w*.5+ui.get_dx(),y=h*.5+ui.get_dy();
                for (int k=0;k<3;++k) {
                    double world=(u-t[0])*r[k]+(v-t[1])*r[k+3]+(z-t[2])*r[k+6]-model.center[k];
                    x+=scale*world*p.x[k];y+=scale*world*p.y[k];
                }
                return std::array<float,2>{float(x),float(y)};
            };
            auto a=project(0,0,0);
            double z=model.radius*.12;
            double u=z*camera.value("width",1.)/(2*std::max(1.,camera.value("fx",1.)));
            auto b=project(-u,0,z),c=project(u,0,z);
            if (std::hypot(b[0]-c[0],b[1]-c[1])<3) {b=project(0,-u,z);c=project(0,u,z);}
            pins.push_back({a[0],a[1],b[0],b[1],c[0],c[1],camera.at("index").get<int>()});
        }
        ui.set_pins(std::make_shared<Rows<CameraPin>>(std::move(pins)));
    }
};
}
