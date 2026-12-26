#pragma once
#include "document.hpp"

namespace desktop {
struct Registration {
    Json cams=Json::array();
    std::vector<size_t> ids;
    fs::path poses;
    double cameraRadius=0;
    double markerDepth=0;
    bool stale=false;
    std::vector<int> state;
    std::vector<std::pair<std::string,std::string>> pairLabels;
    void read(Images photos,fs::path path,std::vector<size_t> inputs,bool outdated=false) {
        poses=path;ids=std::move(inputs);stale=outdated;
        cams=Json::array();
        state.assign(photos->views.size(),0);
        pairLabels.clear();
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
                    pairLabels.emplace_back(data[a-1].at("file").get<std::string>()+"  ↔  "+data[b-1].at("file").get<std::string>(),
                                            std::to_string(m)+" / "+std::to_string(f));
                }
            }
        }
        auto rig=cameraScene();
        cameraRadius=cams.empty()?0:rig->radius;
        markerDepth=.14*cameraRadius;
        if (cams.size()>2) {
            std::vector<float> spacing;
            for (const auto& a:rig->vertices) {
                float nearest=2;
                for (const auto& b:rig->vertices) if (&a!=&b)
                    nearest=std::min(nearest,std::hypot(a.x-b.x,a.y-b.y,a.z-b.z));
                spacing.push_back(nearest);
            }
            auto mid=spacing.begin()+spacing.size()/2;
            std::nth_element(spacing.begin(),mid,spacing.end());
            markerDepth=cameraRadius*std::clamp(.55*(*mid),.06,.14);
        }
    }
    void apply(Viewer& ui,Workspace& workspace) {
        std::vector<Field> pairs;
        pairs.reserve(pairLabels.size());
        for (const auto& [label,value]:pairLabels) pairs.push_back({Text(label),Text(value)});
        pairLabels.clear();
        ui.set_pairs(std::make_shared<Rows<Field>>(std::move(pairs)));
        workspace.poses(state);
    }
    void load(Viewer& ui,Workspace& workspace,Images photos,fs::path path,std::vector<size_t> inputs,bool outdated=false) {
        read(photos,path,std::move(inputs),outdated);
        apply(ui,workspace);
    }
    void readProject(const Document& doc) {
        for (auto it=doc.runs.rbegin();it!=doc.runs.rend();++it) if (!it->contains("source") && it->at("stage")>=1) {
            auto inputs=it->at("inputs").get<std::vector<size_t>>();
            bool old=it->value("revision",0u)!=doc.revision;
            for (auto i:inputs) if (i<doc.disabled.size() && doc.disabled[i]) old=true;
            read(doc.photos,local(doc.work(),it->at("id"))/"poses",std::move(inputs),old);
            return;
        }
        auto path=doc.work();
        read(doc.photos,path,{});
    }
    void restore(Viewer& ui,Workspace& workspace,const Document& doc) {
        readProject(doc);
        apply(ui,workspace);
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
    float frameSparse(PreviewMesh& cloud) const {
        if (cams.size()<2 || cameraRadius<1e-6 || cloud.vertices.empty() || cloud.radius<2*cameraRadius) return 1;
        // Keep isolated triangulation outliers from shrinking the entire camera rig.
        const auto rig=cameraScene();
        const auto offset=[&](const PreviewVertex& v){
            return std::array<double,3>{v.x*cloud.radius+cloud.center[0]-rig->center[0],
                                        v.y*cloud.radius+cloud.center[1]-rig->center[1],
                                        v.z*cloud.radius+cloud.center[2]-rig->center[2]};
        };
        double radius=0;
        size_t nearby=0;
        for (auto& v:cloud.vertices) {
            auto [x,y,z]=offset(v);
            double distance=std::hypot(x,y,z);
            radius=std::max(radius,distance);
            if (distance<=cameraRadius) ++nearby;
        }
        // A distant scene photographed from a small baseline should still fit the object.
        if (nearby*5<cloud.vertices.size()) return 1;
        for (auto& v:cloud.vertices) {
            auto [x,y,z]=offset(v);
            v.x=float(x/radius);v.y=float(y/radius);v.z=float(z/radius);
        }
        cloud.center=rig->center;cloud.radius=radius;
        return float(std::clamp(radius/cameraRadius,1.,64.));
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
            const double z=cameraRadius>1e-6?markerDepth:model.radius*.14;
            const double width=camera.value("width",1.),height=camera.value("height",1.);
            const double sx=z/std::max(1.,camera.value("fx",1.)),sy=z/std::max(1.,camera.value("fy",1.));
            const double left=-(camera.value("cx",(width-1)/2)+.5)*sx,right=left+width*sx;
            const double top=-(camera.value("cy",(height-1)/2)+.5)*sy,bottom=top+height*sy;
            auto b=project(left,top,z),c=project(right,top,z);
            auto d=project(right,bottom,z),e=project(left,bottom,z);
            auto up=project((left+right)/2,top-.22*height*sy,z);
            pins.push_back({a[0],a[1],b[0],b[1],c[0],c[1],d[0],d[1],e[0],e[1],
                            up[0],up[1],camera.at("index").get<int>()});
        }
        ui.set_pins(std::make_shared<Rows<CameraPin>>(std::move(pins)));
    }
};
}
