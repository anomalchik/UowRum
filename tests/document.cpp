#include "../apps/desktop/model.hpp"
#include <iostream>
using namespace desktop;
static void require(bool ok) {if(!ok) throw std::runtime_error("document check failed");}
int main(int argc,char**) try {
    PreviewMesh mesh;
    mesh.center={-1,2,4};mesh.radius=4;
    mesh.vertices={{-.5f,-.5f,0},{.5f,-.5f,.25f},{0,.5f,.125f},{0,0,.125f},
                   {.25f,0,.1875f},{0,.25f,.125f},{.2f,0,.9f}};
    mesh.triangles={{0,1,2},{3,4,5},{0,0,1},{0,1,6}};
    require(largestComponent(mesh).size()==3);
    for (int axis=0;axis<3;++axis) for (bool flip:{false,true}) {
        Placement t;
        require(alignBase(t,mesh,{0,1},axis,flip)<1e-10);
        for (int i=0;i<6;++i) {
            auto point=sub(mesh.center,mul(xyz(mesh.vertices[i]),-mesh.radius));
            auto delta=sub(point,mesh.center),after=sub(t.apply(point),t.apply(mesh.center));
            require(std::abs(t.apply(point)[axis])<1e-10 && std::abs(dot(delta,delta)-dot(after,after))<1e-10);
        }
        bool rejected=false;
        try {alignBase(t,mesh,{2},axis,flip);} catch (std::runtime_error&) {rejected=true;}
        require(rejected);
        auto noisy=mesh;noisy.vertices[3].z+=.001f;
        auto error=alignBase(t,noisy,{0,1},axis,flip);
        require(error>0 && error<.01);
    }
    TempFolder temp;
    auto source=temp.dir/"data",zip=temp.dir/"test.zip",dest=temp.dir/"restored";
    auto size=(argc>1?1ull<<32:1ull<<23)+123;
    {std::ofstream f(source,std::ios::binary);f.seekp(size-1);f.put('Z');}
    Json item;
    {Archive a(zip,true);item=a.put(source,"data",true);a.finish();}
    {Archive a(zip,false);a.extract(item,dest);}
    require(fs::file_size(dest)==size && std::ifstream(dest,std::ios::binary).seekg(size-1).get()=='Z');
    std::cout<<"ZIP64 restored "<<size<<" bytes\n";
    Bundle b;
    auto dir=temp.dir/"project.uow";
    if (argc==1) {
        auto interrupted=temp.dir/"interrupted.uow";
        Bundle::Files files{{"images",{{"first",source}}},{"masks",{{"mask",temp.dir/"absent"}}}};
        Json doc{{"input",{{"mode","object"}}}};
        bool aborted=false;
        try {Bundle().publish(interrupted,doc,files);} catch(const fs::filesystem_error&) {aborted=true;}
        require(aborted && !fs::exists(interrupted));
        auto journal=temp.dir/"cache/interrupted.uow.pending.json";
        auto entry=readJson(journal).at("completed").at("images");
        files["masks"]["mask"]=source;
        Bundle().publish(interrupted,doc,files);
        require(!fs::exists(journal) && readUow(interrupted).at("archives").at("images")==entry);
    }
    std::vector<double> progress;
    b.publish(dir,Json::object(),{{"images",{{"first",source}}}},
        {[&](double value){progress.push_back(value);}});
    require(progress.front()==0 && progress.back()==1 && std::is_sorted(progress.begin(),progress.end()));
    require(std::ranges::any_of(progress,[](double p){return p>0 && p<.65;}));
    require(std::ranges::any_of(progress,[](double p){return p>.65 && p<.97;}));
    auto before=readUow(dir);
    if (argc==1) {
        require(b.unpackedSize("images")==size && !b.unpackedSize("masks"));
        bool stopped=false;
        try {
            b.restore("images",{},{[](double p){if (p>0 && p<1) throw std::runtime_error("stop");}});
        } catch (const std::runtime_error&) {stopped=true;}
        require(stopped && fs::is_empty(b.work()));
        progress.clear();
        b.restore("images",{},{[&](double p){progress.push_back(p);}});
        require(progress.front()>0 && progress.front()<1 && progress.back()==1);
        require(std::is_sorted(progress.begin(),progress.end()) && fs::file_size(b.work()/"first")==size);
        // Trimming scratch removes archived depth/dense files while keeping images and the active layer.
        Bundle trimStore;
        trimStore.publish(temp.dir/"trim.uow",Json::object(),
            {{"images",{{"img",source}}},{"depth",{{"run-1/dense/frame-1.pfm",source}}},{"models",{{"run-1/mesh/mesh.ply",source}}}});
        trimStore.restore("images");
        trimStore.restore("depth");
        trimStore.restore("models");
        auto keep=trimStore.work()/"run-1/mesh/mesh.ply";
        auto freed=trimStore.trimScratch(keep);
        require(freed==size && fs::exists(trimStore.work()/"img") && fs::exists(keep));
        require(!fs::exists(trimStore.work()/"run-1/dense/frame-1.pfm"));
        trimStore.restore("depth","run-1/dense/");
        require(fs::file_size(trimStore.work()/"run-1/dense/frame-1.pfm")==size);
    }
    bool failed=false;
    try {b.publish(dir,Json::object(),{{"images",{{"bad",temp.dir/"missing"}}}});} catch (std::exception&) {failed=true;}
    require(failed && readUow(dir)==before);
    if (argc==1) {
        const auto cache=temp.dir/"cache";
        auto inventory=[&] {
            std::set<fs::path> files;
            for (auto& entry:fs::directory_iterator(cache)) files.insert(entry.path());
            return files;
        };
        const auto initial=inventory();
        for (double cutoff:{.3,.97}) {
            bool interrupted=false;
            try {
                b.publish(dir,Json::object(),{{"images",{{"changed",source}}}},
                    {[&](double p){if (p>=cutoff) throw std::runtime_error("interrupted");}});
            } catch (const std::runtime_error&) {interrupted=true;}
            require(interrupted && readUow(dir)==before && inventory()==initial);
        }
        auto external=before;
        external["revision"]=19;
        bool conflict=false;
        try {
            b.publish(dir,Json::object(),{{"images",{{"changed",source}}}},
                {[&](double p){if (p==.97) writeUow(dir,external);}});
        } catch (const std::runtime_error&) {conflict=true;}
        require(conflict && readUow(dir)==external && inventory()==initial);
    }
    for (int offset:{0,3,4,8}) {
        auto bad=temp.dir/"bad.uow";
        fs::copy_file(dir,bad,fs::copy_options::overwrite_existing);
        std::fstream f(bad,std::ios::in|std::ios::out|std::ios::binary);
        int byte=f.seekg(offset).get();f.seekp(offset).put(char(byte^1));f.close();
        bool rejected=false;
        try {readUow(bad);} catch (std::runtime_error&) {rejected=true;}
        require(rejected);
    }
    fs::remove(temp.dir/"cache"/before.at("archives").at("images").at("file").get<std::string>());
    try {b.restore("images");} catch(std::runtime_error&) {return 0;}
    return 1;
} catch(std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
