#pragma once
// Projects of the phone as packages of the desktop program and back.
#include "../desktop/packed.hpp"
#include <algorithm>

namespace exchange {
using namespace ur;
using desktop::Json;
constexpr int stages=6;

inline fs::path marker(const fs::path& run,int k) { return run/("done-"+std::to_string(k)); }
inline int completed(const fs::path& run) {
    int k=0;
    while (k<stages && fs::exists(marker(run,k+1))) ++k;
    return k;
}
inline std::vector<std::string> names(const Project& p) {
    std::vector<std::string> list;
    for (const auto& v:p.views) list.push_back(utf8(v.photo.filename())+(v.mask?"|"+utf8(v.mask->filename()):""));
    return list;
}
// Photographs for the calculation. Masks lie next to them as NAME_msk.png; an incomplete set is an error.
inline Project chosen(const fs::path& photos,bool table,const std::vector<std::string>& excluded) {
    ScanOptions options;
    options.photos=photos;
    auto found=scanDirectory(options);
    std::erase_if(found.views,[&](const View& v){return std::ranges::find(excluded,utf8(v.photo.filename()))!=excluded.end();});
    found.matched=size_t(std::ranges::count_if(found.views,[](const View& v){return v.mask.has_value();}));
    const bool masks=found.matched>0;
    return selectPhotos(std::move(found),table?Mode::turntable:Mode::object,masks);
}
inline size_t elements(const fs::path& ply,const std::string& kind) {
    std::ifstream in(ply,std::ios::binary);
    std::string line;
    for (int i=0;i<40 && std::getline(in,line) && !line.starts_with("end_header");++i)
        if (line.starts_with("element "+kind+" ")) return size_t(std::stoull(line.substr(9+kind.size())));
    return 0;
}

// The name of dest becomes the name of the project.
inline void pack(const fs::path& photos,const fs::path& run,bool table,const std::vector<std::string>& excluded,const fs::path& dest,Progress progress={}) {
    desktop::TempFolder temp;
    ScanOptions options;
    options.photos=photos;
    const Project all{table?Mode::turntable:Mode::object,scanDirectory(options).views};
    saveProject(all,temp.dir/"input");
    auto input=desktop::readJson(temp.dir/"input/project.json");
    desktop::Bundle::Files files;
    std::vector<bool> disabled;
    std::vector<size_t> enabled;
    for (size_t i=0;i<all.views.size();++i) {
        const auto& v=all.views[i];
        auto& row=input["views"][i];
        row["id"]=i;
        auto add=[&](const std::string& group,const fs::path& file) {
            const auto key=group+"/"+std::to_string(i)+"/"+utf8(file.filename());
            files[group][key]=file;
            return key;
        };
        row["photo"]=add("images",v.photo);
        if (v.mask) row["mask"]=add("masks",*v.mask);
        disabled.push_back(std::ranges::find(excluded,utf8(v.photo.filename()))!=excluded.end());
        if (!disabled.back()) enabled.push_back(i);
    }
    Json doc{{"input",input},{"disabled",disabled},{"revision",0},{"runs",Json::array()},{"layers",Json::array()}};
    const int done=completed(run);
    std::vector<size_t> inputs;
    bool known=done>0,masks=false;
    if (known) for (const auto& v:loadProject(run/"input").views) {
        const auto it=std::ranges::find(all.views,v.photo.filename(),[](const View& x){return x.photo.filename();});
        known&=it!=all.views.end();
        masks|=v.mask.has_value();
        inputs.push_back(size_t(it-all.views.begin()));
    }
    if (known) {
        const auto id="run-"+desktop::serial();
        Json seconds=Json::array();
        for (int k=1;k<=done;++k) {
            int64_t value=0;
            std::ifstream(marker(run,k))>>value;
            seconds.push_back(value);
        }
        // Parameters of reconstruct in core.cpp; the desktop takes its defaults for the rest.
        doc["runs"].push_back(Json{{"id",id},{"pipeline",2},{"stage",done},{"inputs",inputs},{"revision",0},{"masks",masks},
            {"status",done==stages?"done":"checkpoint"},{"seconds",seconds},{"pairWindow",table?2:inputs.size()<=100?0:5},{"pairing",2},
            {"depthSide",1600},{"meshQuality",4},{"refine",1},{"maxFaces",2500000},{"photoColors",true},{"texture",4096}});
        // Leftovers of a stage in work are not taken.
        const auto take=[&](int step,const char* folder,auto good) {
            if (done<step || !fs::is_directory(run/folder)) return;
            for (const auto& e:fs::recursive_directory_iterator(run/folder)) {
                if (!e.is_regular_file() || !good(e.path().filename())) continue;
                files[desktop::category(e.path())][id+"/"+utf8(e.path().lexically_relative(run))]=e.path();
            }
        };
        const auto any=[](const fs::path&){return true;};
        take(1,"pairs",any);
        take(1,"poses",[&](const fs::path& f){return done>=2 || f!="sparse.ply";});
        take(3,"dense",[&](const fs::path& f){return done>=4 || (f!="dense.ply" && f!="dense.json");});
        take(5,"mesh",any);
        take(6,"export",any);
        const auto first=std::stoull(desktop::serial());
        const auto layer=[&](int step,const std::string& file,size_t count,bool sources) {
            if (done<step || !fs::is_regular_file(run/file)) return;
            Json rec{{"id",std::to_string(first+size_t(step))},{"file",id+"/"+file},{"count",count}};
            if (sources) { rec["poses"]=id+"/poses";rec["dense"]=id+"/dense";rec["inputs"]=inputs; }
            doc["layers"].push_back(std::move(rec));
        };
        layer(2,"poses/sparse.ply",elements(run/"poses/sparse.ply","vertex"),false);
        layer(4,"dense/dense.ply",elements(run/"dense/dense.ply","vertex"),true);
        layer(5,"mesh/mesh.ply",elements(run/"mesh/mesh.ply","face"),false);
        layer(6,"export/model.glb",elements(run/"mesh/mesh.ply","face"),false);
        // Results of another set of photographs are kept, but not continued.
        if (inputs!=enabled) doc["revision"]=1;
    }
    auto manifest=temp.dir/"project"/dest.stem();
    manifest+=".uow";
    desktop::Bundle bundle;
    bundle.publish(manifest,doc,files,progress.range(0,.6));
    desktop::packProject(manifest,dest,progress.range(.6,1));
}

struct Imported { std::string name;bool table{};std::vector<std::string> excluded; };
// photos and run must be empty or absent.
inline Imported unpack(const fs::path& source,const fs::path& photos,const fs::path& run,Progress progress={}) {
    desktop::TempFolder temp;
    const auto manifest=desktop::unpackProject(source,temp.dir/"package",progress.range(0,.4));
    const auto doc=desktop::readUow(manifest);
    const auto& views=doc.at("input").at("views");
    const auto disabled=doc.at("disabled").get<std::vector<bool>>();
    const auto off=[&](size_t i){return i<disabled.size() && disabled[i];};
    Imported result{utf8(manifest.stem()),doc.at("input").at("mode")=="turntable",{}};
    // Every file of the archives: where it is and where it goes.
    struct Item { std::string group,key;fs::path target; };
    std::vector<Item> items;
    bool same=true,masks=!views.empty();
    std::vector<std::string> called;
    std::set<std::string> used;
    for (size_t i=0;i<views.size();++i) masks&=off(i) || views[i].contains("mask");
    for (size_t i=0;i<views.size();++i) {
        const auto key=views[i].at("photo").get<std::string>();
        const auto original=desktop::local("x",key).filename();
        auto name=original;
        const auto folded=[](const fs::path& p) { auto s=utf8(p.stem());for (auto& c:s) if (c>='A' && c<='Z') c+='a'-'A';return s; };
        // Photographs of different folders may have the same name; here they lie together.
        for (int k=2;!used.insert(folded(name)).second;++k) {
            same=false;
            name=original.stem();
            name+="-"+std::to_string(k);
            name+=original.extension();
        }
        items.push_back({"images",key,photos/name});
        if (masks && views[i].contains("mask")) {
            auto mask=photos/name.stem();
            mask+="_msk.png";
            items.push_back({"masks",views[i].at("mask").get<std::string>(),mask});
        }
        called.push_back(utf8(name));
        if (off(i)) result.excluded.push_back(called.back());
    }
    // The newest calculation of the chosen photographs. The phone keeps them in the order of names.
    std::vector<size_t> enabled;
    for (size_t i=0;i<called.size();++i) if (!off(i)) enabled.push_back(i);
    same&=std::ranges::is_sorted(enabled,{},[&](size_t i){return called[i];});
    const Json* base=nullptr;
    const Json* surface=nullptr;
    for (const auto& r:doc.at("runs")) {
        if (r.value("pipeline",0)!=2 || r.contains("parent") || r.value("revision",0u)!=doc.value("revision",0u) ||
            r.at("inputs").get<std::vector<size_t>>()!=enabled) continue;
        if (r.contains("source")) surface=&r;
        else { base=&r;surface=nullptr; }
    }
    int stage=same && base?std::clamp(base->at("stage").get<int>(),0,stages):0;
    if (stage) {
        const auto collect=[&](const Json& r,bool faces,bool rest) {
            const auto prefix=r.at("id").get<std::string>()+"/";
            for (const auto& [group,info]:doc.at("archives").items()) for (const auto& [key,record]:info.at("files").items()) {
                if (!key.starts_with(prefix)) continue;
                const auto rel=key.substr(prefix.size());
                const bool face=rel.starts_with("mesh/") || rel.starts_with("export/");
                if (face?faces:rest) items.push_back({group,key,desktop::local(run,rel)});
            }
        };
        const bool other=surface && stage>=4 && surface->at("stage").get<int>()>=5;
        collect(*base,!other,true);
        if (other) { collect(*surface,true,false);stage=std::clamp(surface->at("stage").get<int>(),5,stages); }
    }
    std::ranges::stable_sort(items,{},&Item::group);
    const auto entry=[&](const Item& item) -> const Json& { return doc.at("archives").at(item.group).at("files").at(item.key); };
    uint64_t total=1,finished=0;
    for (const auto& item:items) total+=entry(item).at("size").get<uint64_t>();
    std::unique_ptr<desktop::Archive> archive;
    std::string opened;
    for (const auto& item:items) {
        if (opened!=item.group) {
            opened=item.group;
            archive=std::make_unique<desktop::Archive>(desktop::local(manifest.parent_path()/"cache",
                doc.at("archives").at(opened).at("file").get<std::string>()),false);
        }
        const auto end=finished+entry(item).at("size").get<uint64_t>();
        archive->extract(entry(item),item.target,progress.range(.4+.6*double(finished)/double(total),.4+.6*double(end)/double(total)));
        finished=end;
    }
    fs::create_directories(photos);
    if (stage) {
        saveProject(chosen(photos,result.table,result.excluded),run/"input");
        const auto seconds=base->value("seconds",Json::array());
        for (int k=1;k<=stage;++k) {
            std::ofstream out(marker(run,k),std::ios::binary);
            out<<(size_t(k)<=seconds.size()?seconds[size_t(k-1)].get<int64_t>():0)<<'\n';
        }
    }
    progress(1);
    return result;
}
}
