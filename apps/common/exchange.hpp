#pragma once
// Projects of the phone as packages of the desktop program and back.
// A package that came from elsewhere stays in "origin" beside the results: the phone shows only the
// newest calculation, everything else returns with the project unchanged.
#include "packed.hpp"
#include "placement.hpp"
#include "stages.hpp"
#include <algorithm>

namespace exchange {
using namespace ur;
using app::Json;
constexpr int stages=6;

inline Mode modeOf(const std::string& name) { return name=="turntable"?Mode::turntable:name=="environment"?Mode::environment:Mode::object; }
inline fs::path marker(const fs::path& run,int k) { return run/("done-"+std::to_string(k)); }
inline fs::path originOf(const fs::path& run) { return run.parent_path()/"origin"; }
inline fs::path orderOf(const fs::path& photos) { return photos.parent_path()/"order.json"; }
// Pairs of the former calculation while the new one compares photographs.
inline fs::path earlierOf(const fs::path& run) { return run.parent_path()/"earlier"; }
// Parameters of the stages chosen by the user; empty for the defaults.
inline fs::path qualityOf(const fs::path& run) { return run.parent_path()/"quality.json"; }
inline Json quality(const fs::path& run) { return fs::exists(qualityOf(run))?app::readJson(qualityOf(run)):Json::object(); }
// Photographs of the present calculation; they stay where they are.
inline fs::path inputOf(const fs::path& run) { return run/"input.uow"; }
inline void saveInput(const Project& p,const fs::path& run) {
    fs::create_directories(run);
    app::writeUow(inputOf(run),{{"schema",3},{"input",Json::from_msgpack(encodeProject(p,fs::absolute(run).lexically_normal()))}});
}
inline Project loadInput(const fs::path& run) {
    return decodeProject(Json::to_msgpack(app::readUow(inputOf(run)).at("input")),fs::absolute(run));
}
// Phones kept descriptions as JSON before version 0.7.2. folder: of the project.
inline void modernize(const fs::path& folder,const fs::path& run) {
    if (const auto old=folder/"project.json";fs::exists(old)) {
        auto doc=app::readJson(old);
        doc["schema"]=3;
        if (!fs::exists(folder/"project.uow")) app::writeUow(folder/"project.uow",doc);
        fs::remove(old);
    }
    if (const auto old=run/"input/project.json";fs::exists(old)) {
        if (!fs::exists(inputOf(run))) saveInput(decodeProject(Json::to_msgpack(app::readJson(old)),fs::absolute(run/"input")),run);
        fs::remove_all(run/"input");
    }
}
inline int completed(const fs::path& run) {
    int k=0;
    while (k<stages && fs::exists(marker(run,k+1))) ++k;
    return k;
}
// Stage that writes a file of a calculation, zero for notes of the phone.
inline int stageOf(const fs::path& relative) {
    const auto top=*relative.begin(),name=relative.filename();
    if (name.extension()==".erased" || name=="placement.json") return 0;
    return top=="pairs"?1:top=="poses"?(name=="sparse.ply"?2:1):top=="dense"?(name=="dense.ply" || name=="dense.json"?4:3):top=="mesh"?5:top=="export"?6:0;
}
inline std::vector<std::string> names(const Project& p) {
    std::vector<std::string> list;
    for (const auto& v:p.views) list.push_back(utf8(v.photo.filename())+(v.mask?"|"+utf8(v.mask->filename()):""));
    return list;
}
// Finished stages that fit the parameters chosen now. Results of the others stay until the next calculation.
inline int current(const fs::path& run) {
    const int done=completed(run);
    const auto chosen=quality(run);
    if (!done || chosen.empty() || !fs::exists(run/"parameters.json")) return done;
    auto made=app::readJson(run/"parameters.json");
    made["stage"]=done;
    return app::usableStages(made,chosen,app::upgradeQuality(chosen),modeOf(made.at("mode")));
}
// Photographs in the order of the project they came with, new ones after them by name.
inline std::vector<View> ordered(const fs::path& photos) {
    ScanOptions options;
    options.photos=photos;
    auto views=scanDirectory(options).views;
    if (!fs::exists(orderOf(photos))) return views;
    const auto order=app::readJson(orderOf(photos)).get<std::vector<std::string>>();
    std::ranges::stable_sort(views,{},[&](const View& v){return std::ranges::find(order,utf8(v.photo.filename()))-order.begin();});
    return views;
}
// Photographs for the calculation. Masks lie next to them as NAME_msk.png; an incomplete set is an error.
inline Project chosen(const fs::path& photos,Mode mode,const std::vector<std::string>& excluded) {
    Scan found;
    found.views=ordered(photos);
    std::erase_if(found.views,[&](const View& v){return std::ranges::find(excluded,utf8(v.photo.filename()))!=excluded.end();});
    found.matched=size_t(std::ranges::count_if(found.views,[](const View& v){return v.mask.has_value();}));
    const bool masks=found.matched>0;
    return selectPhotos(std::move(found),mode,masks);
}
// Choices made on the desktop hold on the phone, without them the common defaults.
inline Json parameters(const fs::path& run,const Project& p) {
    const auto saved=quality(run);
    return app::runParameters(app::upgradeQuality(saved),p.mode,p.views.size());
}
// Before a calculation: the results to go on from and the parameters of the remaining stages.
inline Json prepare(const Project& p,const fs::path& run,bool fresh) {
    int done=fresh?0:completed(run);
    if (done && names(loadInput(run))!=names(p)) done=0;
    if (done) done=current(run);
    const auto wanted=parameters(run,p);
    Json cfg=wanted;
    if (!done) {
        const auto pairs=run/"pairs";
        if (fs::exists(marker(run,1)) && fs::exists(run/"parameters.json") && !fs::exists(pairs/"inputs.json")) {
            const auto old=loadInput(run);
            // The list was not kept yet. Files of photographs that are newer may be others under the same names.
            const auto made=fs::last_write_time(marker(run,1));
            if (std::ranges::all_of(old.views,[&](const View& v) {
                std::error_code ec;
                const auto time=fs::last_write_time(v.photo,ec);
                return !v.mask && (ec || time<=made);
            })) app::describePairs(pairs,old,app::readJson(run/"parameters.json"));
        }
        if (fs::exists(pairs/"inputs.json")) {
            fs::remove_all(earlierOf(run));
            fs::rename(pairs,earlierOf(run));
        }
        fs::remove_all(run);
        fs::create_directories(run);
        saveInput(p,run);
    } else {
        if (fs::exists(run/"parameters.json")) cfg=app::readJson(run/"parameters.json");
        cfg["stage"]=done;
        app::updateRun(cfg,wanted);
        for (int k=done+1;k<=stages;++k) fs::remove(marker(run,k));
        if (fs::exists(run/"link.json")) {
            // As on the desktop: the former run stays, another surface is made from its cloud.
            const auto link=app::readJson(run/"link.json");
            if (done<link.at("stage").get<int>()) {
                fs::remove(run/"link.json");
                if (done>=4 && link.contains("cloud")) app::writeJson(run/"link.json",
                    {{"run",link.at("run")},{"stage",done},{"cloud",link.at("cloud")},{"source",link.at("cloud")},{"editRevision",link.at("editRevision")}});
            }
        }
    }
    const char* kinds[]{"object","turntable","environment"};
    cfg["mode"]=kinds[p.mode==Mode::object?0:p.mode==Mode::turntable?1:2];
    cfg["inputs"]=std::vector<int>(p.views.size());
    app::writeJson(run/"parameters.json",cfg);
    return cfg;
}
inline std::vector<bool> readErased(const fs::path& file) {
    std::ifstream in(file,std::ios::binary);
    const std::string bytes{std::istreambuf_iterator<char>(in),{}};
    std::vector<bool> list;
    for (char c:bytes) list.push_back(c!=0);
    return list;
}
// Points deleted on the desktop: beside the cloud as NAME.erased, one byte for every point.
inline fs::path erasedOf(fs::path cloud) { return cloud.replace_extension(".erased"); }
inline size_t elements(const fs::path& ply,const std::string& kind) {
    std::ifstream in(ply,std::ios::binary);
    std::string line;
    for (int i=0;i<40 && std::getline(in,line) && !line.starts_with("end_header");++i)
        if (line.starts_with("element "+kind+" ")) return size_t(std::stoull(line.substr(9+kind.size())));
    return 0;
}
// Stages check that the cameras belong to the photographs by their names.
inline void rename(const fs::path& cameras,const fs::path& target,const std::vector<std::string>& called) {
    auto doc=app::readJson(cameras);
    auto& list=doc.at("cameras");
    for (size_t i=0;i<list.size() && i<called.size();++i) list[i]["file"]=called[i];
    fs::create_directories(target.parent_path());
    app::writeJson(target,doc);
}

// New masks wait in "target" as NAME_msk.png until the user accepts them.
inline void makeMasks(const fs::path& photos,const fs::path& target,Mode mode,const std::vector<std::string>& excluded,
                      const std::function<Project(const Project&,const fs::path&)>& make) {
    fs::remove_all(target);
    Project project{mode,ordered(photos)};
    std::erase_if(project.views,[&](const View& v){return std::ranges::find(excluded,utf8(v.photo.filename()))!=excluded.end();});
    for (auto& v:project.views) v.mask.reset();
    auto work=target;
    work+=".tmp";
    fs::remove_all(work);
    fs::create_directories(work);
    const auto made=make(project,work/"made");
    for (size_t i=0;i<project.views.size();++i) {
        auto name=project.views[i].photo.stem();
        name+="_msk.png";
        if (!made.views.at(i).mask) throw std::runtime_error("Missing mask");
        fs::rename(*made.views[i].mask,work/name);
    }
    fs::remove_all(work/"made");
    fs::rename(work,target);
}

// The name of dest becomes the name of the project.
inline void pack(const fs::path& photos,const fs::path& run,Mode mode,const std::vector<std::string>& excluded,const fs::path& dest,Progress progress={}) {
    app::TempFolder temp;
    app::Bundle bundle;
    bundle.config={{"archives",Json::object()},{"runs",Json::array()},{"layers",Json::array()}};
    Json note=Json::object(),former=Json::array();
    std::vector<std::string> called;
    const auto origin=originOf(run);
    if (fs::exists(origin/"origin.json")) {
        note=app::readJson(origin/"origin.json");
        called=note.at("photos").get<std::vector<std::string>>();
        bundle.manifest=app::local(origin,note.at("project").get<std::string>());
        bundle.config=app::readUow(bundle.manifest);
        former=bundle.config.at("input").at("views");
    }
    auto& archives=bundle.config["archives"];
    archives.erase("images");
    const Project all{mode,ordered(photos)};
    auto input=Json::from_msgpack(encodeProject(all));
    app::Bundle::Files files;
    std::vector<bool> disabled;
    std::vector<size_t> enabled;
    std::map<size_t,size_t> moved; // numbers in the former project to present ones
    std::vector<std::string> titles;
    bool remasked=false;
    for (size_t i=0;i<all.views.size();++i) {
        const auto& v=all.views[i];
        auto& row=input["views"][i];
        row["id"]=i;
        auto add=[&](const std::string& group,const fs::path& file,const std::string& name) {
            const auto key=group+"/"+std::to_string(i)+"/"+name;
            files[group][key]=file;
            return key;
        };
        const auto old=size_t(std::ranges::find(called,utf8(v.photo.filename()))-called.begin());
        const Json* was=old<called.size()?&former.at(old):nullptr;
        auto title=utf8(v.photo.filename());
        if (was) { moved[old]=i;title=utf8(app::local("x",was->at("photo").get<std::string>()).filename()); }
        titles.push_back(title);
        row["photo"]=add("images",v.photo,title);
        if (v.mask) row["mask"]=add("masks",*v.mask,was && was->contains("mask")?
            utf8(app::local("x",was->at("mask").get<std::string>()).filename()):utf8(v.mask->filename()));
        else if (was && was->contains("mask") && archives.contains("masks") &&
                 fs::exists(app::local(origin/"cache",archives.at("masks").at("file").get<std::string>()))) {
            // Only complete sets of masks are in use on the phone.
            const auto key=was->at("mask").get<std::string>();
            bundle.restore("masks",key);
            row["mask"]=add("masks",app::local(bundle.work(),key),utf8(app::local("x",key).filename()));
        }
        remasked|=was && v.mask && !was->contains("mask");
        disabled.push_back(std::ranges::find(excluded,utf8(v.photo.filename()))!=excluded.end());
        if (!disabled.back()) enabled.push_back(i);
    }
    archives.erase("masks");
    Json doc{{"input",input},{"disabled",disabled},{"revision",bundle.config.value("revision",0u)+(remasked?1u:0u)},{"runs",Json::array()},{"layers",Json::array()}};
    if (const auto q=quality(run);!q.empty()) doc["quality"]=q;
    // Results of photographs that are still here.
    const auto renumber=[&](Json& item) {
        if (!item.contains("inputs")) return true;
        for (auto& i:item["inputs"]) {
            const auto it=moved.find(i.get<size_t>());
            if (it==moved.end()) return false;
            i=it->second;
        }
        return true;
    };
    std::set<std::string> lost;
    for (auto r:bundle.config["runs"]) {
        if (renumber(r)) doc["runs"].push_back(r);
        else lost.insert(r.at("id").get<std::string>());
    }
    for (auto l:bundle.config["layers"]) {
        const auto file=l.at("file").get<std::string>();
        if (!renumber(l) || lost.contains(file.substr(0,file.find('/')))) continue;
        if (l.contains("erased")) {
            const auto key=l.at("erased").get<std::string>();
            bundle.restore("edits",key);
            files["edits"][key]=app::local(bundle.work(),key);
        }
        doc["layers"].push_back(l);
    }

    const int done=completed(run);
    std::vector<size_t> inputs;
    std::vector<std::string> labels;
    bool known=done>0,masks=false,current=true;
    if (known) for (const auto& v:loadInput(run).views) {
        const auto it=std::ranges::find(all.views,v.photo.filename(),[](const View& x){return x.photo.filename();});
        known&=it!=all.views.end();
        if (!known) break;
        masks|=v.mask.has_value();
        current&=v.mask.has_value()==it->mask.has_value();
        inputs.push_back(size_t(it-all.views.begin()));
        labels.push_back(titles[inputs.back()]);
    }
    if (known) {
        // The numbers of a run go up; otherwise the photographs were put in another order.
        known=std::ranges::is_sorted(inputs);
        if (!current) doc["revision"]=doc["revision"].get<unsigned>()+1;
    }
    if (known) {
        auto cfg=fs::exists(run/"parameters.json")?app::readJson(run/"parameters.json"):parameters(run,all);
        Json seconds=Json::array();
        for (int k=1;k<=done;++k) {
            int64_t value=0;
            std::ifstream(marker(run,k))>>value;
            seconds.push_back(value);
        }
        const auto first=std::stoull(app::serial());
        // Files of the stages after "from" up to "to" join the run of this name.
        const auto take=[&](const std::string& id,int from,int to) {
            for (const auto& e:fs::recursive_directory_iterator(run)) {
                const auto rel=e.path().lexically_relative(run);
                const int step=e.is_regular_file()?stageOf(rel):0;
                if (!step || step<=from || step>to) continue;
                auto file=e.path();
                if (file.filename()=="cameras.json") { file=temp.dir/id/rel;rename(e.path(),file,labels); }
                files[app::category(rel)][id+"/"+utf8(rel)]=file;
            }
            const auto layer=[&](int step,const std::string& file,const std::string& kind,const fs::path& counted) {
                if (step<=from || step>to || !fs::is_regular_file(run/file)) return;
                Json rec{{"id",std::to_string(first+size_t(step))},{"file",id+"/"+file},{"count",elements(run/counted,kind)}};
                if (step==4) { rec["poses"]=id+"/poses";rec["dense"]=id+"/dense";rec["inputs"]=inputs; }
                doc["layers"].push_back(std::move(rec));
            };
            layer(2,"poses/sparse.ply","vertex","poses/sparse.ply");
            layer(4,"dense/dense.ply","vertex","dense/dense.ply");
            layer(5,"mesh/mesh.ply","face","mesh/mesh.ply");
            layer(6,"export/model.glb","face","mesh/mesh.ply");
        };
        const auto find=[&](const std::string& id) -> Json* {
            for (auto& r:doc["runs"]) if (!id.empty() && r.at("id")==id) return &r;
            return nullptr;
        };
        const auto fields=[&](Json& r,int from,int to) {
            for (auto [step,key]:app::parameterStages) if (step>from && step<=to && cfg.contains(key)) r[key]=cfg.at(key);
            if (from==0) r["pairing"]=2;
            r["stage"]=to;
            r["status"]=to==stages?"done":"checkpoint";
            r["seconds"]=seconds;
        };
        const auto extend=[&](Json& r,int to) {
            const int from=r.at("stage");
            if (from>=to) return;
            take(r.at("id"),from,to);
            fields(r,from,to);
        };
        // A run that began elsewhere goes on, the phone notes its beginning.
        const Json link=fs::exists(run/"link.json")?app::readJson(run/"link.json"):Json::object();
        if (auto* base=find(link.value("run",""))) {
            const bool split=link.contains("source");
            extend(*base,split?std::min(done,4):done);
            if (split && done>4) {
                auto* surface=find(link.value("surface",""));
                if (!surface) {
                    doc["runs"].push_back(Json{{"id","surface-"+app::serial()},{"pipeline",2},{"stage",4},{"source",link.at("source")},
                        {"revision",doc["revision"]},{"inputs",inputs},{"editRevision",link.at("editRevision")}});
                    surface=&doc["runs"].back();
                }
                extend(*surface,done);
            }
        } else {
            Json r{{"id","run-"+app::serial()},{"pipeline",2},{"stage",0},{"inputs",inputs},
                   {"revision",current?doc["revision"].get<unsigned>():doc["revision"].get<unsigned>()-1},{"masks",masks}};
            extend(r,done);
            doc["runs"].push_back(std::move(r));
        }
    }
    // Groups with new files take the former ones along, the others are copied as they are.
    for (auto& [group,list]:files) {
        if (!archives.contains(group) || group=="images" || group=="masks" || group=="edits") continue;
        bundle.restore(group);
        for (const auto& [key,entry]:archives.at(group).at("files").items()) if (!list.contains(key)) list[key]=app::local(bundle.work(),key);
    }
    auto manifest=temp.dir/"project"/dest.stem();
    manifest+=".uow";
    bundle.publish(manifest,doc,files,progress.range(0,.6));
    app::packProject(manifest,dest,progress.range(.6,1));
}

struct Imported { std::string name,mode;std::vector<std::string> excluded; };
// photos and run must be empty or absent.
inline Imported unpack(const fs::path& source,const fs::path& photos,const fs::path& run,Progress progress={}) {
    const auto origin=originOf(run);
    const auto manifest=app::unpackProject(source,origin,progress.range(0,.4));
    const auto doc=app::readUow(manifest);
    const auto& views=doc.at("input").at("views");
    const auto disabled=doc.at("disabled").get<std::vector<bool>>();
    const auto off=[&](size_t i){return i<disabled.size() && disabled[i];};
    Imported result{utf8(manifest.stem()),doc.at("input").at("mode").get<std::string>(),{}};
    const auto mode=modeOf(result.mode);
    // Every file of the archives: where it is and where it goes.
    struct Item { std::string group,key;fs::path target; };
    std::vector<Item> items;
    bool masks=!views.empty();
    std::vector<std::string> called;
    std::set<std::string> used;
    for (size_t i=0;i<views.size();++i) masks&=off(i) || views[i].contains("mask");
    for (size_t i=0;i<views.size();++i) {
        const auto key=views[i].at("photo").get<std::string>();
        const auto original=app::local("x",key).filename();
        auto name=original;
        const auto folded=[](const fs::path& p) { auto s=utf8(p.stem());for (auto& c:s) if (c>='A' && c<='Z') c+='a'-'A';return s; };
        // Photographs of different folders may have the same name; here they lie together.
        for (int k=2;!used.insert(folded(name)).second;++k) {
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
    std::vector<size_t> enabled;
    for (size_t i=0;i<called.size();++i) if (!off(i)) enabled.push_back(i);
    // The same results that the desktop shows after opening: the best calculation of the chosen
    // photographs, its cloud with the deleted points and the surface made from that cloud.
    const auto saved=doc.value("quality",Json::object());
    const auto chosenQuality=app::upgradeQuality(saved,saved.contains("mesh") && !saved.contains("refine"),mode);
    const auto usable=[&](const Json& r){return app::usableStages(r,saved,chosenQuality,mode);};
    const auto revision=doc.value("revision",0u);
    const auto best=[&](auto fits) {
        const Json* found=nullptr;
        const auto& runs=doc.at("runs");
        for (size_t i=runs.size();i-->0;) {
            const auto& r=runs[i];
            if (r.value("pipeline",0)==2 && !r.contains("parent") && r.value("revision",0u)==revision &&
                r.at("inputs").get<std::vector<size_t>>()==enabled && fits(r) && (!found || usable(r)>usable(*found))) found=&r;
        }
        return found;
    };
    const Json* base=best([](const Json& r){return !r.contains("source");});
    const Json* surface=nullptr;
    const Json* cloud=nullptr;
    std::string edited;
    int stage=base?usable(*base):0;
    const auto id=base?base->at("id").get<std::string>():std::string{};
    if (stage>=4) {
        for (const auto& l:doc.at("layers")) if (l.value("dense","")==id+"/dense") { cloud=&l;break; }
        if (cloud) {
            if (cloud->contains("erased")) edited=cloud->value("editRevision","legacy");
            surface=best([&](const Json& r){return r.contains("source") && r.at("source")==cloud->at("id") && r.value("editRevision","legacy")==edited;});
            if (surface && usable(*surface)<5) surface=nullptr;
            if (!edited.empty()) stage=4;
            if (surface && usable(*surface)>=stage) stage=usable(*surface);
            else surface=nullptr;
        }
    }
    Json link=Json::object();
    if (stage) {
        const auto collect=[&](const std::string& from,int low,int high) {
            for (const auto& [group,info]:doc.at("archives").items()) for (const auto& [key,record]:info.at("files").items()) {
                if (!key.starts_with(from+"/")) continue;
                const auto rel=key.substr(from.size()+1);
                const int step=stageOf(pathFromUtf8(rel));
                if (step>low && step<=high) items.push_back({group,key,app::local(run,rel)});
            }
        };
        collect(id,0,surface?4:stage);
        if (surface) collect(surface->at("id").get<std::string>(),4,stage);
        const int made=base->at("stage");
        // With changed parameters the run itself stays as it was: the desktop also begins another one.
        if (made==stage || (stage>=4 && cloud)) link["run"]=id;
        link["stage"]=stage;
        if (cloud) { link["cloud"]=cloud->at("id");link["editRevision"]=edited; }
        if (cloud && (surface || !edited.empty() || made>stage)) {
            link["source"]=cloud->at("id");
            if (surface && surface->at("stage")==stage) link["surface"]=surface->at("id");
        }
        const auto model=(surface?surface->at("id").get<std::string>():id)+"/export/model.glb";
        for (const auto& l:doc.at("layers")) {
            const auto file=l.at("file").get<std::string>();
            if (l.contains("erased") && (file==id+"/poses/sparse.ply" || &l==cloud))
                items.push_back({"edits",l.at("erased").get<std::string>(),erasedOf(app::local(run,file.substr(id.size()+1)))});
            if (stage==stages && file==model && l.contains("placement")) link["placement"]=l.at("placement");
        }
    }
    std::ranges::stable_sort(items,{},&Item::group);
    const auto entry=[&](const Item& item) -> const Json& { return doc.at("archives").at(item.group).at("files").at(item.key); };
    uint64_t total=1,finished=0;
    for (const auto& item:items) total+=entry(item).at("size").get<uint64_t>();
    std::string opened;
    {
        std::unique_ptr<app::Archive> archive;
        for (const auto& item:items) {
            if (opened!=item.group) {
                opened=item.group;
                archive=std::make_unique<app::Archive>(app::local(origin/"cache",doc.at("archives").at(opened).at("file").get<std::string>()),false);
            }
            const auto end=finished+entry(item).at("size").get<uint64_t>();
            archive->extract(entry(item),item.target,progress.range(.4+.6*double(finished)/double(total),.4+.6*double(end)/double(total)));
            finished=end;
        }
    }
    fs::create_directories(photos);
    app::writeJson(orderOf(photos),called);
    app::writeJson(origin/"origin.json",{{"project",utf8(manifest.filename())},{"photos",called}});
    if (!saved.empty()) app::writeJson(qualityOf(run),chosenQuality);
    // The photographs are kept once.
    for (const char* group:{"images","masks"}) if ((group[0]=='i' || masks) && doc.at("archives").contains(group))
        fs::remove(app::local(origin/"cache",doc.at("archives").at(group).at("file").get<std::string>()));
    if (stage) {
        const auto project=chosen(photos,mode,result.excluded);
        saveInput(project,run);
        std::vector<std::string> labels;
        for (auto i:enabled) labels.push_back(called[i]);
        for (const auto& item:items) if (item.target.filename()=="cameras.json") {
            auto next=item.target;
            next+=".tmp";
            rename(item.target,next,labels);
            fs::rename(next,item.target);
        }
        if (link.contains("placement")) app::writeJson(run/"export/placement.json",link["placement"]);
        link.erase("placement");
        if (link.contains("run")) app::writeJson(run/"link.json",link);
        auto cfg=*base;
        if (surface) for (auto [step,key]:app::parameterStages) if (step>=5 && surface->contains(key)) cfg[key]=surface->at(key);
        cfg["stage"]=stage;
        cfg["mode"]=result.mode;
        app::updateRun(cfg,parameters(run,project));
        app::writeJson(run/"parameters.json",cfg);
        const auto seconds=(surface && surface->contains("seconds")?*surface:*base).value("seconds",Json::array());
        for (int k=1;k<=stage;++k) {
            std::ofstream out(marker(run,k),std::ios::binary);
            out<<(size_t(k)<=seconds.size()?seconds[size_t(k-1)].get<int64_t>():0)<<'\n';
        }
    }
    progress(1);
    return result;
}
}
