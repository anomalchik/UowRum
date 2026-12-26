#pragma once
#include "editor.hpp"
#include "archive.hpp"

namespace desktop {
inline std::string str(const Text& s){return std::string(std::string_view(s));}
inline fs::path pathOf(const Text& s){return pathFromUtf8(str(s));}
inline std::string category(const fs::path& file) {
    auto name=file.filename();
    if (name=="sparse.ply") return "sparse";
    if (name=="dense.ply") return "dense";
    if (name=="texture.png") return "textures";
    if (file.extension()==".glb" || name=="mesh.ply" || name=="mesh.json") return "models";
    if (file.extension()==".pfm" || name=="depth.json") return "depth";
    if (file.extension()==".csv") return "matches";
    return "cameras";
}
struct Document {
    Bundle store;
    Images photos;
    std::vector<bool> disabled;
    std::vector<Layer> layers;
    Json runs=Json::array();
    Json quality=Json::object();
    unsigned revision{};
    std::vector<size_t> ids(const Images& input) const {
        std::vector<size_t> values;
        for (auto& v:input->views) {
            auto it=std::ranges::find(photos->views,v.photo,&View::photo);
            if (it==photos->views.end()) throw std::runtime_error(tr(S::err_unknown_shot));
            values.push_back(size_t(it-photos->views.begin()));
        }
        return values;
    }
    void result(const fs::path& file,Images input={}) {
        if (!fs::is_regular_file(file) || std::ranges::find(layers,file,&Layer::file)!=layers.end()) return;
        Layer l{file};
        if (input) {
            l.input=input;l.poses=file.parent_path().parent_path()/"poses";l.dense=file.parent_path();
        }
        l.id=serial();l.inspectCount();layers.push_back(std::move(l));
    }
    void checkpoint(int step,Images input,const fs::path& run) {
        if (step==2) result(run/"poses/sparse.ply");
        if (step==4) result(run/"dense/dense.ply",input);
        if (step==5) result(run/"mesh/mesh.ply");
        if (step==6) {
            Layer glb{run/"export/model.glb"};
            glb.id=serial();glb.count=Glb(glb.file).indices/3;
            layers.push_back(std::move(glb));
        }
        runs.back()["stage"]=step;
        runs.back()["status"]=step==6?"done":"checkpoint";
        if (isProjectFile(store.manifest)) save(store.manifest);
    }
    // A run with changed parameters links the unaffected stages of its parent.
    void inherit(const fs::path& run) {
        auto& cfg=runs.back();
        if (!cfg.contains("parent")) return;
        const auto parent=cfg.at("parent").get<std::string>();
        const auto from=local(work(),parent);
        const int kept=cfg.at("stage");
        const bool surface=cfg.contains("source");
        if (managed()) {
            if (!surface && kept>=2) store.restore("sparse",parent+"/poses/");
            if (!surface && kept>=3) store.restore("depth",parent+"/dense/");
            if (kept>=5) store.restore("models",parent+"/mesh/");
        }
        for (auto& e:fs::recursive_directory_iterator(from)) if (e.is_regular_file()) {
            const auto rel=e.path().lexically_relative(from);
            const auto top=*rel.begin(),name=rel.filename();
            const int step=top=="pairs"?1:top=="poses"?(name=="sparse.ply"?2:1):
                top=="dense"?(name=="dense.ply" || name=="dense.json"?4:3):top=="mesh"?5:7;
            if (step>kept || (surface && step<5) || fs::exists(run/rel)) continue;
            fs::create_directories((run/rel).parent_path());
            std::error_code ec;
            fs::create_hard_link(e.path(),run/rel,ec);
            if (ec) {
                auto temp=run/rel;temp+=".tmp";
                fs::copy_file(e.path(),temp,fs::copy_options::overwrite_existing);
                fs::rename(temp,run/rel);
            }
        }
        if (!surface && kept>=2) result(run/"poses/sparse.ply");
        if (kept>=5) result(run/"mesh/mesh.ply");
        cfg.erase("parent");
    }
    fs::path location;
    bool managed() const {return !store.manifest.empty();}
    fs::path name() const {return isProjectFile(store.manifest)?store.manifest.stem():location.filename();}
    bool draft() const {return location.empty() && photos!=nullptr;}
    fs::path work() const {return managed() || draft()?store.work():location;}
    void load(fs::path source,Progress progress={}) {
        location=source.parent_path();
        store.config=isProjectFile(source)?readUow(source):readJson(source);
        const auto& config=store.config;
        if (config.at("schema")!=3) {
            photos=std::make_shared<Project>(loadProject(location));
            store.config=Json::object();
            progress(1);
            return;
        }
        store.manifest=source;
        auto dir=store.work();
        const auto& manifest=config.at("input");
        if (manifest.at("schema")!=2 || !manifest.at("views").is_array()) throw std::runtime_error(tr(S::err_shot_list));
        for (const auto& v:manifest.at("views")) {
            local(dir,v.at("photo"));
            if (v.contains("mask")) local(dir,v.at("mask"));
        }
        // Restore only referenced input and edit archives. Computation results
        // are materialized on first use by the file-based reconstruction APIs.
        constexpr const char* groups[]{"images","masks","edits","cameras","matches"};
        uint64_t total=0,done=0;
        const auto free=fs::space(dir).available;
        for (auto group:groups) {
            auto bytes=store.unpackedSize(group);
            if (bytes>free-total) throw std::runtime_error(tr(S::err_unpack_space));
            total+=bytes;
        }
        progress(.01);
        for (auto group:groups) {
            auto end=done+store.unpackedSize(group);
            auto range=total?progress.range(.01+.94*done/total,.01+.94*end/total):Progress{};
            store.restore(group,{},range);
            done=end;
        }
        writeJson(dir/"project.json",manifest);
        photos=std::make_shared<Project>(loadProject(dir,true));
        for (auto& v:photos->views) if (!fs::is_regular_file(v.photo) || (v.mask && !fs::is_regular_file(*v.mask)))
            throw std::runtime_error(tr(S::err_archive_shot));
        disabled=config.at("disabled").get<std::vector<bool>>();
        runs=config.at("runs");
        quality=config.value("quality",Json::object());
        revision=config.value("revision",0u);
        for (auto& r:runs) {
            auto key=r.at("id").get<std::string>();
            if (key.find('/')!=std::string::npos || !(key.starts_with("run-") || key.starts_with("surface-")))
                throw std::runtime_error(tr(S::err_run_id));
            local(dir,key);
            if (!r.contains("pipeline")) {
                int old=r.at("stage");
                if (old==1) r["stage"]=0; // Legacy matching did not estimate poses.
                if (old>=3) r["stage"]=old+1;
                r["pipeline"]=2;
            }
            if (r.at("pipeline")!=2 || r.at("stage")<0 || r.at("stage")>6 || !r.at("inputs").is_array())
                throw std::runtime_error(tr(S::err_checkpoint));
            for (auto& i:r.at("inputs")) if (!i.is_number_unsigned() || i>=photos->views.size())
                throw std::runtime_error(tr(S::err_run_inputs));
        }
        for (const auto& rec:config.at("layers")) {
            Layer l;
            l.id=rec.at("id");
            if (l.id.empty() || l.id.find_first_not_of("0123456789")!=std::string::npos)
                throw std::runtime_error(tr(S::err_layer_id));
            l.file=local(dir,rec.at("file"));
            l.count=rec.at("count");
            l.placement=rec.value("placement",Placement{});
            if (rec.contains("poses")) {
                l.poses=local(dir,rec.at("poses"));l.dense=local(dir,rec.at("dense"));
                l.input=std::make_shared<Project>();
                l.input->mode=photos->mode;
                for (auto i:rec.at("inputs")) l.input->views.push_back(photos->views.at(i.get<size_t>()));
            }
            if (rec.contains("erased")) {
                if (rec.contains("cloud_crc")) {
                    bool match=false;
                    for (const auto& info:config.at("archives")) {
                        auto file=rec.at("file").get<std::string>();
                        auto& files=info.at("files");
                        if (files.contains(file) && files.at(file).at("crc")==rec.at("cloud_crc")) match=true;
                    }
                    if (!match) throw std::runtime_error(tr(S::err_edit_version));
                }
                if (!l.count || l.count>100000000) throw std::runtime_error(tr(S::err_cloud_size));
                auto& e=l.edits;
                e.revision=rec.value("editRevision","legacy");
                e.erased.resize(l.count);e.selected.resize(l.count);
                std::ifstream f(local(dir,rec.at("erased")),std::ios::binary);
                f.exceptions(std::ios::badbit|std::ios::failbit);
                auto& batch=e.undo.emplace_back();
                for (size_t i=0;i<l.count;++i) if (f.get()) {
                    batch.push_back(unsigned(i));e.erased[i]=true;++e.removed;
                }
                if (size_t(e.removed)>=l.count) throw std::runtime_error(tr(S::err_cloud_empty));
            }
            layers.push_back(std::move(l));
        }
        progress(1);
    }
    void prepare(const fs::path& file) const {
        if (!managed()) return;
        if (!fs::exists(file)) {
            auto key=utf8(file.lexically_relative(store.work()));
            store.restore(category(file),utf8(file.parent_path().lexically_relative(store.work()))+"/");
            if (!fs::exists(file)) store.restore("imported",key);
        }
    }
    uint64_t trimScratch(const fs::path& keepFile={}) const {
        return managed()?store.trimScratch(keepFile):0;
    }
    void save(fs::path dest,Progress progress={}) {
        if (!photos) throw std::runtime_error(tr(S::err_need_project));
        auto dir=store.work();
        TempFolder staging;
        auto input=staging.dir/"manifest";
        saveProject(*photos,input,true);
        auto manifest=readJson(input/"project.json");
        Bundle::Files files;
        for (size_t i=0;i<photos->views.size();++i) {
            const auto& view=photos->views[i];
            auto& row=manifest["views"][i];
            row["id"]=i;
            auto add=[&](std::string group,const fs::path& file){
                std::string key=group+"/"+std::to_string(i)+"/"+utf8(file.filename());
                files[group][key]=file;return key;
            };
            row["photo"]=add("images",view.photo);
            if (view.mask) row["mask"]=add("masks",*view.mask);
        }
        Json doc{{"input",manifest},{"disabled",disabled},{"revision",revision},{"runs",runs},{"layers",Json::array()}};
        if (!quality.empty()) doc["quality"]=quality;
        auto collect=[&](const fs::path& folder,const std::string& key) {
            if (!fs::is_directory(folder)) return;
            for (auto& e:fs::recursive_directory_iterator(folder)) if (!e.is_symlink() && e.is_regular_file()) {
                auto rel=e.path().lexically_relative(folder);
                if (*rel.begin()=="input") continue;
                files[category(e.path())][key+"/"+utf8(rel)]=e.path();
            }
        };
        for (auto& r:runs) {
            auto key=r.at("id").get<std::string>();
            collect(local(work(),key),key);
        }
        for (auto& layer:layers) {
            auto path=layer.file.lexically_relative(dir);
            std::string key;
            if (path.empty() || *path.begin()=="..") {
                auto base="layers/"+layer.id;
                key=base+"/"+utf8(layer.file.filename());
                files[layer.mesh()?"models":"imported"][key]=layer.file;
                if (layer.mesh() && !layer.textured()) {
                    files["models"][base+"/mesh.json"]=layer.file.parent_path()/"mesh.json";
                    auto glb=layer.file.parent_path().parent_path()/"export/model.glb";
                    if (fs::is_regular_file(glb)) files["models"][base+"/model.glb"]=glb;
                }
            } else key=utf8(path);
            Json rec{{"id",layer.id},{"file",key},{"count",layer.count}};
            if (layer.mesh()) rec["placement"]=layer.placement;
            if (layer.input) {
                auto poses=layer.poses.lexically_relative(dir),dense=layer.dense.lexically_relative(dir);
                if (poses.empty() || *poses.begin()==".." || dense.empty() || *dense.begin()=="..") {
                    poses=fs::path("layers")/layer.id/"poses";
                    dense=fs::path("layers")/layer.id/"dense";
                    for (auto name:{"cameras.json","tracks.csv"}) if (fs::exists(layer.poses/name))
                        files[category(name)][utf8(poses/name)]=layer.poses/name;
                    if (layer.dense!=layer.poses) collect(layer.dense,utf8(dense));
                    else for (auto& e:fs::directory_iterator(layer.dense)) {
                        if (e.is_directory() && utf8(e.path().filename()).starts_with("frame-"))
                            collect(e.path(),utf8(dense/e.path().filename()));
                        if (e.path().filename()=="dense.ply" || e.path().filename()=="dense.json")
                            files[category(e.path())][utf8(dense/e.path().filename())]=e.path();
                    }
                }
                rec["poses"]=utf8(poses);rec["dense"]=utf8(dense);
                for (auto& view:layer.input->views) {
                    auto it=std::ranges::find(photos->views,view.photo,&View::photo);
                    if (it==photos->views.end()) throw std::runtime_error(tr(S::err_cloud_source));
                    rec["inputs"].push_back(it-photos->views.begin());
                }
            }
            if (layer.edits.removed) {
                rec["editRevision"]=layer.edits.revision;
                if (managed()) for (const auto& old:store.config.at("layers"))
                    if (old.at("id")==layer.id && old.contains("cloud_crc")) rec["cloud_crc"]=old.at("cloud_crc");
                auto rel="edits/"+layer.id+".bin";
                auto temp=input/(layer.id+".bin");
                std::ofstream f(temp,std::ios::binary); f.exceptions(std::ios::badbit|std::ios::failbit);
                for (bool bit:layer.edits.erased) f.put(char(bit));
                f.close();
                files["edits"][rel]=temp;rec["erased"]=rel;
            }
            doc["layers"].push_back(rec);
        }
        // If a category gains files, merge unchanged records that have not
        // been materialized yet, including older runs and imported clouds.
        if (managed()) for (auto& [group,groupFiles]:files) {
            if (!store.config.at("archives").contains(group) || group=="images" || group=="masks" || group=="edits") continue;
            for (const auto& [key,entry]:store.config.at("archives").at(group).at("files").items()) {
                if (!groupFiles.contains(key)) {
                    auto p=local(dir,key);
                    if (!fs::exists(p)) store.restore(group);
                    groupFiles[key]=p;
                }
            }
        }
        store.publish(dest,doc,files,progress);
        location=dest.parent_path();
    }
};
}
