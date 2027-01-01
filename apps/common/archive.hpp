#pragma once
#include "locale.hpp"
#include <uowrum/io.hpp>
#include <uowrum/progress.hpp>
#include <nlohmann/json.hpp>
#include <miniz.h>
#include <chrono>
#include <fstream>
#include <map>
#include <set>
#include <memory>
#include <array>

namespace app {
using namespace ur;
using Json=nlohmann::json;
inline std::string serial() {
    return std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
}
inline Json readJson(const fs::path& path) {
    std::ifstream f(path,std::ios::binary);
    if (!f) throw std::runtime_error(tr(S::err_open_file,utf8(path)));
    return Json::parse(f);
}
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
// Time of a file as Windows counts it: 100 ns since 1601. Projects travel between systems.
inline int64_t stampOf(const fs::path& path) {
    const auto time=fs::last_write_time(path);
#ifdef _WIN32
    return time.time_since_epoch().count();
#else
    using Ticks=std::chrono::duration<int64_t,std::ratio<1,10000000>>;
    return std::chrono::duration_cast<Ticks>(fs::file_time_type::clock::to_sys(time).time_since_epoch()).count()+116444736000000000;
#endif
}
inline void setStamp(const fs::path& path,int64_t stamp) {
#ifdef _WIN32
    fs::last_write_time(path,fs::file_time_type(fs::file_time_type::duration(stamp)));
#else
    using Ticks=std::chrono::duration<int64_t,std::ratio<1,10000000>>;
    const std::chrono::time_point<std::chrono::system_clock,Ticks> time{Ticks(stamp-116444736000000000)};
    fs::last_write_time(path,std::chrono::time_point_cast<fs::file_time_type::duration>(fs::file_time_type::clock::from_sys(time)));
#endif
}
inline bool isProjectFile(const fs::path& path) {
    auto ext=utf8(path.extension());
    return ext.size()==4 && ext[0]=='.' && (ext[1]=='u'||ext[1]=='U') &&
        (ext[2]=='o'||ext[2]=='O') && (ext[3]=='w'||ext[3]=='W');
}
// UOW v1: magic, version, little-endian CRC32, then one MessagePack document.
inline Json readUow(const fs::path& path) {
    std::ifstream f(path,std::ios::binary);
    std::array<unsigned char,8> h{};
    if (!f.read(reinterpret_cast<char*>(h.data()),h.size()) || h[0]!='U' || h[1]!='O' || h[2]!='W')
        throw std::runtime_error(tr(S::err_uow_header));
    if (h[3]!=1) throw std::runtime_error(tr(S::err_uow_version));
    auto size=fs::file_size(path);
    if (size<=8 || size>256*1024*1024) throw std::runtime_error(tr(S::err_uow_size));
    std::vector<uint8_t> data(size-8);
    uint32_t crc=0;
    for (int i=0;i<4;++i) crc|=uint32_t(h[4+i])<<(8*i);
    if (!f.read(reinterpret_cast<char*>(data.data()),data.size()) || mz_crc32(0,data.data(),data.size())!=crc)
        throw std::runtime_error(tr(S::err_uow_damaged));
    auto doc=Json::from_msgpack(data);
    if (doc.at("schema")!=3) throw std::runtime_error(tr(S::err_schema));
    return doc;
}
inline void writeUow(const fs::path& path,const Json& doc) {
    auto data=Json::to_msgpack(doc);
    auto crc=mz_crc32(0,data.data(),data.size());
    auto temp=path;temp+="."+serial()+".tmp";
    try {
        std::ofstream f(temp,std::ios::binary);
        f.exceptions(std::ios::badbit|std::ios::failbit);
        f.write("UOW\1",4);
        for (int i=0;i<4;++i) f.put(char(crc>>(8*i)));
        f.write(reinterpret_cast<const char*>(data.data()),data.size());
        f.close();
        if (readUow(temp)!=doc) throw std::runtime_error(tr(S::err_project_check));
        fs::rename(temp,path);
    } catch (...) {std::error_code ec;fs::remove(temp,ec);throw;}
}
inline void writeJson(const fs::path& path,const Json& value) {
    auto temp=path;
    temp+="."+serial()+".tmp";
    std::ofstream f(temp,std::ios::binary);
    f.exceptions(std::ios::badbit|std::ios::failbit);
    f<<value.dump(2)<<'\n'; f.close();
    fs::rename(temp,path);
}
inline fs::path local(const fs::path& dir,const std::string& key) {
    auto name=pathFromUtf8(key);
    if (key.empty() || name.has_root_path() || key.find_first_of(":\\")!=std::string::npos ||
        key.find('\0')!=std::string::npos) throw std::runtime_error(tr(S::err_project_path));
    for (const auto& part:name) if (part.empty() || part=="." || part==".." || part.native().back()==' ' ||
        part.native().back()=='.') throw std::runtime_error(tr(S::err_project_path));
    return dir/name;
}
struct TempFolder {
    fs::path dir=fs::temp_directory_path()/("UowRum-"+serial());
    TempFolder() {
        if (!fs::create_directory(dir)) throw std::runtime_error(tr(S::err_temp_folder));
    }
    ~TempFolder() { std::error_code ec; fs::remove_all(dir,ec); }
    TempFolder(const TempFolder&)=delete;
};
class Archive {
    mz_zip_archive zip{};
    std::unique_ptr<FILE,decltype(&fclose)> stream{nullptr,fclose};
    static constexpr size_t chunk=8*1024*1024;
    fs::path path;
    void check(bool ok) const {
        if (!ok) throw std::runtime_error(tr(S::err_archive,utf8(path.filename())));
    }
public:
    Archive(fs::path p,bool writing):path(std::move(p)) {
#ifdef _WIN32
        stream.reset(_wfopen(path.c_str(),writing?L"wb":L"rb"));
#else
        stream.reset(fopen(path.c_str(),writing?"wb":"rb"));
#endif
        check(bool(stream));
        check(writing?mz_zip_writer_init_cfile(&zip,stream.get(),MZ_ZIP_FLAG_WRITE_ZIP64):
                      mz_zip_reader_init_cfile(&zip,stream.get(),0,0));
    }
    ~Archive(){ if (zip.m_pState) mz_zip_end(&zip); }
    void verify(const Json& entries,Progress progress={}) {
        uint64_t total=0,done=0;
        for (const auto& item:entries) total+=item.at("size").get<uint64_t>();
        for (const auto& item:entries) {
            const auto end=done+item.at("size").get<uint64_t>();
            extract(item,{},total?progress.range(double(done)/total,double(end)/total):Progress{});
            done=end;
        }
        progress(1);
    }
    void finish() {
        check(mz_zip_writer_finalize_archive(&zip));
        check(mz_zip_writer_end(&zip));
        check(fclose(stream.release())==0);
    }
    Json put(const fs::path& source,std::string key,bool store,Progress progress={}) {
        std::ifstream in(source,std::ios::binary);
        auto size=fs::file_size(source);
        std::vector<char> bytes(std::min<uintmax_t>(size,chunk));
        uint32_t crc=0;
        unsigned count=0;
        for (uintmax_t pos=0;pos<size;pos+=chunk) {
            size_t n=std::min<uintmax_t>(chunk,size-pos);
            check(bool(in.read(bytes.data(),n)));
            auto name=key+"/"+std::to_string(count++);
            crc=mz_crc32(crc,reinterpret_cast<unsigned char*>(bytes.data()),n);
            check(mz_zip_writer_add_mem(&zip,name.c_str(),bytes.data(),n,store?0:1));
            progress.count(pos+n,size);
        }
        return {{"key",key},{"size",size},{"crc",crc}};
    }
    void extract(const Json& entry,const fs::path& dest,Progress progress={}) {
        auto size=entry.at("size").get<uint64_t>();
        auto key=entry.at("key").get<std::string>();
        struct Partial {
            fs::path file;
            ~Partial() {if (!file.empty()) {std::error_code ec;fs::remove(file,ec);}}
        } temp;
        std::ofstream out;
        if (!dest.empty()) {
            fs::create_directories(dest.parent_path());
            check(!fs::exists(dest) && size<=fs::space(dest.parent_path()).available);
            out.exceptions(std::ios::failbit|std::ios::badbit);
            temp.file=dest;temp.file+="."+serial()+".tmp";
            out.open(temp.file,std::ios::binary);
        }
        std::vector<char> bytes(std::min<uint64_t>(chunk,size));
        uint32_t crc=0;
        for (uint64_t pos=0;pos<size;pos+=chunk) {
            size_t n=std::min<uint64_t>(chunk,size-pos);
            auto name=key+"/"+std::to_string(pos/chunk);
            int i=mz_zip_reader_locate_file(&zip,name.c_str(),nullptr,0);
            mz_zip_archive_file_stat stat{};
            check(i>=0 && mz_zip_reader_file_stat(&zip,i,&stat) && stat.m_uncomp_size==n);
            check(mz_zip_reader_extract_to_mem(&zip,i,bytes.data(),n,0));
            crc=mz_crc32(crc,reinterpret_cast<unsigned char*>(bytes.data()),n);
            if (out.is_open()) out.write(bytes.data(),n);
            progress.count(pos+n,size);
        }
        check(entry.at("crc")==crc);
        if (out.is_open()) {out.close();fs::rename(temp.file,dest);temp.file.clear();}
    }
};

// Publish a new archive generation before changing the manifest. Old generations
// stay valid until the manifest is replaced, even if the process is interrupted.
struct Bundle {
    fs::path manifest;
    std::shared_ptr<TempFolder> scratch=std::make_shared<TempFolder>();
    Json config=Json::object();
    using Files=std::map<std::string,std::map<std::string,fs::path>>;
    fs::path work() const {return scratch->dir;}
    uint64_t unpackedSize(const std::string& group) const {
        if (!config.at("archives").contains(group)) return 0;
        uint64_t bytes=0;
        for (const auto& entry:config.at("archives").at(group).at("files")) {
            auto size=entry.at("size").get<uint64_t>();
            if (size>UINT64_MAX-bytes) throw std::runtime_error(tr(S::err_archive_size));
            bytes+=size;
        }
        return bytes;
    }
    void restore(const std::string& group,std::string prefix={},Progress progress={}) const {
        if (!config.at("archives").contains(group)) return;
        const auto& info=config.at("archives").at(group);
        auto archive=local(manifest.parent_path()/"cache",info.at("file"));
        if (!fs::is_regular_file(archive)) throw std::runtime_error(tr(S::err_archive_missing,group,utf8(archive.filename())));
        Archive input(archive,false);
        const uint64_t total=progress.notify?unpackedSize(group):0;
        uint64_t done=0;
        for (const auto& [relative,entry]:info.at("files").items()) {
            if (!relative.starts_with(prefix)) continue;
            auto target=local(work(),relative);
            const auto end=done+entry.at("size").get<uint64_t>();
            if (!fs::exists(target)) {
                input.extract(entry,target,total?progress.range(double(done)/total,double(end)/total):Progress{});
                auto stamp=info.at("signatures").at(relative).at(1).get<int64_t>();
                setStamp(target,stamp);
            }
            done=end;
        }
        progress(1);
    }
    uint64_t trimScratch(const fs::path& keepFile={}) const {
        if (manifest.empty() || !config.contains("archives")) return 0;
        const auto& archives=config.at("archives");
        const auto keepDir=!keepFile.empty() && keepFile.filename()=="mesh.ply"?keepFile.parent_path():fs::path{};
        uint64_t freed=0;
        for (const char* group:{"depth","dense","models","sparse"}) {
            if (!archives.contains(group)) continue;
            const auto& info=archives.at(group);
            if (!fs::is_regular_file(local(manifest.parent_path()/"cache",info.at("file")))) continue;
            for (const auto& [relative,entry]:info.at("files").items()) {
                auto target=local(work(),relative);
                if (target==keepFile || (!keepDir.empty() && target.parent_path()==keepDir)) continue;
                std::error_code ec;
                if (fs::is_regular_file(target,ec)) {
                    auto size=fs::file_size(target,ec);
                    if (fs::remove(target,ec) && !ec) freed+=size;
                }
            }
        }
        return freed;
    }
    void publish(fs::path file,Json doc,const Files& groups,Progress progress={}) {
        if (!isProjectFile(file)) throw std::runtime_error(tr(S::err_choose_uow));
        const auto dest=file.parent_path();
        const bool copy=file!=manifest;
        auto journal=dest/"cache"/file.filename();journal+=".pending.json";
        const bool importing=copy && manifest.empty() && doc.contains("input");
        const bool retry=importing && fs::is_regular_file(journal) && !fs::exists(file);
        auto checkCurrent=[&] {
            if (!copy && readUow(file)!=config)
                throw std::runtime_error(tr(S::err_project_changed));
        };
        checkCurrent();
        fs::create_directories(dest/"cache");
        Json pending=Json::object();
        if (importing) {
            pending={{"input",doc.at("input")},{"completed",Json::object()}};
            if (retry) {
                auto old=readJson(journal);
                if (old.at("input")!=pending.at("input"))
                    throw std::runtime_error(tr(S::err_other_import));
                pending=std::move(old);
            } else writeJson(journal,pending);
        }
        auto previous=config.value("archives",Json::object());
        Json archives=previous;
        if (!groups.contains("edits")) archives.erase("edits");
        const auto stamp=serial();
        // Each category gets one interval. Within it count bytes written and verified.
        size_t count=groups.size(),index=0;
        if (copy) for (auto& [group,info]:archives.items()) count+=!groups.contains(group);
        auto next=[&] {
            const double start=.97*index/count;
            progress(start);
            return progress.range(start,.97*++index/count);
        };
        // Keep completed first-import archives recorded in the recovery journal.
        // Discard only files created by this attempt if the manifest cannot be committed.
        struct PendingFiles {
            std::vector<fs::path> paths;
            ~PendingFiles() {
                std::error_code ec;
                for (auto& p:paths) fs::remove(p,ec);
            }
        } pendingFiles;
        for (const auto& [group,files]:groups) {
            auto part=next();
            Json signatures=Json::object();
            for (auto& [key,path]:files)
                signatures[key]={fs::file_size(path),stampOf(path)};
            if (!copy && previous.contains(group) && previous.at(group).at("signatures")==signatures &&
                fs::exists(local(dest/"cache",previous.at(group).at("file")))) continue;
            if (retry && pending.at("completed").contains(group)) {
                auto& saved=pending.at("completed").at(group);
                if (saved.at("signatures")==signatures) {
                    auto archive=local(dest/"cache",saved.at("file"));
                    if (fs::is_regular_file(archive)) {
                        Archive(archive,false).verify(saved.at("files"),part);
                        archives[group]=saved;continue;
                    }
                }
            }
            uintmax_t bytes=0,done=0;
            for (const auto& signature:signatures) bytes+=signature.at(0).get<uintmax_t>();
            const auto budget=1024*1024+bytes+4096*files.size();
            if (budget>fs::space(dest/"cache").available)
                throw std::runtime_error(tr(S::err_archive_space,group));
            auto name=group+"-"+stamp+".zip";
            auto final=dest/"cache"/name;
            auto tmp=final;tmp+=".tmp";
            if (fs::exists(tmp) || fs::exists(final)) throw std::runtime_error(tr(S::err_archive_name));
            pendingFiles.paths.push_back(tmp);
            Archive output(tmp,true);
            Json entries=Json::object();
            for (auto& [key,path]:files) {
                auto end=done+signatures.at(key).at(0).get<uintmax_t>();
                auto range=bytes?part.range(.65*done/bytes,.65*end/bytes):Progress{};
                entries[key]=output.put(path,std::to_string(entries.size()),group=="images" || group=="textures",range);
                done=end;
            }
            output.finish();
            Archive(tmp,false).verify(entries,part.range(.65,1));
            fs::rename(tmp,final);
            pendingFiles.paths.back()=final;
            archives[group]={{"file",name},{"files",entries},{"signatures",signatures}};
            if (importing) {
                pending["completed"][group]=archives[group];
                writeJson(journal,pending);
                pendingFiles.paths.pop_back();
            }
        }
        if (copy) for (auto& [group,info]:previous.items()) if (!groups.contains(group) && archives.contains(group)) {
            auto part=next();
            auto name=info.at("file").get<std::string>();
            auto target=group+"-"+stamp+".zip";
            auto path=local(dest/"cache",target);
            fs::copy_file(local(manifest.parent_path()/"cache",name),path);
            pendingFiles.paths.push_back(path);
            Archive(path,false).verify(info.at("files"),part.range(.5,1));
            archives[group]["file"]=target;
        }
        for (auto& layer:doc["layers"]) if (layer.contains("erased")) {
            bool found=false;
            for (auto& [group,info]:archives.items()) {
                auto& files=info.at("files");
                auto key=layer.at("file").get<std::string>();
                if (!files.contains(key)) continue;
                auto crc=files.at(key).at("crc");
                if (layer.contains("cloud_crc") && layer["cloud_crc"]!=crc)
                    throw std::runtime_error(tr(S::err_cloud_changed));
                layer["cloud_crc"]=crc;found=true;break;
            }
            if (!found) throw std::runtime_error(tr(S::err_cloud_missing));
        }
        doc["archives"]=archives;
        doc["schema"]=3;
        progress(.97);
        checkCurrent();
        writeUow(file,doc);
        pendingFiles.paths.clear();
        if (importing) {std::error_code ec;fs::remove(journal,ec);}
        manifest=file;config=doc;
        // Remove only generations written by this instance after a successful switch.
        if (!copy) for (const auto& [group,info]:previous.items()) {
            if (archives.contains(group) && archives.at(group).at("file")==info.at("file")) continue;
            auto old=local(dest/"cache",info.at("file"));
            if (created.erase(old)) {std::error_code ec;fs::remove(old,ec);}
        }
        for (const auto& [group,info]:archives.items())
            if (copy || !previous.contains(group) || previous.at(group).at("file")!=info.at("file"))
                created.insert(local(dest/"cache",info.at("file")));
        progress(1);
    }
    std::set<fs::path> created;
};
// List of photographs for a project file; the photographs and masks themselves go to its archives.
inline Json inputOf(const Project& project,Bundle::Files& files) {
    auto input=Json::from_msgpack(encodeProject(project));
    for (size_t i=0;i<project.views.size();++i) {
        const auto& view=project.views[i];
        auto& row=input["views"][i];
        row["id"]=i;
        auto add=[&](const std::string& group,const fs::path& file) {
            const auto key=group+"/"+std::to_string(i)+"/"+utf8(file.filename());
            files[group][key]=file;
            return key;
        };
        row["photo"]=add("images",view.photo);
        if (view.mask) row["mask"]=add("masks",*view.mask);
    }
    return input;
}
}
