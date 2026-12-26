#pragma once
#include <uowrum/io.hpp>
#include <nlohmann/json.hpp>
#include <miniz.h>
#include <chrono>
#include <fstream>
#include <map>
#include <set>
#include <memory>

namespace desktop {
using namespace ur;
using Json=nlohmann::json;
inline std::string serial() {
    return std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
}
inline Json readJson(const fs::path& path) {
    std::ifstream f(path,std::ios::binary);
    if (!f) throw std::runtime_error("Не удалось открыть "+utf8(path));
    return Json::parse(f);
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
        key.find('\0')!=std::string::npos) throw std::runtime_error("Некорректный путь проекта");
    for (const auto& part:name) if (part.empty() || part=="." || part==".." || part.native().back()==' ' ||
        part.native().back()=='.') throw std::runtime_error("Некорректный путь проекта");
    return dir/name;
}
struct TempFolder {
    fs::path dir=fs::temp_directory_path()/("UowRum-"+serial());
    TempFolder() {
        if (!fs::create_directory(dir)) throw std::runtime_error("Нет временного каталога");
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
        if (!ok) throw std::runtime_error("Ошибка архива: "+utf8(path.filename()));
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
    void finish() {
        check(mz_zip_writer_finalize_archive(&zip));
        check(mz_zip_writer_end(&zip));
        check(fclose(stream.release())==0);
    }
    Json put(const fs::path& source,std::string key,bool store) {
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
        }
        return {{"key",key},{"size",size},{"crc",crc}};
    }
    void extract(const Json& entry,const fs::path& dest) {
        auto size=entry.at("size").get<uint64_t>();
        auto key=entry.at("key").get<std::string>();
        fs::create_directories(dest.parent_path());
        check(!fs::exists(dest) && size<=fs::space(dest.parent_path()).available);
        auto temp=dest;temp+="."+serial()+".tmp";
        std::ofstream out(temp,std::ios::binary);
        out.exceptions(std::ios::failbit|std::ios::badbit);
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
            out.write(bytes.data(),n);
        }
        out.close();check(entry.at("crc")==crc);
        fs::rename(temp,dest);
    }
};

// Publish a new archive generation before changing the manifest. Old generations
// stay valid until the manifest is replaced, even if the process is interrupted.
struct Bundle {
    fs::path root;
    std::shared_ptr<TempFolder> scratch=std::make_shared<TempFolder>();
    Json config=Json::object();
    using Files=std::map<std::string,std::map<std::string,fs::path>>;
    fs::path work() const {return scratch->dir;}
    void restore(const std::string& group,std::string prefix={}) const {
        if (!config.at("archives").contains(group)) return;
        const auto& info=config.at("archives").at(group);
        auto archive=local(root/"cache",info.at("file"));
        Archive input(archive,false);
        for (const auto& [relative,entry]:info.at("files").items()) {
            if (!relative.starts_with(prefix)) continue;
            auto target=local(work(),relative);
            if (!fs::exists(target)) {
                input.extract(entry,target);
                auto stamp=info.at("signatures").at(relative).at(1).get<int64_t>();
                fs::last_write_time(target,fs::file_time_type(fs::file_time_type::duration(stamp)));
            }
        }
    }
    void publish(fs::path dest,Json doc,const Files& groups) {
        bool copy=dest!=root;
        if (copy && fs::exists(dest) && !fs::is_empty(dest))
            throw std::runtime_error("Выберите новую или пустую папку проекта");
        if (!copy && readJson(dest/"project.json")!=config)
            throw std::runtime_error("Проект изменён извне. Используйте «Сохранить как…»");
        fs::create_directories(dest/"cache");
        auto previous=config.value("archives",Json::object());
        Json archives=previous;
        const auto stamp=serial();
        for (const auto& [group,files]:groups) {
            Json signatures=Json::object();
            for (auto& [key,path]:files)
                signatures[key]={fs::file_size(path),fs::last_write_time(path).time_since_epoch().count()};
            if (!copy && previous.contains(group) && previous.at(group).at("signatures")==signatures &&
                fs::exists(local(dest/"cache",previous.at(group).at("file")))) continue;
            auto name=group+"-"+stamp+".zip";
            auto final=dest/"cache"/name;
            auto tmp=final;tmp+=".tmp";
            Archive output(tmp,true);
            Json entries=Json::object();
            for (auto& [key,path]:files)
                entries[key]=output.put(path,std::to_string(entries.size()),group=="images" || group=="textures");
            output.finish();
            fs::rename(tmp,final);
            archives[group]={{"file",name},{"files",entries},{"signatures",signatures}};
        }
        if (copy) for (auto& [group,info]:previous.items()) if (!groups.contains(group)) {
            auto name=info.at("file").get<std::string>();
            fs::copy_file(local(root/"cache",name),local(dest/"cache",name));
        }
        doc["archives"]=archives;
        doc["schema"]=3;
        writeJson(dest/"project.json",doc);
        root=dest;config=doc;
    }
};
}
