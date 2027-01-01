#pragma once
#include "archive.hpp"

namespace desktop {
// NAME.uowz: an ordinary ZIP with NAME.uow and the archives of its "cache" folder.
inline bool isPackedProject(const fs::path& path) {
    auto ext=utf8(path.extension());
    for (auto& c:ext) if (c>='A' && c<='Z') c+='a'-'A';
    return ext==".uowz";
}
class Package {
    mz_zip_archive zip{};
    std::unique_ptr<FILE,decltype(&fclose)> stream{nullptr,fclose};
    fs::path path;
    void check(bool ok) const {
        if (!ok) throw std::runtime_error(tr(S::err_archive,utf8(path.filename())));
    }
    struct Flow {
        std::istream* in{};
        std::ostream* out{};
        uint64_t size{};
        const Progress* progress{};
        std::exception_ptr error; // must not pass through C code
        void tell(uint64_t done) { if (size) (*progress)(double(done)/double(size)); }
    };
public:
    Package(fs::path p,bool writing):path(std::move(p)) {
#ifdef _WIN32
        stream.reset(_wfopen(path.c_str(),writing?L"wb":L"rb"));
#else
        stream.reset(fopen(path.c_str(),writing?"wb":"rb"));
#endif
        check(bool(stream));
        check(writing?mz_zip_writer_init_cfile(&zip,stream.get(),MZ_ZIP_FLAG_WRITE_ZIP64):mz_zip_reader_init_cfile(&zip,stream.get(),0,0));
    }
    ~Package() { if (zip.m_pState) mz_zip_end(&zip); }
    Package(const Package&)=delete;
    // The archives inside are compressed already.
    void add(const fs::path& file,const std::string& name,const Progress& progress) {
        std::ifstream in(file,std::ios::binary);
        check(bool(in));
        Flow flow{&in,nullptr,fs::file_size(file),&progress,{}};
        const auto read=[](void* data,mz_uint64 offset,void* buffer,size_t n) -> size_t {
            auto& f=*static_cast<Flow*>(data);
            try {
                f.in->clear();
                f.in->seekg(std::streamoff(offset));
                f.in->read(static_cast<char*>(buffer),std::streamsize(n));
                const auto got=size_t(f.in->gcount());
                f.tell(offset+got);
                return got;
            } catch (...) { f.error=std::current_exception();return 0; }
        };
        const bool ok=mz_zip_writer_add_read_buf_callback(&zip,name.c_str(),read,&flow,flow.size,nullptr,nullptr,0,0,nullptr,0,nullptr,0);
        if (flow.error) std::rethrow_exception(flow.error);
        check(ok);
    }
    void finish() {
        check(mz_zip_writer_finalize_archive(&zip));
        check(mz_zip_writer_end(&zip));
        check(fclose(stream.release())==0);
    }
    struct Entry { unsigned index;std::string name;uint64_t size; };
    std::vector<Entry> entries() {
        std::vector<Entry> list;
        for (unsigned i=0;i<mz_zip_reader_get_num_files(&zip);++i) {
            mz_zip_archive_file_stat stat{};
            check(mz_zip_reader_file_stat(&zip,i,&stat));
            if (!stat.m_is_directory) list.push_back({i,stat.m_filename,stat.m_uncomp_size});
        }
        return list;
    }
    // Without a target the contents are only compared with their checksum.
    void extract(const Entry& entry,const fs::path& target,const Progress& progress) {
        std::ofstream out;
        if (!target.empty()) {
            fs::create_directories(target.parent_path());
            out.exceptions(std::ios::failbit|std::ios::badbit);
            out.open(target,std::ios::binary);
        }
        Flow flow{nullptr,target.empty()?nullptr:&out,entry.size,&progress,{}};
        const auto write=[](void* data,mz_uint64 offset,const void* buffer,size_t n) -> size_t {
            auto& f=*static_cast<Flow*>(data);
            try {
                if (f.out) f.out->write(static_cast<const char*>(buffer),std::streamsize(n));
                f.tell(offset+n);
                return n;
            } catch (...) { f.error=std::current_exception();return 0; }
        };
        const bool ok=mz_zip_reader_extract_to_callback(&zip,entry.index,write,&flow,0);
        if (flow.error) std::rethrow_exception(flow.error);
        check(ok);
        if (out.is_open()) out.close();
    }
};

inline void packProject(const fs::path& manifest,const fs::path& dest,Progress progress={}) {
    std::vector<std::pair<fs::path,std::string>> files{{manifest,utf8(manifest.filename())}};
    const auto config=readUow(manifest);
    for (const auto& info:config.at("archives")) {
        const auto name=info.at("file").get<std::string>();
        files.push_back({local(manifest.parent_path()/"cache",name),"cache/"+name});
    }
    uint64_t total=0,done=0;
    for (const auto& [file,name]:files) total+=fs::file_size(file);
    if (total+1024*1024>fs::space(fs::absolute(dest).parent_path()).available)
        throw std::runtime_error(tr(S::err_archive_space,utf8(dest.filename())));
    const auto part=[&](double from,double share,uint64_t size) {
        const double a=double(done)/double(total),b=double(done+size)/double(total);
        return progress.range(from+share*a,from+share*b);
    };
    auto temp=dest;
    temp+="."+serial()+".tmp";
    try {
        {
            Package output(temp,true);
            for (const auto& [file,name]:files) {
                const auto size=fs::file_size(file);
                output.add(file,name,part(0,.6,size));
                done+=size;
            }
            output.finish();
        }
        Package written(temp,false);
        done=0;
        for (const auto& entry:written.entries()) {
            written.extract(entry,{},part(.6,.4,entry.size));
            done+=entry.size;
        }
    } catch (...) { std::error_code ec;fs::remove(temp,ec);throw; }
    fs::rename(temp,dest);
    progress(1);
}

// Someone may have packed the whole folder by hand, then the project lies one level deeper.
inline const Package::Entry& manifestOf(const std::vector<Package::Entry>& entries) {
    const Package::Entry* found=nullptr;
    for (const auto& e:entries) if (isProjectFile(pathFromUtf8(e.name)) && (!found || e.name.size()<found->name.size())) found=&e;
    if (!found) throw std::runtime_error(tr(S::err_not_packed));
    return *found;
}

// Returns the project file in the new folder.
inline fs::path unpackProject(const fs::path& source,const fs::path& folder,Progress progress={}) {
    Package input(source,false);
    const auto entries=input.entries();
    const auto& manifest=manifestOf(entries);
    const auto slash=manifest.name.find_last_of('/');
    const auto prefix=slash==std::string::npos?std::string{}:manifest.name.substr(0,slash+1);
    std::vector<const Package::Entry*> wanted;
    uint64_t total=0,done=0;
    for (const auto& e:entries) if (&e==&manifest || e.name.starts_with(prefix+"cache/")) {
        if (e.size>UINT64_MAX-total) throw std::runtime_error(tr(S::err_archive_size));
        total+=e.size;
        wanted.push_back(&e);
    }
    fs::create_directories(folder);
    if (total>fs::space(folder).available) throw std::runtime_error(tr(S::err_unpack_space));
    for (const auto* e:wanted) {
        const auto target=local(folder,e->name.substr(prefix.size()));
        if (fs::exists(target)) throw std::runtime_error(tr(S::err_archive_name));
        input.extract(*e,target,total?progress.range(double(done)/double(total),double(done+e->size)/double(total)):Progress{});
        done+=e->size;
    }
    progress(1);
    return local(folder,manifest.name.substr(prefix.size()));
}

// A packed project is opened from a folder beside it, where the work goes on as usual.
// The same package opened again leads to the same folder.
inline fs::path openPacked(const fs::path& source,Progress progress={}) {
    Json mark;
    {
        TempFolder scratch;
        const auto copy=scratch.dir/"project.uow";
        Package input(source,false);
        input.extract(manifestOf(input.entries()),copy,{});
        std::ifstream in(copy,std::ios::binary);
        const std::vector<char> data{std::istreambuf_iterator<char>(in),{}};
        // It names every archive with its checksums.
        mark={{"size",data.size()},{"crc",uint32_t(mz_crc32(0,reinterpret_cast<const unsigned char*>(data.data()),data.size()))}};
    }
    const auto parent=fs::absolute(source).parent_path();
    for (int n=1;;++n) {
        auto folder=parent/source.stem();
        if (n>1) folder+=" "+std::to_string(n);
        const auto note=folder/"cache/package.json";
        if (fs::exists(folder)) {
            if (!fs::is_regular_file(note)) continue;
            const auto old=readJson(note);
            const auto file=local(folder,old.at("project").get<std::string>());
            if (old.at("package")==mark && fs::is_regular_file(file)) return file;
            continue;
        }
        auto temp=folder;
        temp+="."+serial()+".tmp";
        try {
            const auto name=unpackProject(source,temp,progress).filename();
            fs::create_directories(temp/"cache");
            writeJson(temp/"cache/package.json",{{"package",mark},{"project",utf8(name)}});
            fs::rename(temp,folder);
            return folder/name;
        } catch (...) { std::error_code ec;fs::remove_all(temp,ec);throw; }
    }
}
}
