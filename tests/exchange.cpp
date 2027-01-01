// A project of the phone is packed, opened as on the desktop and comes back unchanged.
#include "../apps/android/exchange.hpp"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STB_IMAGE_WRITE_STATIC
#include <stb_image_write.h>
#include <iostream>
using namespace ur;
namespace {
void require(bool ok,const char* what) { if (!ok) throw std::runtime_error(what); }
void write(const fs::path& file,const std::string& text) {
    fs::create_directories(file.parent_path());
    std::ofstream(file,std::ios::binary)<<text;
}
std::string read(const fs::path& file) {
    std::ifstream in(file,std::ios::binary);
    return {std::istreambuf_iterator<char>(in),{}};
}
void photo(const fs::path& file,int seed) {
    std::vector<uint8_t> pixels(16*12*3);
    for (size_t i=0;i<pixels.size();++i) pixels[i]=uint8_t(i*size_t(seed));
    std::string png;
    stbi_write_png_to_func([](void* out,void* data,int n) { static_cast<std::string*>(out)->append(static_cast<char*>(data),size_t(n)); },
                           &png,16,12,3,pixels.data(),16*3);
    write(file,png);
}
std::map<std::string,std::string> tree(const fs::path& dir) {
    std::map<std::string,std::string> files;
    for (const auto& e:fs::recursive_directory_iterator(dir))
        if (e.is_regular_file() && e.path().filename()!="project.json") files[utf8(e.path().lexically_relative(dir))]=read(e.path());
    return files;
}
}
int main() try {
    desktop::TempFolder temp;
    const auto photos=temp.dir/"photos",run=temp.dir/"run";
    for (int i=1;i<5;++i) photo(photos/("IMG_"+std::to_string(i)+".png"),i);
    const std::vector<std::string> excluded{"IMG_3.png"};
    saveProject(exchange::chosen(photos,true,excluded),run/"input");
    write(run/"pairs/pairs.csv","a,b\n");
    write(run/"poses/cameras.json","{\"cameras\":[]}");
    write(run/"poses/sparse.ply","ply\nformat ascii 1.0\nelement vertex 7\nend_header\n");
    write(run/"dense/frame-1.pfm",std::string(200000,'d'));
    write(run/"dense/dense.ply","unfinished");
    for (int k=1;k<4;++k) write(run/("done-"+std::to_string(k)),std::to_string(10*k)+"\n");
    const auto package=temp.dir/pathFromUtf8("\xD0\xA1\xD1\x82\xD1\x83\xD0\xBB 1.uowz");
    std::vector<double> progress;
    exchange::pack(photos,run,true,excluded,package,{[&](double p){progress.push_back(p);}});
    require(std::ranges::is_sorted(progress) && progress.back()==1,"progress");

    // As the desktop opens it; twice, and another package of the same name goes to another folder.
    const auto opened=desktop::openPacked(package);
    require(opened.stem()==package.stem() && desktop::openPacked(package)==opened,"the same package must open the same folder");
    const auto doc=desktop::readUow(opened);
    require(doc.at("input").at("mode")=="turntable" && doc.at("disabled")==desktop::Json({false,false,true,false}),"photographs");
    require(doc.at("runs").size()==1 && doc.at("runs")[0].at("stage")==3 && doc.at("runs")[0].at("inputs")==desktop::Json({0,1,3}),"run");
    require(doc.at("layers").size()==1 && doc.at("layers")[0].at("count")==7,"layers");
    desktop::Bundle bundle;
    bundle.manifest=opened;
    bundle.config=doc;
    bundle.restore("images");
    bundle.restore("depth");
    require(read(bundle.work()/"images/0/IMG_1.png")==read(photos/"IMG_1.png"),"image");
    exchange::pack(photos,run,true,{},package);
    const auto second=desktop::openPacked(package);
    require(second.parent_path()!=opened.parent_path(),"a changed package must not open the old folder");
    require(desktop::readUow(second).at("revision")==1,"results of other photographs are not continued");

    // Back to the phone.
    desktop::packProject(opened,package);
    const auto result=exchange::unpack(package,temp.dir/"back/photos",temp.dir/"back/run");
    require(result.table && result.excluded==excluded && result.name==utf8(package.stem()),"description");
    require(tree(temp.dir/"back/photos")==tree(photos),"photographs differ");
    auto expected=tree(run);
    expected.erase("dense/dense.ply");
    require(tree(temp.dir/"back/run")==expected,"results differ");
    require(exchange::names(loadProject(temp.dir/"back/run/input"))==exchange::names(exchange::chosen(temp.dir/"back/photos",true,excluded)),
            "the calculation would begin anew");

    // Names that leave the folder, a foreign archive and a damaged one.
    const auto bad=temp.dir/"bad.uowz";
    const auto refused=[&] {
        try { desktop::unpackProject(bad,temp.dir/("bad-"+desktop::serial())); } catch (const std::runtime_error&) { return true; }
        return false;
    };
    for (const std::string name:{"cache/../../evil","cache/a:b"}) {
        {
            desktop::Package out(bad,true);
            out.add(opened,"a.uow",{});
            out.add(opened,name,{});
            out.finish();
        }
        require(refused(),"dangerous name");
    }
    require(!fs::exists(temp.dir/"evil"),"a file outside of the folder");
    {
        desktop::Package out(bad,true);
        out.add(opened,"readme.txt",{});
        out.finish();
    }
    require(refused(),"foreign archive");
    auto bytes=read(package);
    bytes[bytes.size()/2]^=1;
    write(bad,bytes);
    require(refused(),"damaged archive");
    std::cout<<"exchange ok, package of "<<fs::file_size(package)<<" bytes\n";
} catch (const std::exception& e) { std::cerr<<e.what()<<'\n';return 1; }
