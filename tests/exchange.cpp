// Projects of the phone and of the desktop go to the other side and come back unchanged.
#include "../apps/common/exchange.hpp"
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
        if (e.is_regular_file() && e.path().filename()!="input.uow") files[utf8(e.path().lexically_relative(dir))]=
            e.path().filename()=="cameras.json"?app::readJson(e.path()).dump():read(e.path());
    return files;
}

// Surroundings with photographs out of the order of names, an edited cloud, its surface set upright and an older calculation.
void desktopProject(const fs::path& dir) {
    using app::Json;
    const auto src=dir/"src";
    const std::vector<fs::path> shots{src/"b.png",src/"a.png",src/"more/a.png",src/"c.png"};
    for (size_t i=0;i<shots.size();++i) photo(shots[i],int(i+2));
    Project p{Mode::environment,{}};
    for (const auto& s:shots) {
        ScanOptions options;
        options.photos=s.parent_path();
        for (auto& v:scanDirectory(options).views) if (v.photo.filename()==s.filename()) p.views.push_back(v);
    }
    require(p.views.size()==4,"test photographs");
    Json doc{{"input",Json::from_msgpack(encodeProject(p,dir))},{"disabled",{false,false,false,false}},{"revision",3},{"runs",Json::array()},{"layers",Json::array()}};
    app::Bundle::Files files;
    for (size_t i=0;i<4;++i) {
        const auto key="images/"+std::to_string(i)+"/"+utf8(shots[i].filename());
        files["images"][key]=shots[i];
        doc["input"]["views"][i]["photo"]=key;
        doc["input"]["views"][i]["id"]=i;
    }
    const auto put=[&](const std::string& key,const std::string& text) {
        write(src/"work"/key,text);
        files[key.starts_with("edits")?"edits":app::category(key)][key]=src/"work"/key;
    };
    const std::string cloud="ply\nformat ascii 1.0\nelement vertex 3\nend_header\n1\n2\n3\n";
    put("run-1/poses/cameras.json",R"({"cameras":[{"file":"b.png"},{"file":"a.png"},{"file":"a.png"},{"file":"c.png"}]})");
    put("run-1/poses/sparse.ply",cloud);
    put("run-1/dense/frame-1/depth.pfm","depth");
    put("run-1/dense/dense.ply",cloud);
    put("run-1/mesh/mesh.ply","mesh of the whole cloud");
    put("surface-2/mesh/mesh.ply","mesh of the edited cloud");
    put("surface-2/export/model.glb","glb");
    put("run-0/poses/cameras.json",R"({"cameras":[{"file":"b.png"},{"file":"a.png"}]})");
    put("edits/11.bin",std::string("\0\1\0",3));
    auto q=app::upgradeQuality({});
    q["depthSide"]=2400;
    const auto made=app::runParameters(q,Mode::environment,4);
    const auto add=[&](Json r,Json inputs) { for (const auto& [k,v]:made.items()) r[k]=v;r["pipeline"]=2;r["revision"]=3;r["inputs"]=inputs;doc["runs"].push_back(r); };
    add({{"id","run-0"},{"stage",1}},{0,1});
    add({{"id","run-1"},{"stage",5}},{0,1,2,3});
    add({{"id","surface-2"},{"stage",6},{"source","11"},{"editRevision","r1"}},{0,1,2,3});
    const app::Placement upright{{{{1,0,0},{0,0,-1},{0,1,0}}},{1,2,3},2,true};
    doc["layers"]={{{"id","10"},{"file","run-1/poses/sparse.ply"},{"count",3}},
        {{"id","11"},{"file","run-1/dense/dense.ply"},{"count",3},{"poses","run-1/poses"},{"dense","run-1/dense"},{"inputs",{0,1,2,3}},{"erased","edits/11.bin"},{"editRevision","r1"}},
        {{"id","12"},{"file","surface-2/export/model.glb"},{"count",1},{"placement",upright}}};
    doc["quality"]=q;
    app::Bundle bundle;
    bundle.publish(dir/"project/Yard.uow",doc,files);
    const auto package=dir/"Yard.uwz",photos=dir/"phone/photos",run=dir/"phone/run";
    app::packProject(dir/"project/Yard.uow",package);

    const auto got=exchange::unpack(package,photos,run);
    require(got.mode=="environment","the kind of the photographs is lost");
    const auto project=exchange::chosen(photos,Mode::environment,{});
    require(exchange::names(project)==std::vector<std::string>{"b.png","a.png","a-2.png","c.png"},"order of photographs");
    require(exchange::completed(run)==6,"finished stages");
    require(read(run/"dense/dense.ply")==cloud && read(run/"poses/sparse.ply")==cloud,"the clouds are not those of the desktop");
    require(exchange::readErased(exchange::erasedOf(run/"dense/dense.ply"))==std::vector<bool>({false,true,false}),"deleted points");
    require(read(run/"mesh/mesh.ply")=="mesh of the edited cloud","surface of the edited cloud");
    require(app::readJson(run/"export/placement.json")==Json(upright),"placement on the phone");
    require(app::readJson(run/"poses/cameras.json").at("cameras")[2].at("file")=="a-2.png","cameras of renamed photographs");
    require(exchange::parameters(run,project).at("depthSide")==2400,"choices of the desktop");

    const auto same=[](Json a,Json b) { // archives get new names, files keep their checksums
        for (auto* d:{&a,&b}) {
            Json sums=Json::object();
            for (const auto& info:d->at("archives")) for (const auto& [key,e]:info.at("files").items()) sums[key]={e.at("size"),e.at("crc")};
            (*d)["archives"]=sums;
        }
        return a==b;
    };
    exchange::pack(photos,run,Mode::environment,{},package);
    const auto back=app::readUow(app::openPacked(package));
    require(same(back,bundle.config),"the project of the desktop has changed");

    // Other parameters of the mesh: the clouds stay, the surface is made anew from the edited cloud.
    {
        const auto copy=dir/"changed/run";
        fs::create_directories(copy.parent_path());
        fs::copy(run,copy,fs::copy_options::recursive);
        fs::copy(photos,dir/"changed/photos");
        fs::copy_file(exchange::orderOf(photos),dir/"changed/order.json");
        fs::copy(exchange::originOf(run),exchange::originOf(copy),fs::copy_options::recursive);
        auto q2=q;
        q2["maxFaces"]=5000;
        app::writeJson(exchange::qualityOf(copy),q2);
        const auto now=exchange::chosen(dir/"changed/photos",Mode::environment,{});
        require(exchange::current(copy)==4 && exchange::completed(copy)==6,"results of former parameters");
        const auto cfg=exchange::prepare(now,copy,false);
        require(exchange::completed(copy)==4 && cfg.at("maxFaces")==5000 && cfg.at("depthSide")==2400,"parameters of the remaining stages");
        write(exchange::marker(copy,5),"1\n");
        exchange::pack(dir/"changed/photos",copy,Mode::environment,{},package);
        const auto other=app::readUow(app::openPacked(package));
        const auto& r=other.at("runs").back();
        require(other.at("runs").size()==4 && r.at("source")=="11" && r.at("maxFaces")==5000 && other.at("quality").at("maxFaces")==5000,"surface with other parameters");
        write(copy/"pairs/inputs.json","{}");
        require(exchange::prepare(now,copy,true).at("maxFaces")==5000 && !exchange::completed(copy) && !fs::exists(copy/"link.json"),"fresh calculation");
        require(fs::exists(exchange::earlierOf(copy)/"inputs.json") && !fs::exists(copy/"pairs"),"pairs of the former calculation");
        exchange::prepare(now,copy,false);
        require(fs::exists(exchange::earlierOf(copy)/"inputs.json"),"pairs after an interrupted calculation");
    }
    // Presets change the same parameters and stay within the limits of the screens.
    const auto presets=app::presetList();
    for (int i=0;i<int(presets.size());++i) {
        auto own=app::upgradeQuality({});
        own["pairMode"]=2;own["subject"]=false;
        const auto q=app::applyPreset(own,i);
        require(app::presetOf(q)==i && q.at("pairMode")==2 && !q.at("subject").get<bool>(),"preset");
        require(presets[i].at("values").size()==presets[0].at("values").size(),"values of a preset");
        for (const auto& item:app::parameterList(Mode::object)) {
            const auto& value=q.at(item.at("key").get<std::string>());
            if (item.contains("values")) require(std::ranges::count(item.at("values"),value)==1,"choice of a preset");
            if (item.contains("low")) require(value>=item.at("low") && value<=item.at("high"),"limits of a preset");
        }
        own=q;own["maxFaces"]=12345;
        require(app::presetOf(own)==-1,"own values");
    }
    // A preset only fills in what the user sees and can choose.
    for (auto mode:{app::Mode::object,app::Mode::turntable,app::Mode::environment}) {
        const auto shown=app::parameterList(mode);
        for (const auto& preset:app::presetList()) for (const auto& [key,value]:preset.at("values").items()) {
            const auto p=std::ranges::find_if(shown,[&](const app::Json& one){return one.at("key")==key;});
            require(p!=shown.end() && !p->contains("only"),"a preset has no hidden parameters");
            require(p->contains("values")?std::ranges::find(p->at("values"),value)!=p->at("values").end():
                value>=p->at("low") && value<=p->at("high"),"values of a preset can be chosen by hand");
        }
    }
    for (int stage=1;stage<=6;++stage) {
        const auto list=app::stagePresets(stage);
        require(list.size()==(stage==2 || stage==4?0u:stage==1?2u:3u),"presets of a stage");
        for (size_t i=0;i<list.size();++i) {
            auto q=app::upgradeQuality({});
            q.update(list[i]);
            require(app::stagePresetOf(q,stage)==int(i),"preset of one stage");
            for (int other=1;other<=6;++other) if (other!=stage && !app::stagePresets(other).empty()) require(app::stagePresetOf(q,other)==1,"the other stages keep their values");
        }
    }
    require(app::presetOf(app::upgradeQuality({}))==1,"the defaults are a preset");

    // Which photographs are compared is a choice in every kind of project.
    const auto window=[](Mode mode,int pairs,size_t count) {
        auto chosen=app::upgradeQuality({});
        chosen["pairMode"]=pairs;
        chosen["pairNeighbours"]=7;
        return app::runParameters(chosen,mode,count).at("pairWindow").get<int>();
    };
    require(window(Mode::turntable,0,40)==2 && window(Mode::object,0,40)==0 && window(Mode::object,0,150)==5 && window(Mode::environment,0,150)==10,"automatic pairs");
    require(app::upgradeQuality({{"pairMode",1}},false,Mode::environment).at("pairNeighbours")==20,"the former wide window");
    for (auto mode:{Mode::object,Mode::turntable,Mode::environment}) require(window(mode,1,150)==7 && window(mode,2,150)==0,"chosen pairs");
    for (auto mode:{Mode::object,Mode::turntable,Mode::environment}) for (const auto& item:app::parameterList(mode))
        require(app::upgradeQuality({}).contains(item.at("key").get<std::string>()),"a parameter without a default");

    // Masks wait beside the project under the names of the photographs.
    exchange::makeMasks(photos,dir/"phone/masks",Mode::environment,{"b.png"},[&](const Project& input,const fs::path& out) {
        require(input.views.size()==3 && !input.views[0].mask,"photographs for masks");
        auto made=input;
        for (size_t i=0;i<made.views.size();++i) { made.views[i].mask=out/("mask-"+std::to_string(i)+".png");write(*made.views[i].mask,"mask"); }
        return made;
    });
    require(tree(dir/"phone/masks").size()==3 && fs::exists(dir/"phone/masks/a-2_msk.png"),"names of masks");

    // The texture again on the phone: the former surface goes on. A new mesh: another surface of the same cloud.
    fs::remove(exchange::marker(run,6));
    auto link=app::readJson(run/"link.json");
    link.erase("surface");
    app::writeJson(run/"link.json",link);
    exchange::pack(photos,run,Mode::environment,{"c.png"},package);
    const auto more=app::readUow(app::openPacked(package));
    const auto& last=more.at("runs").back();
    require(more.at("runs").size()==4 && last.at("source")=="11" && last.at("editRevision")=="r1" && last.at("stage")==5,"surface made on the phone");
    require(more.at("disabled")[3]==true && more.at("layers").back().at("file")==last.at("id").get<std::string>()+"/mesh/mesh.ply","layer made on the phone");

    // Without one of its photographs a calculation is of no use, the older one stays.
    fs::remove(photos/"c.png");
    exchange::pack(photos,run,Mode::environment,{},package);
    const auto less=app::readUow(app::openPacked(package));
    require(less.at("input").at("views").size()==3 && less.at("runs").size()==1 && less.at("runs")[0].at("id")=="run-0" && less.at("layers").empty(),"deleted photograph");
}
}
int main() try {
    app::TempFolder temp;
    const auto photos=temp.dir/"photos",run=temp.dir/"run";
    for (int i=1;i<5;++i) photo(photos/("IMG_"+std::to_string(i)+".png"),i);
    const std::vector<std::string> excluded{"IMG_3.png"};
    exchange::saveInput(exchange::chosen(photos,Mode::turntable,excluded),run);
    write(run/"pairs/pairs.csv","a,b\n");
    write(run/"poses/cameras.json","{\"cameras\":[]}");
    write(run/"poses/sparse.ply","ply\nformat ascii 1.0\nelement vertex 7\nend_header\n");
    write(run/"dense/frame-1.pfm",std::string(200000,'d'));
    write(run/"dense/dense.ply","unfinished");
    for (int k=1;k<4;++k) write(run/("done-"+std::to_string(k)),std::to_string(10*k)+"\n");
    const auto package=temp.dir/pathFromUtf8("\xD0\xA1\xD1\x82\xD1\x83\xD0\xBB 1.uwz");
    std::vector<double> progress;
    exchange::pack(photos,run,Mode::turntable,excluded,package,{[&](double p){progress.push_back(p);}});
    require(std::ranges::is_sorted(progress) && progress.back()==1,"progress");

    // As the desktop opens it; twice, and another package of the same name goes to another folder.
    const auto opened=app::openPacked(package);
    require(opened.stem()==package.stem() && app::openPacked(package)==opened,"the same package must open the same folder");
    const auto doc=app::readUow(opened);
    require(doc.at("input").at("mode")=="turntable" && doc.at("disabled")==app::Json({false,false,true,false}),"photographs");
    require(doc.at("runs").size()==1 && doc.at("runs")[0].at("stage")==3 && doc.at("runs")[0].at("inputs")==app::Json({0,1,3}),"run");
    require(doc.at("layers").size()==1 && doc.at("layers")[0].at("count")==7,"layers");
    app::Bundle bundle;
    bundle.manifest=opened;
    bundle.config=doc;
    bundle.restore("images");
    bundle.restore("depth");
    require(read(bundle.work()/"images/0/IMG_1.png")==read(photos/"IMG_1.png"),"image");
    exchange::pack(photos,run,Mode::turntable,{},package);
    const auto second=app::openPacked(package);
    require(second.parent_path()!=opened.parent_path(),"a changed package must not open the old folder");
    require(exchange::unpack(package,temp.dir/"other/photos",temp.dir/"other/run").excluded.empty() && !exchange::completed(temp.dir/"other/run"),
            "results of other photographs are not continued");

    // Back to the phone.
    app::packProject(opened,package);
    const auto result=exchange::unpack(package,temp.dir/"back/photos",temp.dir/"back/run");
    require(result.mode=="turntable" && result.excluded==excluded && result.name==utf8(package.stem()),"description");
    require(tree(temp.dir/"back/photos")==tree(photos),"photographs differ");
    auto expected=tree(run);
    expected.erase("dense/dense.ply");
    auto returned=tree(temp.dir/"back/run");
    returned.erase("parameters.json");
    returned.erase("link.json");
    require(returned==expected,"results differ");
    require(exchange::names(exchange::loadInput(temp.dir/"back/run"))==exchange::names(exchange::chosen(temp.dir/"back/photos",Mode::turntable,excluded)),
            "the calculation would begin anew");

    desktopProject(temp.dir/"pc");

    // Names that leave the folder, a foreign archive and a damaged one.
    // A project of an earlier version keeps its description.
    const auto former=temp.dir/"former";
    fs::create_directories(former);
    app::Json described{{"name","\xD0\xA1\xD1\x82\xD1\x83\xD0\xBB"},{"mode","object"},{"excluded",{"a.jpg"}}};
    app::writeJson(former/"project.json",described);
    const auto list=exchange::chosen(photos,Mode::turntable,excluded);
    fs::create_directories(former/"run/input");
    app::writeJson(former/"run/input/project.json",app::Json::from_msgpack(encodeProject(list,fs::absolute(former/"run/input"))));
    for (int i=0;i<2;++i) exchange::modernize(former,former/"run");
    described["schema"]=3;
    require(app::readUow(former/"project.uow")==described && !fs::exists(former/"project.json"),"earlier description");
    require(exchange::loadInput(former/"run").views.front().photo==list.views.front().photo.lexically_normal() && !fs::exists(former/"run/input"),"earlier photographs");
    const auto bad=temp.dir/"bad.uwz";
    const auto refused=[&] {
        try { app::unpackProject(bad,temp.dir/("bad-"+app::serial())); } catch (const std::runtime_error&) { return true; }
        return false;
    };
    for (const std::string name:{"cache/../../evil","cache/a:b"}) {
        {
            app::Package out(bad,true);
            out.add(opened,"a.uow",{});
            out.add(opened,name,{});
            out.finish();
        }
        require(refused(),"dangerous name");
    }
    require(!fs::exists(temp.dir/"evil"),"a file outside of the folder");
    {
        app::Package out(bad,true);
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
