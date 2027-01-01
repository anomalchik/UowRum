#include <uowrum/io.hpp>
#include <chrono>
#include <iostream>
#include <stdexcept>

namespace {
void require(bool condition,const char* message) {
    if (!condition) throw std::runtime_error(message);
}
template<class F> void rejects(F f) {
    try { f(); } catch (const std::exception&) { return; }
    throw std::runtime_error("Expected failure");
}
}
int main() try {
    using namespace ur;
    ScanOptions o;
    std::vector<fs::path> paths{"z_msk.png","a.jpg","z.PNG","a_msk.png","readme.txt"};
    auto s=matchFiles(o,paths,paths);
    require(s.matched==2 && s.views.size()==2 && s.views[0].photo=="a.jpg","pairing/order");
    require(!selectPhotos(s,Mode::object,false).views[0].mask,"masks must be opt-in");
    require(selectPhotos(s,Mode::turntable,true).views[1].mask=="z_msk.png","mask selection");
    o.pattern="mask_{stem}.png";
    o.masks="other";
    s=matchFiles(o,paths,{"other/mask_a.png","other/mask_unused.png"});
    require(s.views.size()==2 && s.matched==1 && s.unused==1,"external masks");
    rejects([&]{selectPhotos(s,Mode::object,true);});
    rejects([&]{matchFiles(o,{"a.jpg","a.jpeg"},{"other/mask_a.png"});});
    rejects([&]{matchFiles(o,{"a.jpg"},{"mask_a.png","MASK_A.PNG"});});
    o.pattern="../{stem}.png";
    rejects([&]{matchFiles(o,paths,paths);});
    auto root=fs::temp_directory_path()/("ur-test-"+std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    Project p{Mode::turntable,{{root/"abc.jpg",root/"abc_msk.png",{4096,3072}}}};
    p.views[0].metadata={"Maker","Model","Lens","2026:12:18 12:00:00",5.59,24.,1.0222,6};
    const auto packed=encodeProject(p,root);
    auto loaded=decodeProject(packed,root);
    require(loaded.mode==p.mode && loaded.views.size()==1 && loaded.views[0].mask==p.views[0].mask
            && loaded.views[0].size==p.views[0].size
            && loaded.views[0].metadata==p.views[0].metadata,"round trip");
    rejects([&]{decodeProject(std::span(packed).first(packed.size()/2),root);});
    rejects([&]{decodeProject(encodeProject({}),root);});
    require(decodeProject(encodeProject({}),root,true).views.empty(),"empty project");
    return 0;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
