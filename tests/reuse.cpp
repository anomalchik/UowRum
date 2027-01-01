// Photographs added to a series: known pairs are copied, only the new ones are compared.
#include "../apps/common/stages.hpp"
#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STB_IMAGE_WRITE_STATIC
#include <stb_image_write.h>
#include <iostream>
#include <random>
using namespace ur;
namespace {
void require(bool ok,const char* what) { if (!ok) throw std::runtime_error(what); }
constexpr int world=1100,w=640,h=480;
// A window of one large random picture.
void photo(const fs::path& file,const std::vector<uint8_t>& picture,int x0,int y0) {
    std::vector<uint8_t> pixels(size_t(w)*h*3);
    for (int y=0;y<h;++y) for (int x=0;x<w*3;++x) pixels[size_t(y)*w*3+size_t(x)]=picture[(size_t(y+y0)*world+size_t(x0))*3+size_t(x)];
    std::string png;
    stbi_write_png_to_func([](void* out,void* data,int n) { static_cast<std::string*>(out)->append(static_cast<char*>(data),size_t(n)); },&png,w,h,3,pixels.data(),w*3);
    std::ofstream(file,std::ios::binary)<<png;
}
std::vector<std::string> lines(const fs::path& file) {
    std::ifstream in(file,std::ios::binary);
    std::vector<std::string> list;
    for (std::string s;std::getline(in,s);) list.push_back(s);
    return list;
}
}
int main() try {
    const auto dir=fs::temp_directory_path()/("uowrum-reuse-"+app::serial());
    fs::create_directories(dir/"photos");
    std::mt19937 random(7);
    std::vector<uint8_t> picture(size_t(world)*world*3,90);
    for (int k=0;k<5000;++k) {
        const int x=int(random()%world),y=int(random()%world),a=3+int(random()%22),b=3+int(random()%22);
        const uint8_t c[3]{uint8_t(random()),uint8_t(random()),uint8_t(random())};
        for (int j=y;j<std::min(world,y+b);++j) for (int i=x;i<std::min(world,x+a);++i) for (int n=0;n<3;++n) picture[(size_t(j)*world+size_t(i))*3+size_t(n)]=c[n];
    }
    std::vector<View> views;
    for (int i=0;i<5;++i) {
        const auto file=dir/"photos"/(std::string(1,char('a'+i))+".png");
        photo(file,picture,40*i,25*i);
        views.push_back({file,{},{w,h}});
    }
    const app::Json cfg{{"maxFeatures",1500},{"photoSide",640},{"matchRatio",84},{"guided",true}};
    const PairOptions all{std::nullopt,false};
    const auto series=[&](std::vector<size_t> list) {
        Project p{Mode::object,{}};
        for (auto i:list) p.views.push_back(views[i]);
        return p;
    };
    app::matchPairs(series({0,1,2,3}),dir/"first",cfg,false,all,{},{});
    require(lines(dir/"first/observations.csv").size()>600,"the pictures have matches");

    // One more photograph: the same result as from scratch.
    const auto five=series({0,1,2,3,4});
    auto r=app::matchPairs(five,dir/"added",cfg,false,all,{dir/"first"},{});
    require(r.pairs==10 && r.reused==6,"only pairs with the new photograph are compared");
    app::matchPairs(five,dir/"scratch",cfg,false,all,{},{});
    for (auto name:{"pairs.csv","observations.csv"}) require(lines(dir/"added"/name)==lines(dir/"scratch"/name),"equal to a full calculation");

    // Nothing new, another order, one photograph less. The best of several former calculations is taken.
    r=app::matchPairs(series({4,2,0,1}),dir/"order",cfg,false,all,{dir/"first",dir/"missing",dir/"added"},{});
    require(r.pairs==6 && r.reused==6,"all pairs are known");
    const auto rows=lines(dir/"order/observations.csv"),old=lines(dir/"added/observations.csv");
    const auto count=[](const std::vector<std::string>& list,const std::string& pair) { return std::ranges::count_if(list,[&](const auto& s){return s.starts_with(pair);}); };
    require(count(rows,"1,2,")==count(old,"3,5,") && count(rows,"3,4,")==count(old,"1,2,") && count(rows,"1,2,")>0,"pairs under new numbers");
    const auto first=*std::ranges::find_if(old,[](const auto& s){return s.starts_with("3,5,");});
    const auto cut=[](const std::string& s) { std::vector<std::string> f;std::istringstream in(s);for (std::string x;std::getline(in,x,',');) f.push_back(x);return f; };
    const auto a=cut(first),b=cut(*std::ranges::find_if(rows,[](const auto& s){return s.starts_with("1,2,");}));
    require(a[2]==b[3] && a[3]==b[2] && a[4]==b[6] && a[5]==b[7] && a[6]==b[4] && a[7]==b[5] && a[8]==b[8],"sides of a pair change places");

    // Another picture under the same name is a new one; other parameters and the wish of the user repeat everything.
    photo(views[1].photo,picture,300,200);
    require(app::matchPairs(five,dir/"replaced",cfg,false,all,{dir/"added"},{}).reused==6,"a replaced photograph");
    auto other=cfg;
    other["maxFeatures"]=1000;
    require(app::matchPairs(five,dir/"other",other,false,all,{dir/"replaced"},{}).reused==0,"other parameters");
    other=cfg;
    other["rematch"]=true;
    require(app::matchPairs(five,dir/"again",other,false,all,{dir/"replaced"},{}).reused==0,"everything again");

    // Features of another program version or device do not fit: the numbers would mean other points.
    fs::copy(dir/"first",dir/"foreign");
    auto text=lines(dir/"foreign/observations.csv");
    std::ofstream out(dir/"foreign/observations.csv",std::ios::binary);
    for (auto& s:text) { if (const auto at=s.find('.');at!=std::string::npos) s[at-1]=s[at-1]=='5'?'6':'5';out<<s<<'\n'; }
    out.close();
    photo(views[1].photo,picture,40,25);
    r=app::matchPairs(five,dir/"checked",cfg,false,all,{dir/"foreign"},{});
    require(r.reused==0 && lines(dir/"checked/observations.csv")==lines(dir/"scratch/observations.csv"),"features that differ");
    fs::remove_all(dir);
    std::cout<<"Reuse of pairs: ok\n";
} catch (const std::exception& e) {
    std::cerr<<e.what()<<'\n';return 1;
}
