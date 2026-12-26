#include <uowrum/io.hpp>
#include <nlohmann/json.hpp>
#include <fstream>
#include <stdexcept>

namespace ur {
using Json = nlohmann::json;
namespace {
Json encodeMetadata(const Metadata& m) {
    Json data{{"make",m.make},{"model",m.model},{"lens",m.lens},
              {"captured",m.captured},{"orientation",m.orientation}};
    if (m.focalMm) data["focal_mm"]=*m.focalMm;
    if (m.equivalent35Mm) data["equivalent_35mm"]=*m.equivalent35Mm;
    if (m.digitalZoom) data["digital_zoom"]=*m.digitalZoom;
    return data;
}
uint32_t positiveInteger(const Json& value,uint32_t maximum) {
    if (!value.is_number_unsigned() || value==0 || value>maximum)
        throw std::runtime_error("Invalid image size or orientation in project");
    return value.get<uint32_t>();
}
Metadata decodeMetadata(const Json& data) {
    Metadata m;
    m.orientation=uint16_t(positiveInteger(data.at("orientation"),8));
    m.make=data.value("make","");
    m.model=data.value("model","");
    m.lens=data.value("lens","");
    m.captured=data.value("captured","");
    auto read=[&](const char* key) -> std::optional<double> {
        if (!data.contains(key)) return std::nullopt;
        const auto& val=data.at(key);
        if (!val.is_number() || val.get<double>()<=0)
            throw std::runtime_error(std::string("Invalid camera parameter: ")+key);
        return val.get<double>();
    };
    m.focalMm=read("focal_mm");
    m.equivalent35Mm=read("equivalent_35mm");
    m.digitalZoom=read("digital_zoom");
    return m;
}
}
void saveProject(const Project& project, const fs::path& directory,bool allowEmpty) {
    if (!allowEmpty && project.views.empty()) throw std::runtime_error("Empty project");
    const auto root = fs::absolute(directory).lexically_normal();
    auto link = [&](const fs::path& source) {
        auto relative = source.lexically_relative(root);
        return utf8(relative.empty() ? source : relative);
    };
    Json frames = Json::array();
    for (const auto& v : project.views) {
        Json item{{"photo",link(v.photo)},{"width",v.size.width},{"height",v.size.height}};
        if (v.mask) item["mask"] = link(*v.mask);
        item["metadata"]=encodeMetadata(v.metadata);
        frames.push_back(std::move(item));
    }
    Json doc{{"schema",2},{"mode",project.mode==Mode::object ? "object" : project.mode==Mode::environment ? "environment" : "turntable"},
             {"views",std::move(frames)}};
    if (!fs::create_directories(root)) throw std::runtime_error("Choose a new project directory");
    auto temp = root/"project.json.tmp";
    try {
        std::ofstream stream(temp,std::ios::binary);
        stream.exceptions(std::ios::badbit | std::ios::failbit);
        stream << doc.dump(2) << '\n';
        stream.close();
        fs::rename(temp,root/"project.json");
    } catch (...) {
        std::error_code ec;
        fs::remove(temp,ec);
        fs::remove(root,ec);
        throw;
    }
}
Project loadProject(const fs::path& directory,bool allowEmpty) {
    auto root=fs::absolute(directory);
    std::ifstream stream(root/"project.json",std::ios::binary);
    if (!stream) throw std::runtime_error("Cannot open project.json");
    const auto doc=Json::parse(stream);
    const auto& views=doc.at("views");
    const auto schema=positiveInteger(doc.at("schema"),2);
    if (!views.is_array() || (!allowEmpty && views.empty()))
        throw std::runtime_error("Invalid or unsupported project");
    Project p;
    if (doc.at("mode")=="turntable") p.mode=Mode::turntable;
    else if (doc.at("mode")=="environment") p.mode=Mode::environment;
    else if (doc.at("mode")!="object") throw std::runtime_error("Unknown mode");
    for (const auto& item : views) {
        auto path = [&](const char* key){
            return (root/pathFromUtf8(item.at(key).get<std::string>())).lexically_normal();
        };
        View v{path("photo"),std::nullopt,
               {positiveInteger(item.at("width"),32768),positiveInteger(item.at("height"),32768)}};
        if (uint64_t(v.size.width)*v.size.height>64000000)
            throw std::runtime_error("Image exceeds 64 MP");
        if (schema==2) v.metadata=decodeMetadata(item.at("metadata"));
        if (item.contains("mask")) v.mask=path("mask");
        p.views.push_back(std::move(v));
    }
    return p;
}
}
