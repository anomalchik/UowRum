#pragma once
#include "archive.hpp"

namespace app {
// A project of the console: the same NAME.uow and "cache" as on the desktop, in a folder or named directly.
struct Series {
    Bundle store;
    Project project;
};
inline Series openSeries(fs::path path) {
    path=fs::absolute(path);
    if (fs::is_directory(path)) {
        fs::path found;
        for (const auto& e:fs::directory_iterator(path)) if (isProjectFile(e.path()) && e.is_regular_file()) {
            if (!found.empty()) throw std::runtime_error("Several projects in "+utf8(path)+", name one of them");
            found=e.path();
        }
        if (found.empty()) throw std::runtime_error("No .uow project in "+utf8(path));
        path=found;
    }
    if (!isProjectFile(path)) throw std::runtime_error(tr(S::err_choose_uow));
    Series s;
    s.store.manifest=path;
    s.store.config=readUow(path);
    for (const auto& v:s.store.config.at("input").at("views")) {
        local(s.store.work(),v.at("photo"));
        if (v.contains("mask")) local(s.store.work(),v.at("mask"));
    }
    for (const char* group:{"images","masks"}) s.store.restore(group);
    s.project=decodeProject(Json::to_msgpack(s.store.config.at("input")),s.store.work());
    for (const auto& v:s.project.views) if (!fs::is_regular_file(v.photo) || (v.mask && !fs::is_regular_file(*v.mask)))
        throw std::runtime_error(tr(S::err_archive_shot));
    // Shots switched off in the window stay out here as well.
    const auto disabled=s.store.config.at("disabled").get<std::vector<bool>>();
    for (size_t i=std::min(disabled.size(),s.project.views.size());i--;)
        if (disabled[i]) s.project.views.erase(s.project.views.begin()+std::ptrdiff_t(i));
    return s;
}
// A new folder with FOLDER.uow inside, or the named .uow file.
inline fs::path saveSeries(const Project& project,fs::path dest,bool existing=false) {
    dest=fs::absolute(dest).lexically_normal();
    if (!dest.has_filename()) dest=dest.parent_path();
    auto file=dest;
    bool created=false;
    if (!isProjectFile(dest)) {
        created=fs::create_directories(dest);
        if (!created && !existing) throw std::runtime_error("Choose a new project directory");
        file=dest/dest.filename();file+=".uow";
    }
    if (fs::exists(file)) throw std::runtime_error("The project exists: "+utf8(file));
    try {
        Bundle::Files files;
        const auto input=inputOf(project,files);
        Bundle store;
        store.publish(file,{{"input",input},{"disabled",std::vector<bool>(project.views.size())},{"revision",0u},
                            {"runs",Json::array()},{"layers",Json::array()}},files);
    } catch (...) {
        std::error_code ec;
        if (created) fs::remove_all(dest,ec);
        throw;
    }
    return file;
}
}
