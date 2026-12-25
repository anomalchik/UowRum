#include <uowrum/project.hpp>
#include <algorithm>
#include <map>
#include <set>
#include <stdexcept>

namespace ur {
std::string utf8(const fs::path& path) {
    const auto s = path.generic_u8string();
    return {reinterpret_cast<const char*>(s.data()), s.size()};
}
fs::path pathFromUtf8(const std::string& s) {
    return fs::path(std::u8string(s.begin(), s.end()));
}

static std::string lower(std::string s) {
    for (auto& c : s) if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
    return s;
}
static bool png(const fs::path& p) { return lower(utf8(p.extension())) == ".png"; }

Scan matchFiles(const ScanOptions& options, const std::vector<fs::path>& photos,
                const std::vector<fs::path>& masks) {
    const auto& pat = options.pattern;
    const auto pos = pat.find("{stem}");
    if (pos == std::string::npos || pat.find("{stem}", pos + 6) != std::string::npos ||
        pat.find_first_of("/\\:") != std::string::npos || !lower(pat).ends_with(".png"))
        throw std::invalid_argument("Expected a PNG filename with one {stem} token");
    std::map<std::string,fs::path> index;
    for (const auto& p : masks) {
        if (!png(p)) continue;
        if (!index.emplace(lower(utf8(p.filename())), p).second)
            throw std::runtime_error("Ambiguous mask: " + utf8(p));
    }
    // Reserve sidecars before building the photo list, including in unmasked mode.
    std::set<fs::path> sidecars;
    std::map<fs::path,fs::path> pairs;
    for (const auto& p : photos) {
        const auto ext = lower(utf8(p.extension()));
        if (ext != ".jpg" && ext != ".jpeg" && ext != ".png") continue;
        const auto stem = utf8(p.stem());
        const auto it = index.find(lower(pat.substr(0,pos) + stem + pat.substr(pos+6)));
        if (it != index.end() && p != it->second) {
            pairs.emplace(p,it->second);
            sidecars.insert(it->second);
        }
        // A different external template must not turn local default masks into views.
        if (png(p) && lower(stem).ends_with("_msk")) sidecars.insert(p);
    }
    Scan result;
    std::set<fs::path> used;
    for (const auto& p : photos) {
        if (sidecars.contains(p)) continue;
        const auto ext = lower(utf8(p.extension()));
        if (ext != ".jpg" && ext != ".jpeg" && ext != ".png") continue;
        View v{p, std::nullopt, {}};
        if (auto it = pairs.find(p); it != pairs.end()) {
            if (!used.insert(it->second).second)
                throw std::runtime_error("Multiple photos match " + utf8(it->second));
            v.mask = it->second;
        }
        result.views.push_back(std::move(v));
    }
    std::sort(result.views.begin(),result.views.end(),[](const View& a,const View& b){
        return utf8(a.photo.filename()) < utf8(b.photo.filename());
    });
    if (result.views.empty()) throw std::runtime_error("No JPEG or PNG photos found");
    result.matched = used.size();
    for (const auto& [name,p] : index) {
        if (!used.contains(p) && (sidecars.contains(p) || options.masks != std::nullopt))
            ++result.unused;
    }
    return result;
}
Project selectPhotos(Scan scan, Mode mode, bool useMasks) {
    if (useMasks && scan.matched != scan.views.size())
        throw std::runtime_error("Incomplete mask set; check directory/template or import without --use-masks");
    if (!useMasks) for (auto& v : scan.views) v.mask.reset();
    return {mode,std::move(scan.views)};
}
}
