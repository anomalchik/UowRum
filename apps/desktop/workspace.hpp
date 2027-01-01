#pragma once
#include "view.h"
#include "../common/locale.hpp"
#include <uowrum/io.hpp>
#include <algorithm>
#include <cstring>
#include <future>
#include <iomanip>
#include <sstream>
#include <fstream>
#include <map>
#include <cmath>
#include <miniz.h>
#include "../../io/exif.hpp"

namespace app {
using namespace ur;
using Text=slint::SharedString;
using Images=std::shared_ptr<Project>;
template<class T> using Rows=slint::VectorModel<T>;

struct Frame {
    uint32_t w,h;
    std::vector<uint32_t> pixels;
    long long ms;
};
inline slint::Image display(const Frame& f) {
    if (f.pixels.empty()) return {};
    slint::SharedPixelBuffer<slint::Rgba8Pixel> b(f.w,f.h);
    std::memcpy(b.begin(),f.pixels.data(),f.pixels.size()*4);
    return slint::Image(b);
}
inline Frame sample(const View& v,const ImageData& image,unsigned limit,bool overlay) {
    const auto o=v.orientation();
    auto [w,h]=o.displaySize();
    const uint32_t stride=(std::max(w,h)+limit-1)/limit;
    Frame result{(w+stride-1)/stride,(h+stride-1)/stride,{},0};
    result.pixels.reserve(result.w*result.h);
    for (unsigned y=0;y<result.h;++y) for (unsigned x=0;x<result.w;++x) {
        const auto p=o.toRaw({double(x*stride),double(y*stride)});
        size_t i=size_t(p.y)*v.size.width+size_t(p.x);
        const auto rgb=image.rgb.data()+3*i;
        unsigned r=rgb[0],g=rgb[1],b=rgb[2];
        if (overlay && !image.mask.empty() && image.mask[i]<128) {
            r=r/3+108; g=g/3+20; b=b/3+23;
        }
        result.pixels.push_back(0xff000000u|r|(g<<8)|(b<<16));
    }
    return result;
}
inline Frame photo(View v,bool overlay) {
    return sample(v,loadImage(v,overlay && v.mask.has_value()),2000,overlay);
}
struct Preview {
    Frame plain{},masked{};
    std::optional<S> issue;
    bool readable=false;
    Metadata actual;
};
inline bool intact(const fs::path& path) {
    std::ifstream file(path,std::ios::binary);
    unsigned char header[8]{};
    if (!file.read(reinterpret_cast<char*>(header),8)) return false;
    if (header[0]==255 && header[1]==216) {
        // The decoder can tolerate truncation: require EOI after the scan.
        file.seekg(-2,std::ios::end);
        if (file.get()==255 && file.get()==217) return true;
        file.seekg(2);
        bool scan=false;
        int previous=0;
        for (int x;(x=file.get())>=0;previous=x) {
            if (previous==255 && x==218) scan=true;
            if (scan && previous==255 && x==217) return true;
        }
        return false;
    }
    if (std::memcmp(header,"\x89PNG\r\n\x1a\n",8)) return false;
    auto be=[](unsigned char* p){return uint32_t(p[0])<<24|uint32_t(p[1])<<16|uint32_t(p[2])<<8|p[3];};
    unsigned char block[32768];
    while (file.read(reinterpret_cast<char*>(header),8)) {
        auto left=be(header);
        uint32_t crc=mz_crc32(0,header+4,4);
        while (left) {
            auto n=std::min(left,32768u);
            if (!file.read(reinterpret_cast<char*>(block),n)) return false;
            crc=mz_crc32(crc,block,n);left-=n;
        }
        if (!file.read(reinterpret_cast<char*>(block),4) || crc!=be(block)) return false;
        if (!std::memcmp(header+4,"IEND",4)) return be(header)==0;
    }
    return false;
}
inline std::optional<S> difference(const Metadata& a,const Metadata& b) {
    auto close=[](auto x,auto y){return x==y || (x && y && std::abs(*x-*y)<=.005*std::max(*x,*y));};
    if (a.make!=b.make || a.model!=b.model) return S::camera_model;
    if (a.lens!=b.lens) return S::lens;
    if (!close(a.focalMm,b.focalMm)) return S::focal;
    if (!close(a.equivalent35Mm,b.equivalent35Mm)) return S::equivalent;
    if (!close(a.digitalZoom,b.digitalZoom)) return S::digital_zoom;
    return {};
}
inline Preview inspect(const View& v) {
    Preview result;
    try {
        if (!intact(v.photo)) {result.issue=S::bad_file;return result;}
        auto im=loadImage(v,false);
        result.readable=true;
        try {result.actual=readJpegMetadata(v.photo);} catch (const std::exception&) {}
        result.plain=sample(v,im,240,false);
        if (v.mask) {
            if (!intact(*v.mask)) {result.issue=S::bad_mask;return result;}
            im.mask=loadMask(v);
            result.masked=sample(v,im,240,true);
            if (std::ranges::none_of(im.mask,[](uint8_t x){return x>=128;})) result.issue=S::empty_mask;
        }
        if (!estimatePinhole(v.size,v.metadata)) result.issue=S::no_focal;
        if (!result.issue) {
            // Reject only a uniform foreground. A thumbnail alone cannot
            // predict registration, blur or overlap with another camera.
            unsigned low=765,high=0;
            for (size_t i=0;i<im.rgb.size()/3 && high<=low;++i) {
                if (!im.mask.empty() && im.mask[i]<128) continue;
                unsigned value=im.rgb[i*3]+im.rgb[i*3+1]+im.rgb[i*3+2];
                low=std::min(low,value); high=std::max(high,value);
            }
            if (high<=low) result.issue=S::no_contrast;
        }
    } catch (const std::exception&) { result.issue=result.plain.pixels.empty()?S::read_error:S::mask_error; }
    return result;
}
inline std::string mm(std::optional<double> n) {
    if (!n) return "—";
    std::ostringstream out; out<<std::setprecision(5)<<*n; return tr(S::millimetres,out.str());
}
struct Group {
    std::string title;
    std::vector<int> ids;
    bool expanded=true;
    size_t unnamed=0; // position among cameras without an EXIF model
};
// Keys rather than text, so the language can change without a new scan.
struct Warning {
    std::optional<S> kind,detail;
    std::string text() const {return kind?tr(*kind,detail?tr(*detail):""):"";}
};
class Workspace {
    Viewer& ui;
    Images project;
    std::shared_ptr<Rows<Shot>> shots;
    std::vector<Group> groups;
    std::vector<int> rows;
    std::future<Preview> future;
    size_t epoch{},pendingEpoch{},next{},pending{};
    int included{},checked{};
    std::vector<int> readable;
    std::vector<Warning> warnings;
    std::vector<std::optional<S>> issues;
    void describe(size_t i,Shot& row) const {
        row.reason=tr(row.state<0?issues[i].value_or(S::read_error):!row.state?S::shot_checking:
                      row.enabled?S::shot_used:S::shot_excluded);
        row.warning=Text(warnings[i].text());
    }
    void profile() {
        auto compare=[&](int a,int b){
            auto& x=project->views[a];auto& y=project->views[b];
            return x.size==y.size?difference(x.metadata,y.metadata):std::optional(S::size);
        };
        int candidate=0,balance=0;
        for (int i:readable) {
            if (!balance) candidate=i;
            balance+=compare(i,candidate)?-1:1;
        }
        auto matches=std::ranges::count_if(readable,[&](int i){return !compare(i,candidate);});
        for (int i:readable) {
            auto row=*shots->row_data(i);
            auto diff=compare(i,candidate);
            if (!warnings[i].kind) {
                if (size_t(matches)*2<=readable.size()) warnings[i]={S::no_majority,{}};
                else if (diff) warnings[i]={S::differs,diff};
                else if (project->views[i].metadata.model.empty()) warnings[i]={S::no_exif_model,{}};
            }
            describe(i,row);shots->set_row_data(i,row);
        }
        properties();
    }
    void rebuildTree() {
        std::vector<Branch> tree;
        for (size_t g=0;g<groups.size();++g) {
            auto& group=groups[g];
            tree.push_back({Text(group.title),int(g),-1,group.expanded,int(group.ids.size())});
            for (int i:group.ids) {
                rows[i]=group.expanded?int(tree.size()):-1;
                if (group.expanded) tree.push_back({shots->row_data(i)->filename,int(g),i,false,0});
            }
        }
        ui.set_tree(std::make_shared<Rows<Branch>>(std::move(tree)));
    }
    void properties() {
        const int g=ui.get_group(),i=ui.get_current();
        if (g<0 && (i<0 || !ui.get_photo())) return;
        const bool camera=g>=0;
        const int id=camera?groups[g].ids.front():i;
        auto shot=*shots->row_data(id);
        const auto& group=groups[shot.camera];
        const auto& v=project->views[id];
        const auto& meta=v.metadata;
        auto [w,h]=v.orientation().displaySize();
        std::vector<Field> fields;
        auto add=[&](const char* key,const std::string& value){fields.push_back({key,Text(value.empty()?"—":value)});};
        if (camera) {
            add(tr(S::camera),group.title);
            add(tr(S::shots),std::to_string(group.ids.size()));
            add(tr(S::maker),meta.make);
            add(tr(S::lens),meta.lens);
        } else {
            add(tr(S::file),utf8(v.photo.filename()));
            add(tr(S::camera),group.title);
            add(tr(S::status),std::string(std::string_view(shot.reason)));
            add(tr(S::alignment),tr(shot.pose==1?S::pose_ok:shot.pose==-1?S::pose_none:shot.pose==2?S::pose_stale:S::pose_unknown));
            if (warnings[id].kind) add(tr(S::profile),warnings[id].text());
            add(tr(S::mask),!v.mask?std::string(tr(S::no)):utf8(v.mask->filename()));
        }
        add(tr(S::size),std::to_string(w)+" × "+std::to_string(h));
        add(tr(S::focal),mm(meta.focalMm));
        add(tr(S::equivalent),mm(meta.equivalent35Mm));
        if (!camera) add(tr(S::captured),meta.captured);
        ui.set_fields(std::make_shared<Rows<Field>>(std::move(fields)));
    }
public:
    explicit Workspace(Viewer& win):ui(win) {}
    void retranslate() {
        if (!shots) return;
        for (auto& group:groups) if (group.unnamed) group.title=tr(S::camera_number,group.unnamed);
        for (size_t i=0;i<shots->row_count();++i) {
            auto row=*shots->row_data(i);describe(i,row);shots->set_row_data(i,row);
        }
        rebuildTree();properties();
    }
    void poses(const std::vector<int>& status) {
        if (!shots) return;
        for (size_t i=0;i<shots->row_count();++i) {
            auto s=*shots->row_data(i);s.pose=i<status.size()?status[i]:0;shots->set_row_data(i,s);
        }
        properties();
    }
    std::vector<bool> excluded() const {
        std::vector<bool> result;
        if (shots) for (size_t i=0;i<shots->row_count();++i) {
            auto s=*shots->row_data(i);
            result.push_back(s.state>=0 && !s.enabled);
        }
        return result;
    }
    void reset(Images p,const std::vector<bool>& disabled={}) {
        ++epoch; project=p;
        next=included=checked=0;
        groups.clear(); rows.assign(p->views.size(),-1);
        readable.clear();warnings.assign(p->views.size(),{});issues.assign(p->views.size(),{});
        std::vector<Shot> data;
        bool masks=false;
        size_t unnamed=0;
        for (auto& v:p->views) {
            auto& m=v.metadata;
            size_t g=0;
            for (;g<groups.size();++g) {
                auto& first=p->views[groups[g].ids.front()];
                auto& a=first.metadata;
                if (!m.model.empty() && m.model==a.model && m.make==a.make) break;
                if (a.make==m.make && a.model==m.model && a.lens==m.lens && first.size==v.size &&
                    a.focalMm==m.focalMm && a.equivalent35Mm==m.equivalent35Mm && a.digitalZoom==m.digitalZoom) break;
            }
            if (g==groups.size()) {
                if (m.model.empty()) {++unnamed;groups.push_back({tr(S::camera_number,unnamed),{},true,unnamed});}
                else groups.push_back({m.model,{}});
            }
            groups[g].ids.push_back(int(data.size()));
            masks|=v.mask.has_value();
            bool enabled=data.size()>=disabled.size() || !disabled[data.size()];
            data.push_back({Text(utf8(v.photo.filename())),{},{},0,tr(S::shot_checking),bool(v.mask),enabled,int(g)});
        }
        for (size_t i=0;i<groups.size();++i) {
            const auto& m=p->views[groups[i].ids.front()].metadata;
            if (!m.model.empty() && std::ranges::count_if(groups,[&](auto& g) {
                    return p->views[g.ids.front()].metadata.model==m.model;
                })>1) groups[i].title+=" · "+std::to_string(i+1);
        }
        shots=std::make_shared<Rows<Shot>>(std::move(data));
        ui.set_shots(shots); ui.set_current(-1); ui.set_group(-1);
        ui.set_masks(false); ui.set_has_masks(masks);
        ui.set_checked(0);ui.set_included(0);ui.set_fields(std::make_shared<Rows<Field>>());
        rebuildTree();
    }
    void tick() {
        if (future.valid()) {
            if (future.wait_for(std::chrono::milliseconds(0))!=std::future_status::ready) return;
            auto result=future.get();
            if (pendingEpoch==epoch) {
                Shot row=*shots->row_data(pending);
                if (result.readable) {
                    readable.push_back(int(pending));
                    auto& v=project->views[pending];
                    if (!result.actual.model.empty()) {
                        auto diff=difference(result.actual,v.metadata);
                        if (diff) warnings[pending]={S::exif_differs,diff};
                    }
                }
                row.thumb=display(result.plain);
                row.masked=result.masked.pixels.empty()?row.thumb:display(result.masked);
                issues[pending]=result.issue;row.state=result.issue?-1:1;row.enabled=row.enabled && row.state==1;
                describe(pending,row);
                included+=row.enabled;
                shots->set_row_data(pending,row);
                ui.set_checked(++checked);ui.set_included(included);
                if (checked==int(project->views.size())) profile();
                if (int(pending)==ui.get_current()) properties();
            }
        }
        if (project && next<project->views.size()) {
            pendingEpoch=epoch; pending=next++;
            future=std::async(std::launch::async,inspect,project->views[pending]);
        }
    }
    void select(int i) {
        ui.set_group(-1);ui.set_current(i);
        auto& group=groups[shots->row_data(i)->camera];
        if (!group.expanded) {group.expanded=true;rebuildTree();}
        ui.invoke_reveal(i,rows[i]);
        properties();
    }
    void camera(int g,bool fold) {
        if (g<0 || g>=int(groups.size())) return;
        if (fold) {groups[g].expanded=!groups[g].expanded; rebuildTree();}
        ui.set_group(g); properties();
    }
    void toggle(int i) {
        if (i<0 || i>=int(shots->row_count()) || ui.get_busy()) return;
        auto row=*shots->row_data(i);
        if (row.state!=1) return;
        row.enabled=!row.enabled;
        describe(i,row);
        included+=row.enabled?1:-1;
        ui.set_included(included);shots->set_row_data(i,row);properties();
    }
    Images selected() const {
        auto out=std::make_shared<Project>();
        out->mode=project->mode;
        for (size_t i=0;i<project->views.size();++i) {
            auto row=*shots->row_data(i);
            if (row.enabled && row.state==1) out->views.push_back(project->views[i]);
        }
        return out;
    }
};
}
