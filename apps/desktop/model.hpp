#pragma once
#include "../common/placement.hpp"
#include <stb_image.h>

namespace app {
// Fit an area-weighted normal, downweighting faces far from the consensus.
inline double alignBase(Placement& placement,const PreviewMesh& mesh,const std::vector<unsigned>& faces,int axis,bool flip) {
    std::vector<Vec> normals;
    Vec normal{},reference{};
    double maxArea=0;
    for (auto i:faces) {
        auto f=mesh.triangles.at(i);
        auto a=xyz(mesh.vertices[f[0]]);
        auto n=cross(sub(xyz(mesh.vertices[f[1]]),a),sub(xyz(mesh.vertices[f[2]]),a));
        if (dot(n,n)<=1e-24) continue;
        if (dot(n,n)>maxArea) {reference=n;maxArea=dot(n,n);}
        normals.push_back(n);
    }
    normal=unit(reference);
    for (int step=0;step<4;++step) {
        Vec sum{};
        for (auto n:normals) {
            auto c=dot(normal,unit(n));
            auto weight=step?1/(1+100*(1-c*c)):1.;
            sum=sub(sum,mul(n,c<0?weight:-weight));
        }
        normal=unit(sum);
    }
    if (dot(normal,xyz(mesh.vertices[mesh.triangles[faces.front()][0]]))>0) normal=mul(normal,-1);
    if (flip) normal=mul(normal,-1);
    Vec target{};target[axis]=1;
    auto v=cross(normal,target);
    const auto sn=std::sqrt(dot(v,v)),cs=normal[axis];
    Vec rot{};
    if (sn>1e-12) rot=mul(v,1/sn);
    else rot[(axis+1)%3]=1;
    auto& r=placement.rows;
    for (int j=0;j<3;++j) {
        Vec basis{};basis[j]=1;
        auto turn=cross(rot,basis);
        for (int i=0;i<3;++i) r[i][j]=cs*basis[i]+sn*turn[i]+(1-cs)*rot[i]*rot[j];
    }
    double low=INFINITY,high=-INFINITY;
    for (auto i:faces) for (auto id:mesh.triangles[i]) {
        auto h=dot(normal,xyz(mesh.vertices[id]));
        low=std::min(low,h);high=std::max(high,h);
    }
    placement.shift={};
    placement.shift[axis]=-dot(normal,mesh.center)-low*mesh.radius;
    return (high-low)*mesh.radius*placement.scale;
}
// Read the single interleaved primitive emitted by vision/texture.cpp.
struct Glb {
    Json doc;
    std::vector<unsigned char> bin;
    uint32_t vertices{},indices{},imageBytes{};
    explicit Glb(const fs::path& path) {
        auto check=[](bool ok){if(!ok) throw std::runtime_error(tr(S::err_glb_format));};
        std::ifstream in(path,std::ios::binary);in.exceptions(std::ios::failbit|std::ios::badbit);
        auto word=[&](){uint32_t x;in.read(reinterpret_cast<char*>(&x),4);return x;};
        check(word()==0x46546c67 && word()==2 && word()==fs::file_size(path));
        auto size=word();check(size<=1024*1024 && word()==0x4e4f534a);
        std::string text(size,' ');in.read(text.data(),size);doc=Json::parse(text);
        auto bytes=word();check(bytes<=3u*1024*1024*1024 && word()==0x004e4942 && bytes+size+28==fs::file_size(path));
        check(doc.at("asset").at("generator")=="UowRum");
        auto& views=doc.at("bufferViews");
        vertices=doc.at("accessors").at(0).at("count");indices=doc.at("accessors").at(3).at("count");
        imageBytes=views.at(2).at("byteLength");
        check(vertices && vertices<=maxMeshVertices && indices && indices<=3*maxMeshFaces && indices%3==0 &&
              views.at(0).at("byteStride")==32 && views.at(1).at("byteOffset")==vertices*32 &&
              views.at(2).at("byteOffset")==vertices*32+indices*4 && vertices*32ull+indices*4+imageBytes<=bytes);
        bin.resize(bytes);in.read(reinterpret_cast<char*>(bin.data()),bytes);
    }
    PreviewMesh load() const {
        PreviewMesh m;
        auto png=bin.data()+vertices*32+indices*4;
        int w,h,c;
        if (!stbi_info_from_memory(png,imageBytes,&w,&h,&c) || w!=h || w<=0 || w>8192)
            throw std::runtime_error(tr(S::err_glb_texture));
        std::unique_ptr<unsigned char,decltype(&stbi_image_free)> rgba(stbi_load_from_memory(png,imageBytes,&w,&h,&c,4),stbi_image_free);
        if (!rgba) throw std::runtime_error(tr(S::err_glb_texture_damaged));
        m.side=w;m.texture.resize(w*h);std::memcpy(m.texture.data(),rgba.get(),w*h*4);
        Vec lo{INFINITY,INFINITY,INFINITY},hi=mul(lo,-1);
        for (uint32_t i=0;i<vertices;++i) {
            float v[8];std::memcpy(v,bin.data()+32*i,32);
            for (auto x:v) if (!std::isfinite(x) || std::abs(x)>1e12) throw std::runtime_error(tr(S::err_glb_data));
            for (int k=0;k<3;++k) {lo[k]=std::min(lo[k],double(v[k]));hi[k]=std::max(hi[k],double(v[k]));}
            m.uv.push_back({v[6],v[7]});
            auto texel=[&](float a){return int(std::clamp(a,0.f,1.f)*(w-1));};
            m.vertices.push_back({v[0],v[1],v[2],m.texture[texel(v[7])*w+texel(v[6])]});
        }
        m.center=mul(sub(hi,mul(lo,-1)),.5);m.radius=0;
        for (auto p:m.vertices) {auto d=sub(xyz(p),m.center);m.radius=std::max(m.radius,std::sqrt(dot(d,d)));}
        if (!(m.radius>0)) throw std::runtime_error(tr(S::err_glb_empty));
        for (auto& p:m.vertices) {
            auto v=mul(sub(xyz(p),m.center),1/m.radius);p={float(v[0]),float(v[1]),float(v[2]),p.rgb};
        }
        m.triangles.resize(indices/3);std::memcpy(m.triangles.data(),bin.data()+32*vertices,indices*4);
        for (auto f:m.triangles) for (auto i:f) if (i>=vertices) throw std::runtime_error(tr(S::err_glb_index));
        return m;
    }
    void save(const fs::path& path,const Placement& placement,const PreviewMesh& preview) {
        if (fs::exists(path) || vertices!=preview.vertices.size()) throw std::runtime_error(tr(S::err_glb_new_file));
        Vec low{INFINITY,INFINITY,INFINITY},high=mul(low,-1);
        for (uint32_t i=0;i<vertices;++i) {
            float v[8];std::memcpy(v,bin.data()+32*i,32);
            auto p=placement.apply({v[0],v[1],v[2]}),n=placement.rotate({v[3],v[4],v[5]});
            for(int k=0;k<3;++k) {
                v[k]=float(p[k]);v[k+3]=float(n[k]);
                low[k]=std::min(low[k],double(v[k]));high[k]=std::max(high[k],double(v[k]));
            }
            std::memcpy(bin.data()+32*i,v,32);
        }
        doc["accessors"][0]["min"]=low;doc["accessors"][0]["max"]=high;
        auto count=preview.triangles.size()*3;
        if (count>indices || !count) throw std::runtime_error(tr(S::err_glb_faces));
        std::memcpy(bin.data()+32*vertices,preview.triangles.data(),count*4);
        doc["accessors"][3]["count"]=count;
        std::string text=doc.dump();while(text.size()%4) text+=' ';
        auto tmp=path;tmp+="."+serial()+".tmp";
        std::ofstream out(tmp,std::ios::binary);out.exceptions(std::ios::badbit|std::ios::failbit);
        auto word=[&](uint32_t n){out.write(reinterpret_cast<char*>(&n),4);};
        word(0x46546c67);word(2);word(uint32_t(28+text.size()+bin.size()));word(uint32_t(text.size()));word(0x4e4f534a);
        out.write(text.data(),text.size());word(uint32_t(bin.size()));word(0x004e4942);
        out.write(reinterpret_cast<const char*>(bin.data()),bin.size());out.close();fs::rename(tmp,path);
    }
};
}
