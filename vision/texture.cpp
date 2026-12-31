#include "texture.hpp"
#include "surface.hpp"
#include <uowrum/preview.hpp>
#include <uowrum/io.hpp>
#include <xatlas.h>
#include <nlohmann/json.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <bit>
#include <charconv>
#include <fstream>
#include <memory>
#include <numeric>

namespace ur {
namespace {
using namespace sfm;
using Json=nlohmann::json;
using Face=std::array<uint32_t,3>;
using UV=cv::Vec2d;
struct Point {
    cv::Vec3f position;
    cv::Vec3b rgb;
    V normal{};
};
struct Geometry {
    std::vector<Point> points;
    std::vector<Face> faces;
};
Geometry load(const fs::path& dir,std::optional<size_t> maps) {
    static_assert(std::endian::native==std::endian::little);
    std::ifstream report(dir/"mesh.json");
    const auto doc=Json::parse(report);
    const size_t n=doc.at("vertices"),m=doc.at("faces");
    if (doc.at("schema")!=1 || (maps && doc.at("maps")!=*maps) || !n || !m || n>maxMeshVertices || m>maxMeshFaces)
        throw std::runtime_error("Incompatible mesh or texture budget exceeded");
    std::ifstream in(dir/"mesh.ply",std::ios::binary);
    in.exceptions(std::ios::failbit|std::ios::badbit);
    auto expect=[&](const std::string& line) {
        std::string s;
        std::getline(in,s);
        if (s!=line) throw std::runtime_error("Expected UowRum binary mesh");
    };
    expect("ply"); expect("format binary_little_endian 1.0");
    expect("element vertex "+std::to_string(n));
    for (auto key:{"x","y","z"}) expect(std::string("property float ")+key);
    for (auto key:{"red","green","blue"}) expect(std::string("property uchar ")+key);
    expect("element face "+std::to_string(m));
    expect("property list uchar int vertex_indices"); expect("end_header");
    if (fs::file_size(dir/"mesh.ply")!=size_t(in.tellg())+15*n+13*m)
        throw std::runtime_error("Unexpected mesh length");
    Geometry g;
    g.points.resize(n); g.faces.resize(m);
    for (auto& p:g.points) {
        in.read(reinterpret_cast<char*>(p.position.val),12);
        in.read(reinterpret_cast<char*>(p.rgb.val),3);
        if (!(cv::norm(p.position)<1e12)) throw std::runtime_error("Invalid mesh position");
    }
    for (auto& f:g.faces) {
        if (in.get()!=3) throw std::runtime_error("Non-triangular mesh");
        in.read(reinterpret_cast<char*>(f.data()),12);
        for (auto j:f) if (j>=n) throw std::runtime_error("Invalid face index");
        const V a=g.points[f[0]].position,b=g.points[f[1]].position,c=g.points[f[2]].position;
        const V normal=(b-a).cross(c-a);
        if (!(normal.dot(normal)>0)) throw std::runtime_error("Empty face");
        for (auto j:f) g.points[j].normal+=normal;
    }
    for (auto& p:g.points) {
        const double length=cv::norm(p.normal);
        // Two opposite faces of a thin fold cancel out; any direction will do.
        p.normal=length>0?p.normal*(1./length):V(0,0,1);
    }
    return g;
}
struct Layout {
    std::vector<UV> uv;
    std::vector<uint32_t> original,indices;
    uint32_t charts{};
};
// Pixels per unit of length in the photo that shows each vertex best, 0 where no photo does.
std::vector<float> sharpness(const Project& project,const Geometry& g,const std::vector<Camera>& cams,
                             const std::vector<size_t>& maps,const DepthReader& depths) {
    std::vector<float> out(g.points.size());
    for (size_t i:maps) {
        const auto& cam=cams[i];
        const auto& k=cam.k;
        const double focal=k.fx*project.views[i].size.width/k.size.width;
        const auto z=depths(i);
        surface::parallel(g.points.size(),[&](size_t j) {
            const V p=cam.r*V(g.points[j].position)+cam.t;
            if (p[2]<=0) return;
            const double x=k.fx*p[0]/p[2]+k.cx+.5,y=k.fy*p[1]/p[2]+k.cy+.5;
            if (!(x>=0 && y>=0 && x<k.size.width && y<k.size.height)) return;
            if (std::abs(z[size_t(y)*k.size.width+size_t(x)]/p[2]-1.)>=.01) return;
            const double facing=-(cam.r*g.points[j].normal).dot(p)/cv::norm(p);
            if (facing>.35) out[j]=std::max(out[j],float(focal/p[2]*facing));
        });
    }
    return out;
}
// Fine relief would tear the UV map into tiny charts, most of the atlas going to the gaps
// between them. Charts are therefore laid out on a smoothed copy of the surface.
std::vector<cv::Vec3f> smoothed(const Geometry& g) {
    std::vector<cv::Vec3f> out(g.points.size());
    for (size_t i=0;i<out.size();++i) out[i]=g.points[i].position;
    if (g.faces.size()<10000) return out;
    std::vector<cv::Vec3f> sum(out.size());
    std::vector<float> count(out.size());
    for (int pass=0;pass<40;++pass) {
        std::fill(sum.begin(),sum.end(),cv::Vec3f{});
        std::fill(count.begin(),count.end(),0.f);
        for (const auto& f:g.faces) for (int j=0;j<3;++j) {
            sum[f[j]]+=out[f[(j+1)%3]]+out[f[(j+2)%3]];
            count[f[j]]+=2;
        }
        // Alternating signs keep the surface from shrinking.
        const float step=pass%2?-.53f:.5f;
        for (size_t i=0;i<out.size();++i) if (count[i]>0) out[i]+=(sum[i]*(1/count[i])-out[i])*step;
    }
    return out;
}
Layout unwrap(const Geometry& g,const std::vector<float>& sharp,uint32_t size,Progress progress) {
    std::unique_ptr<xatlas::Atlas,decltype(&xatlas::Destroy)> atlas(xatlas::Create(),xatlas::Destroy);
    if (progress.notify) xatlas::SetProgressCallback(atlas.get(),[](xatlas::ProgressCategory category,int percent,void* data){
        constexpr double boundary[]={0,.05,.65,.95,1};
        const auto i=static_cast<size_t>(category);
        (*static_cast<Progress*>(data))(std::lerp(boundary[i],boundary[i+1],percent/100.));
        return true;
    },&progress);
    // Chart growth slows down sharply with mesh size. Split large meshes in space:
    // xatlas also processes separate parts in parallel.
    constexpr size_t part=30000;
    std::vector<uint32_t> order(g.faces.size());
    std::iota(order.begin(),order.end(),0u);
    struct Range { size_t begin,end; };
    std::vector<Range> open{{0,order.size()}},parts;
    while (!open.empty()) {
        const auto r=open.back();
        open.pop_back();
        if (r.end-r.begin<=part*2) { parts.push_back(r); continue; }
        auto corner=[&](uint32_t f){return g.points[g.faces[f][0]].position;};
        cv::Vec3f lo=corner(order[r.begin]),hi=lo;
        for (size_t i=r.begin;i<r.end;++i) for (int j=0;j<3;++j) {
            const float x=corner(order[i])[j];
            lo[j]=std::min(lo[j],x); hi[j]=std::max(hi[j],x);
        }
        const auto size3=hi-lo;
        const int axis=int(std::max_element(size3.val,size3.val+3)-size3.val);
        const size_t mid=(r.begin+r.end)/2;
        std::nth_element(order.begin()+r.begin,order.begin()+mid,order.begin()+r.end,
                         [&](auto a,auto b){return corner(a)[axis]<corner(b)[axis];});
        open.push_back({r.begin,mid}); open.push_back({mid,r.end});
    }
    // Texels follow the photos: a part shown from close up gets more of them than a distant one.
    auto typical=[](std::vector<float> values) {
        std::erase(values,0.f);
        if (values.empty()) return 0.f;
        const auto mid=values.begin()+values.size()/2;
        std::nth_element(values.begin(),mid,values.end());
        return *mid;
    };
    const float usual=typical(sharp);
    const auto shape=smoothed(g);
    std::vector<uint32_t> local(g.points.size(),UINT32_MAX);
    std::vector<std::vector<uint32_t>> sources;
    for (auto& r:parts) {
        // Keep the original order inside a part.
        std::sort(order.begin()+r.begin,order.begin()+r.end);
        std::vector<uint32_t> source,indices;
        std::vector<cv::Vec3f> positions;
        for (size_t i=r.begin;i<r.end;++i) for (auto v:g.faces[order[i]]) {
            if (local[v]==UINT32_MAX) {
                local[v]=uint32_t(source.size());
                source.push_back(v);
                positions.push_back(shape[v]);
            }
            indices.push_back(local[v]);
        }
        std::vector<float> near;
        for (auto v:source) { local[v]=UINT32_MAX; near.push_back(sharp[v]); }
        if (usual>0) {
            const float scale=std::clamp(typical(std::move(near))/usual,.2f,20.f);
            for (auto& p:positions) p*=scale;
        }
        xatlas::MeshDecl d;
        d.vertexCount=uint32_t(positions.size());
        d.vertexPositionData=positions.front().val;
        d.vertexPositionStride=sizeof(cv::Vec3f);
        d.indexCount=uint32_t(indices.size());
        d.indexData=indices.data();
        d.indexFormat=xatlas::IndexFormat::UInt32;
        d.epsilon=0;
        if (xatlas::AddMesh(atlas.get(),d,uint32_t(parts.size()))!=xatlas::AddMeshError::Success)
            throw std::runtime_error("Cannot create UV charts");
        sources.push_back(std::move(source));
    }
    xatlas::PackOptions pack;
    pack.resolution=size;
    pack.padding=4;
    xatlas::Generate(atlas.get(),{},pack);
    if (atlas->atlasCount!=1 || !atlas->width || !atlas->height || atlas->meshCount!=parts.size())
        throw std::runtime_error("Expected a single UV atlas");
    Layout out;
    out.charts=atlas->chartCount;
    out.indices.resize(3*g.faces.size());
    for (size_t m=0;m<parts.size();++m) {
        const auto& mesh=atlas->meshes[m];
        const auto& r=parts[m];
        if (mesh.indexCount!=3*(r.end-r.begin)) throw std::runtime_error("Missing UV triangles");
        const auto first=uint32_t(out.uv.size());
        for (uint32_t j=0;j<mesh.indexCount;++j) out.indices[3*order[r.begin+j/3]+j%3]=first+mesh.indexArray[j];
        for (uint32_t j=0;j<mesh.vertexCount;++j) {
            auto& v=mesh.vertexArray[j];
            UV uv(double(v.uv[0])/atlas->width,double(v.uv[1])/atlas->height);
            if (v.xref>=sources[m].size() || !(uv[0]>=0 && uv[0]<=1 && uv[1]>=0 && uv[1]<=1))
                throw std::runtime_error("Invalid UV vertex");
            out.uv.push_back(uv); out.original.push_back(sources[m][v.xref]);
        }
    }
    for (size_t j=0;j<out.indices.size();++j)
        if (out.original.at(out.indices[j])!=g.faces[j/3][j%3])
            throw std::runtime_error("UV remapping changed face order");
    return out;
}
struct Pick { double score{}; size_t view{}; };
using Picks=std::array<Pick,3>;
double linear(double byte) {
    const double s=byte/255;
    return s<=.04045?s/12.92:std::pow((s+.055)/1.055,2.4);
}
const std::array<float,256>& linearTable() {
    static const auto table=[] {
        std::array<float,256> lut;
        for (int j=0;j<256;++j) lut[j]=float(linear(j));
        return lut;
    }();
    return table;
}
// The overall tone of a photo without fine detail, in linear light. Background is left out.
cv::Mat toneOf(const View& view,const ImageData& image,Size size,const std::vector<float>& depth,cv::Mat* small=nullptr,cv::Mat* smallMask=nullptr) {
    cv::Mat rgb,mask;
    const cv::Size target(int(size.width),int(size.height));
    cv::resize(cv::Mat(int(view.size.height),int(view.size.width),CV_8UC3,const_cast<uint8_t*>(image.rgb.data())),rgb,target,0,0,cv::INTER_AREA);
    if (!image.mask.empty()) cv::resize(cv::Mat(int(view.size.height),int(view.size.width),CV_8U,const_cast<uint8_t*>(image.mask.data())),mask,target,0,0,cv::INTER_AREA);
    const auto& lut=linearTable();
    cv::Mat tone(target,CV_32FC3),weight(target,CV_32F);
    for (size_t j=0;j<rgb.total();++j) {
        const auto c=reinterpret_cast<const cv::Vec3b*>(rgb.data)[j];
        const float w=depth[j]>0 && (mask.empty() || mask.data[j]>=128);
        reinterpret_cast<cv::Vec3f*>(tone.data)[j]=cv::Vec3f(lut[c[0]],lut[c[1]],lut[c[2]])*w;
        reinterpret_cast<float*>(weight.data)[j]=w;
    }
    if (small) *small=rgb;
    if (smallMask) *smallMask=mask;
    const double sigma=std::max(size.width,size.height)/130.;
    cv::GaussianBlur(tone,tone,{},sigma);
    cv::GaussianBlur(weight,weight,{},sigma);
    for (size_t j=0;j<tone.total();++j)
        reinterpret_cast<cv::Vec3f*>(tone.data)[j]*=1/std::max(1e-4f,reinterpret_cast<float*>(weight.data)[j]);
    return tone;
}
struct Blend {
    std::vector<Picks> picks;     // photos supplying fine detail
    std::vector<cv::Vec3f> tone;  // common tone averaged over many photos
    std::vector<cv::Vec3f> correction; // common tone minus the tone of the detail photos
    std::vector<uint8_t> known;
    std::vector<float> gain;      // logarithm of relative photo brightness
};
// Fine detail comes from the best photos and the tone from many, so a change of the best
// photo leaves no visible patch. A highlight moves with the camera, paint does not:
// with reduceGlare, avoid photos where a vertex is well above its typical brightness.
Blend select(const Project& project,const Geometry& g,const std::vector<Camera>& cams,const std::vector<size_t>& maps,
             const DepthReader& depths,bool masks,bool reduceGlare,TextureReport& report,Progress progress) {
    constexpr size_t limit=10,enough=4;
    struct Seen { float score{},light{}; cv::Vec3f tone{}; uint32_t view{}; };
    std::vector<std::array<Seen,limit>> seen(g.points.size());
    const auto& lut=linearTable();
    size_t processed=0;
    for (size_t i:maps) {
        const auto& cam=cams[i];
        const auto& k=cam.k;
        const int w=int(k.size.width),h=int(k.size.height);
        const auto& view=project.views[i];
        const auto z=depths(i);
        cv::Mat small,mask;
        const auto tone=toneOf(view,loadImage(view,masks),k.size,z,&small,&mask);
        surface::parallel(g.points.size(),[&](size_t j) {
            const auto& v=g.points[j];
            const V p=cam.r*V(v.position)+cam.t;
            if (p[2]<=0) return;
            const double x=k.fx*p[0]/p[2]+k.cx+.5,y=k.fy*p[1]/p[2]+k.cy+.5;
            if (!(x>=1 && x<w-1 && y>=1 && y<h-1)) return;
            const double error=std::abs(z[size_t(y)*w+size_t(x)]/p[2]-1.);
            if (error>=.007) return;
            if (!mask.empty() && mask.at<uint8_t>(int(y),int(x))<128) return;
            const double facing=-(cam.r*v.normal).dot(p)/cv::norm(p);
            if (facing<=.35) return;
            const float s=float(facing*facing*k.fx/(p[2]*(1+error*error/9e-6)));
            auto& list=seen[j];
            auto worst=std::min_element(list.begin(),list.end(),[](const auto& a,const auto& b){return a.score<b.score;});
            if (worst->score>=s) return;
            float sum=0;
            for (int a=-1;a<=1;++a) for (int b=-1;b<=1;++b) {
                const auto c=small.at<cv::Vec3b>(int(y)+a,int(x)+b);
                sum+=.2126f*lut[c[0]]+.7152f*lut[c[1]]+.0722f*lut[c[2]];
            }
            *worst={s,std::log(sum/9+.004f),tone.at<cv::Vec3f>(int(y),int(x)),uint32_t(i)};
        });
        progress.range(0,.9).count(++processed,maps.size());
    }
    Blend out;
    auto& gain=out.gain;
    gain.resize(cams.size());
    auto typical=[&](const std::array<Seen,limit>& list,size_t& count) {
        std::array<float,limit> values;
        count=0;
        for (const auto& a:list) if (a.score>0) values[count++]=a.light-gain[a.view];
        if (!count) return 0.f;
        const auto mid=values.begin()+(count-1)/2;
        std::nth_element(values.begin(),mid,values.begin()+count);
        return *mid;
    };
    // Exposure differs between photos: estimate it from the vertices they share.
    const size_t stride=std::max<size_t>(1,g.points.size()/200000);
    for (int pass=0;pass<8;++pass) {
        std::vector<std::vector<float>> residual(cams.size());
        for (size_t j=0;j<seen.size();j+=stride) {
            size_t count;
            const float centre=typical(seen[j],count);
            if (count<2) continue;
            for (const auto& a:seen[j]) if (a.score>0) residual[a.view].push_back(a.light-gain[a.view]-centre);
        }
        for (size_t i:maps) if (auto& r=residual[i];r.size()>=100) {
            const auto mid=r.begin()+r.size()/2;
            std::nth_element(r.begin(),mid,r.end());
            gain[i]=std::clamp(gain[i]+*mid,-.7f,.7f);
        }
    }
    // Keep the average exposure of the series.
    std::vector<float> sorted;
    for (size_t i:maps) sorted.push_back(gain[i]);
    std::nth_element(sorted.begin(),sorted.begin()+sorted.size()/2,sorted.end());
    for (size_t i:maps) gain[i]-=sorted[sorted.size()/2];
    out.picks.resize(g.points.size());
    out.tone.resize(g.points.size());
    out.correction.resize(g.points.size());
    out.known.resize(g.points.size());
    for (size_t j=0;j<seen.size();++j) {
        size_t count;
        const float centre=typical(seen[j],count);
        if (!count) continue;
        bool reduced=false;
        auto& list=out.picks[j];
        float weight=0;
        cv::Vec3f tone{};
        for (const auto& a:seen[j]) if (a.score>0) {
            double factor=1;
            if (reduceGlare && count>=enough) {
                const double excess=a.light-gain[a.view]-centre;
                factor=1-.98*std::clamp((excess-.1)/.25,0.,1.);
            }
            reduced|=factor<.5;
            const float share=float(a.score*factor);
            weight+=share;
            tone+=a.tone*(share*std::exp(-gain[a.view]));
            auto worst=std::min_element(list.begin(),list.end(),[](auto x,auto y){return x.score<y.score;});
            if (worst->score<share) *worst={share,a.view};
        }
        out.tone[j]=tone*(1/weight);
        out.known[j]=1;
        report.glare+=reduced;
        report.unchecked+=reduceGlare && count<enough;
    }
    for (size_t j=0;j<seen.size();++j) {
        auto& list=out.picks[j];
        double sum=0;
        for (auto& a:list) { a.score=std::pow(a.score,4); sum+=a.score; }
        if (!(sum>0)) continue;
        out.correction[j]=out.tone[j];
        for (auto& a:list) {
            a.score/=sum;
            for (const auto& b:seen[j]) if (a.score>0 && b.score>0 && b.view==a.view)
                out.correction[j]-=b.tone*float(a.score*std::exp(-out.gain[a.view]));
        }
    }
    progress(1);
    return out;
}
template<class Fn>
void raster(const Layout& l,size_t face,int size,Fn fn) {
    auto at=[&](int i){return l.uv[l.indices[3*face+i]]*size-UV(.5,.5);};
    const auto a=at(0),b=at(1),c=at(2),u=b-a,v=c-a;
    const double det=u[0]*v[1]-u[1]*v[0];
    if (std::abs(det)<1e-12) return;
    auto lo=[&](int k){return std::max(0,int(std::ceil(std::min({a[k],b[k],c[k]}))));};
    auto hi=[&](int k){return std::min(size-1,int(std::floor(std::max({a[k],b[k],c[k]}))));};
    for (int y=lo(1);y<=hi(1);++y) for (int x=lo(0);x<=hi(0);++x) {
        const double s=((x-a[0])*v[1]-(y-a[1])*v[0])/det;
        const double t=((y-a[1])*u[0]-(x-a[0])*u[1])/det;
        if (s>=0 && t>=0 && s+t<=1) fn(y*size+x,V(1-s-t,s,t));
    }
}
// Every texel the triangle may touch, with weights of its nearest point: a triangle
// smaller than a texel often covers no texel centre at all.
template<class Fn>
void cover(const Layout& l,size_t face,int size,Fn fn) {
    std::array<UV,3> p;
    for (int i=0;i<3;++i) p[i]=l.uv[l.indices[3*face+i]]*size-UV(.5,.5);
    const auto u=p[1]-p[0],v=p[2]-p[0];
    const double det=u[0]*v[1]-u[1]*v[0];
    auto lo=[&](int k){return std::max(0,int(std::floor(std::min({p[0][k],p[1][k],p[2][k]})+.5)));};
    auto hi=[&](int k){return std::min(size-1,int(std::floor(std::max({p[0][k],p[1][k],p[2][k]})+.5)));};
    for (int y=lo(1);y<=hi(1);++y) for (int x=lo(0);x<=hi(0);++x) {
        const UV c(x,y);
        if (std::abs(det)>=1e-12) {
            const auto d=c-p[0];
            const double s=(d[0]*v[1]-d[1]*v[0])/det,t=(d[1]*u[0]-d[0]*u[1])/det;
            if (s>=0 && t>=0 && s+t<=1) { fn(y*size+x,V(1-s-t,s,t)); continue; }
        }
        double best=.5001; // half the diagonal of a texel, squared
        V weights{};
        for (int i=0;i<3;++i) {
            const int j=(i+1)%3;
            const auto edge=p[j]-p[i];
            const double length=edge.dot(edge),t=length>0?std::clamp((c-p[i]).dot(edge)/length,0.,1.):0;
            const auto d=c-(p[i]+edge*t);
            if (d.dot(d)>=best) continue;
            best=d.dot(d);
            weights=V{};weights[i]=1-t;weights[j]=t;
        }
        if (weights!=V{}) fn(y*size+x,weights);
    }
}
uint8_t srgb(double x) {
    return cv::saturate_cast<uint8_t>(255*(x<=.0031308?12.92*x:1.055*std::pow(x,1/2.4)-.055));
}
struct Work { uint32_t face; cv::Vec3f weights; };
std::vector<uint8_t> paint(const Project& project,const std::vector<Camera>& cams,
                           const std::vector<size_t>& maps,const DepthReader& depths,bool masks,
                           const Geometry& g,const Layout& layout,int size,bool reduceGlare,TextureReport& report,Progress progress) {
    const auto blend=select(project,g,cams,maps,depths,masks,reduceGlare,report,progress.range(0,.3));
    std::vector<std::vector<Work>> jobs(cams.size());
    std::vector<cv::Vec4f> accum(size*size);
    std::vector<int> owner(size*size,-1);
    for (uint32_t i=0;i<g.faces.size();++i) {
        if (i%4096==0) progress(.3+.1*i/g.faces.size());
        const auto& f=g.faces[i];
        raster(layout,i,size,[&](int k,V){owner[k]=int(i);});
        for (int j=0;j<3;++j) for (const auto& a:blend.picks[f[j]]) if (a.score>0) {
            auto& list=jobs[a.view];
            if (list.empty() || list.back().face!=i) list.push_back({i,{}});
            list.back().weights[j]=float(a.score);
        }
    }
    for (uint32_t i=0;i<g.faces.size();++i) cover(layout,i,size,[&](int k,V){if (owner[k]<0) owner[k]=int(i);});
    const auto& lut=linearTable();
    size_t processed=0;
    for (auto i:maps) {
        progress(.4+.5*processed++/maps.size());
        if (jobs[i].empty()) continue;
        const auto& view=project.views[i];
        auto image=loadImage(view,masks);
        auto z=depths(i);
        const auto& camera=cams[i];
        const auto& k=camera.k;
        const auto native=k.resized(view.size);
        const auto [w,h]=view.size;
        const double gain=std::exp(-blend.gain[i]);
        // Every texel belongs to one face, so faces can be painted independently.
        surface::parallel(jobs[i].size(),[&](size_t number) {
            const auto& job=jobs[i][number];
            const auto& f=g.faces[job.face];
            V q[3];
            for (int j=0;j<3;++j) q[j]=camera.r*V(g.points[f[j]].position)+camera.t;
            cover(layout,job.face,size,[&](int idx,V b) {
                if (owner[idx]!=int(job.face)) return;
                const double weight=b.dot(V(job.weights));
                if (weight<=0) return;
                const V p=q[0]*b[0]+q[1]*b[1]+q[2]*b[2];
                if (p[2]<=0) return;
                const double u=p[0]/p[2],v=p[1]/p[2];
                const double x=native.fx*u+native.cx,y=native.fy*v+native.cy;
                if (!(x>=0 && x<w-1 && y>=0 && y<h-1)) return;
                const double mx=k.fx*u+k.cx+.5,my=k.fy*v+k.cy+.5;
                if (!(mx>=0 && my>=0 && mx<k.size.width && my<k.size.height)) return;
                const double d=z[size_t(my)*k.size.width+size_t(mx)];
                if (!(d>0) || std::abs(d/p[2]-1)>.01) return;
                const size_t a=size_t(y)*w+size_t(x);
                if (masks && std::min({image.mask[a],image.mask[a+1],image.mask[a+w],image.mask[a+w+1]})<128) return;
                auto& sum=accum[idx];
                for (int j=0;j<3;++j) {
                    auto channel=[&](size_t t){return double(lut[image.rgb[3*t+j]]);};
                    auto row=[&](size_t t){return std::lerp(channel(t),channel(t+1),x-int(x));};
                    sum[j]+=float(weight*gain*std::lerp(row(a),row(a+w),y-int(y)));
                }
                sum[3]+=float(weight);
            });
        });
    }
    std::vector<uint8_t> rgb(size*size*3);
    std::vector<int> boundary;
    for (size_t i=0;i<g.faces.size();++i) {
        if (i%4096==0) progress(.9+.1*i/g.faces.size());
        cover(layout,i,size,[&](int k,V b) {
            if (owner[k]!=int(i)) return;
            ++report.texels;
            const auto sum=accum[k];
            if (sum[3]>0) ++report.photographic;
            const auto& f=g.faces[i];
            const bool known=blend.known[f[0]] && blend.known[f[1]] && blend.known[f[2]];
            for (int c=0;c<3;++c) {
                double value=sum[3]>0?sum[c]/sum[3]:0;
                for (int j=0;j<3;++j) {
                    const auto id=f[j];
                    value+=b[j]*(sum[3]>0?blend.correction[id][c]:known?blend.tone[id][c]:lut[g.points[id].rgb[c]]);
                }
                rgb[3*k+c]=srgb(std::max(0.,value));
            }
            if ((k%size && owner[k-1]<0) || (k%size<size-1 && owner[k+1]<0) ||
                (k>=size && owner[k-size]<0) || (k<size*(size-1) && owner[k+size]<0)) boundary.push_back(k);
        });
    }
    if (!report.photographic) throw std::runtime_error("No depth-supported photo texels");
    for (int pass=0;pass<6;++pass) {
        std::vector<int> next;
        for (int k:boundary) for (int j:{k-1,k+1,k-size,k+size}) {
            if (j<0 || j>=size*size || std::abs(j%size-k%size)>1 || owner[j]!=-1) continue;
            owner[j]=owner[k];
            std::copy_n(rgb.data()+3*k,3,rgb.data()+3*j);
            next.push_back(j);
        }
        boundary.swap(next);
    }
    return rgb;
}
void writeGlb(const fs::path& dir,const Geometry& g,const Layout& l) {
    std::vector<float> attributes;
    std::array<float,3> low{INFINITY,INFINITY,INFINITY},high{-INFINITY,-INFINITY,-INFINITY};
    for (size_t i=0;i<l.original.size();++i) {
        const auto& p=g.points[l.original[i]];
        for (int k=0;k<3;++k) {
            float v=k==0?p.position[k]:-p.position[k];
            low[k]=std::min(low[k],v); high[k]=std::max(high[k],v);
            attributes.push_back(v);
        }
        for (int k=0;k<3;++k) attributes.push_back(float(k==0?p.normal[k]:-p.normal[k]));
        for (int k=0;k<2;++k) attributes.push_back(float(l.uv[i][k]));
    }
    const size_t a=attributes.size()*4,b=l.indices.size()*4,c=fs::file_size(dir/"texture.png");
    const size_t length=a+b+c,pad=(4-length%4)%4;
    Json doc=Json::parse(R"({
      "asset":{"version":"2.0","generator":"UowRum","extras":{"metricScaleKnown":false,"metresPerUnit":1}},
      "scene":0,"scenes":[{"nodes":[0]}],"nodes":[{"mesh":0}],
      "meshes":[{"primitives":[{"attributes":{"POSITION":0,"NORMAL":1,"TEXCOORD_0":2},"indices":3,"material":0}]}],
      "materials":[{"pbrMetallicRoughness":{"baseColorTexture":{"index":0},"metallicFactor":0,"roughnessFactor":1}}],
      "textures":[{"source":0,"sampler":0}],"samplers":[{"wrapS":33071,"wrapT":33071}],
      "images":[{"bufferView":2,"mimeType":"image/png"}]
    })");
    doc["buffers"]=Json::array({{{"byteLength",length}}});
    doc["bufferViews"]=Json::array({
        {{"buffer",0},{"byteLength",a},{"byteStride",32},{"target",34962}},
        {{"buffer",0},{"byteOffset",a},{"byteLength",b},{"target",34963}},
        {{"buffer",0},{"byteOffset",a+b},{"byteLength",c}}});
    const auto n=l.uv.size();
    doc["accessors"]=Json::array({
        {{"bufferView",0},{"componentType",5126},{"count",n},{"type","VEC3"},{"min",low},{"max",high}},
        {{"bufferView",0},{"byteOffset",12},{"componentType",5126},{"count",n},{"type","VEC3"}},
        {{"bufferView",0},{"byteOffset",24},{"componentType",5126},{"count",n},{"type","VEC2"}},
        {{"bufferView",1},{"componentType",5125},{"count",l.indices.size()},{"type","SCALAR"}}});
    std::string text=doc.dump();
    while (text.size()%4) text+=' ';
    const size_t total=28+text.size()+length+pad;
    if (total>UINT32_MAX) throw std::runtime_error("GLB too large");
    std::ofstream out(dir/"model.glb",std::ios::binary);
    out.exceptions(std::ios::badbit|std::ios::failbit);
    auto word=[&](uint32_t x){out.write(reinterpret_cast<const char*>(&x),4);};
    word(0x46546c67); word(2); word(uint32_t(total)); word(uint32_t(text.size())); word(0x4e4f534a);
    out.write(text.data(),text.size());
    word(uint32_t(length+pad)); word(0x004e4942);
    out.write(reinterpret_cast<const char*>(attributes.data()),a);
    out.write(reinterpret_cast<const char*>(l.indices.data()),b);
    std::ifstream png(dir/"texture.png",std::ios::binary);
    out<<png.rdbuf();
    for (size_t i=0;i<pad;++i) out.put(0);
    if (size_t(out.tellp())!=total) throw std::runtime_error("Incomplete embedded texture");
    out.close();
}
}

PreviewMesh loadPreview(const fs::path& ply,bool fullCloud) {
    PreviewMesh mesh;
    if (ply.filename()=="mesh.ply") {
        auto g=load(ply.parent_path(),std::nullopt);
        mesh.triangles=std::move(g.faces);
        for (const auto& v:g.points)
            mesh.vertices.push_back({v.position[0],v.position[1],v.position[2],
                uint32_t(v.rgb[0])|(uint32_t(v.rgb[1])<<8)|(uint32_t(v.rgb[2])<<16)});
    } else {
        std::ifstream in(ply,std::ios::binary);
        in.exceptions(std::ios::failbit|std::ios::badbit);
        auto expect=[&](const char* s) {
            std::string word;
            if (!(in>>word) || word!=s) throw std::runtime_error("Expected UowRum point cloud");
        };
        for (auto s:{"ply","format","ascii","1.0","element","vertex"}) expect(s);
        size_t n;
        in>>n;
        if (!n || n>100000000) throw std::runtime_error("Invalid cloud size");
        for (auto s:{"x","y","z","red","green","blue"}) {
            expect("property"); expect(s[1]?"uchar":"double"); expect(s);
        }
        expect("end_header");
        const size_t stride=fullCloud?1:(n+999999)/1000000;
        mesh.vertices.reserve((n+stride-1)/stride);
        std::string line;
        std::getline(in,line);
        for (size_t i=0;i<n;++i) {
            float x,y,z;
            unsigned r,g,b;
            std::getline(in,line);
            const char* pos=line.data();
            const char* end=pos+line.size();
            auto field=[&](auto& number) {
                while (pos!=end && (*pos==' ' || *pos=='\t')) ++pos;
                auto result=std::from_chars(pos,end,number);
                pos=result.ptr;
                if (result.ec!=std::errc{} || (pos!=end && *pos!=' ' && *pos!='\t' && *pos!='\r'))
                    throw std::runtime_error("Invalid PLY field");
            };
            field(x);field(y);field(z);field(r);field(g);field(b);
            if (!std::isfinite(x+y+z) || !(std::max({std::abs(x),std::abs(y),std::abs(z)})<1e12) || std::max({r,g,b})>255)
                throw std::runtime_error("Invalid cloud point");
            if (i%stride==0) mesh.vertices.push_back({x,y,z,r|(g<<8)|(b<<16)});
        }
    }
    V lo(1e12,1e12,1e12),hi=-lo;
    for (auto v:mesh.vertices) {
        V p(v.x,v.y,v.z);
        for (int j=0;j<3;++j) {
            lo[j]=std::min(lo[j],p[j]); hi[j]=std::max(hi[j],p[j]);
        }
    }
    const V centre=(lo+hi)*.5;
    double radius=0;
    for (auto v:mesh.vertices) radius=std::max(radius,cv::norm(V(v.x,v.y,v.z)-centre));
    if (!(radius>0)) throw std::runtime_error("Empty preview");
    mesh.center={centre[0],centre[1],centre[2]};mesh.radius=radius;
    for (auto& v:mesh.vertices) {
        const V p=(V(v.x,v.y,v.z)-centre)/radius;
        v.x=float(p[0]);v.y=float(p[1]);v.z=float(p[2]);
    }
    return mesh;
}

TextureReport bake(const Project& project,const std::vector<Camera>& cams,const std::vector<size_t>& maps,
                   const DepthReader& depths,bool masks,const fs::path& mesh,const fs::path& out,uint32_t size,bool reduceGlare,Progress progress) {
    const auto g=load(mesh,maps.size());
    auto layout=unwrap(g,sharpness(project,g,cams,maps,depths),size,progress.range(.05,.4));
    TextureReport report{g.faces.size()};
    auto rgb=paint(project,cams,maps,depths,masks,g,layout,int(size),reduceGlare,report,progress.range(.4,.93));
    progress(.93);
    if (!fs::create_directories(out)) throw std::runtime_error("Texture directory exists");
    writePng(out/"texture.png",{size,size},rgb,3);
    progress(.97);
    writeGlb(out,g,layout);
    std::ofstream file(out/"texture.json");
    file.exceptions(std::ios::badbit|std::ios::failbit);
    file<<Json{{"schema",1},{"size",size},{"charts",layout.charts},{"vertices",layout.uv.size()},
               {"faces",report.faces},{"texels",report.texels},{"photo_texels",report.photographic},
               {"fallback_texels",report.texels-report.photographic},{"use_masks",masks},
               {"reduce_glare",reduceGlare},{"glare_vertices",report.glare},{"unchecked_vertices",report.unchecked},
               {"metric_scale_known",false},{"metres_per_unit",1},{"axes","X,-Y,-Z"}}.dump(2)<<'\n';
    file.close();
    progress(1);
    return report;
}
}
