#include "surface.hpp"
#include <algorithm>
#include <bit>
#include <fstream>
#include <map>
#include <unordered_map>
#include <chrono>

namespace ur::surface {
namespace {
using sfm::V;
using sfm::M;
using Key=std::array<int,3>;
using Face=std::array<uint32_t,3>;
constexpr int side=12, width=side+1;
struct Node {
    double weight{},nearest=16.,value{};
    V sum{},direction{},color{};
    double xx{},xy{},xz{},yy{},yz{},zz{};
    bool valid=false;

    void add(const Sample& s,V d,double dist,double variance=18.) {
        // Moments relative to this grid node avoid subtracting large
        // world coordinates in the covariance calculation.
        const double w=std::min(s.count,8u)*std::exp(-dist/variance);
        weight+=w; sum+=w*d; direction+=w*s.direction;
        xx+=w*d[0]*d[0]; xy+=w*d[0]*d[1]; xz+=w*d[0]*d[2];
        yy+=w*d[1]*d[1]; yz+=w*d[1]*d[2]; zz+=w*d[2]*d[2];
        if (dist<nearest) { nearest=dist; color=s.color; }
    }
    void fit(double reach=2.5,double spread=.8,double ratio=.6) {
        if (nearest>=reach*reach || weight<=0) return;
        const V center=sum/weight;
        const M covariance=M(xx,xy,xz,xy,yy,yz,xz,yz,zz)*(1./weight)-center*center.t();
        V spectrum;
        M vectors;
        if (!cv::eigen(covariance,spectrum,vectors) || spectrum[1]<=spread || spectrum[2]>=ratio*spectrum[1]) return;
        const V normal(vectors(2,0),vectors(2,1),vectors(2,2));
        const double facing=normal.dot(direction)/weight;
        if (std::abs(facing)<=.12) return;
        value=normal.dot(center)*(facing>0?-1.:1.);
        // A large neighbourhood on one side of an edge must not extend
        // an otherwise well fitted plane far beyond its observations.
        if (reach>2.5 && center.dot(center)-value*value>6.25) return;
        // Consistent tie breaking for a surface exactly on a lattice plane.
        if (std::abs(value)<1e-5) value=1e-5;
        valid=true;
    }
    void adapt(Node& detail,Node& broad,Node* local,bool multiscale) {
        fit();
        if (!valid) {
            broad.fit(3.75,1.8,.45);
            if (broad.valid) *this=broad;
            return;
        }
        // Prefer detail only with strong local support and compatible
        // offsets. Blend continuously to avoid a hard density threshold.
        if (detail.weight<=8 || detail.nearest>=3.24) return;
        detail.fit(1.8,.35,.45);
        if (!detail.valid) return;
        double alpha=std::clamp((detail.weight-8.)/24.,0.,1.)*
                     std::clamp((3.24-detail.nearest)/2.,0.,1.)*
                     std::clamp(2.-std::abs(detail.value-value),0.,1.);
        value+=alpha*(detail.value-value);
        // A tighter fit may move an already supported crossing, but must
        // never supply a missing node or replace the sparse fallback.
        if (!local || local->weight<=6 || alpha<=0.) return;
        local->fit(1.35,.16,.35);
        if (!local->valid) return;
        const double shift=local->value-value;
        // The multiscale relief profile retains small residuals as well.
        const double trust=alpha*(multiscale?1.:std::clamp((std::abs(shift)-.035)/.055,0.,1.))*
                           std::clamp((local->weight-6.)/12.,0.,1.)*
                           std::clamp(2.-std::abs(shift)*4.,0.,1.);
        value+=trust*shift;
    }
};

struct EdgeHash {
    size_t operator()(const Key& p) const {
        return size_t(p[0])*73856093u ^ size_t(p[1])*19349663u ^ size_t(p[2])*83492791u;
    }
};
struct Mesh {
    std::unordered_map<Key,uint32_t,EdgeHash> edges;
    std::vector<Vertex> vertices;
    std::vector<Face> faces;

    uint32_t append(Vertex v) {
        if (vertices.size()>=6000000) throw std::runtime_error("Mesh too large; increase --voxel");
        vertices.push_back(v);
        return uint32_t(vertices.size()-1);
    }
    // Trace the contour on the six outward-wound faces of a cube. On a
    // saddle, pair edges around the negative corners on both adjacent cubes.
    void cube(Key origin,const std::array<const Node*,8>& nodes) {
        static constexpr int sides[6][4]={{0,2,3,1},{4,5,7,6},{0,4,6,2},{1,3,7,5},{0,1,5,4},{2,6,7,3}};
        std::array<int,24> next;
        next.fill(-1);
        auto edge=[](int a,int b){return 3*std::min(a,b)+int(std::countr_zero(unsigned(a^b)));};
        for (const auto& sideCorners:sides) for (int i=0;i<4;++i) {
            int a=sideCorners[i],b=sideCorners[(i+1)%4];
            if (nodes[a]->value<0 || nodes[b]->value>0) continue;
            for (int j=1;j<=3;++j) {
                int c=sideCorners[(i+j)%4],d=sideCorners[(i+j+1)%4];
                if (nodes[d]->value>0) { next[edge(a,b)]=edge(c,d); break; }
            }
        }
        for (int start=0;start<24;++start) if (next[start]>=0) {
            std::array<uint32_t,12> loop{};
            int n=0,e=start;
            do {
                if (e<0 || n==12) throw std::runtime_error("Invalid cube contour");
                int axis=e%3,a=e/3,b=a+(1<<axis);
                Key key=origin;
                for (int j=0;j<3;++j) key[j]+=(a>>j)&1;
                // Encode axis in the low bits of the first coordinate.
                V p(key[0],key[1],key[2]);
                key[0]=4*key[0]+axis;
                auto [it,created]=edges.emplace(key,0);
                if (created) {
                    const double t=std::clamp(nodes[a]->value/(nodes[a]->value-nodes[b]->value),.001,.999);
                    p[axis]+=t;
                    it->second=append({p,(1-t)*nodes[a]->color+t*nodes[b]->color});
                }
                loop[n++]=it->second;
                int previous=e;
                e=next[e]; next[previous]=-1;
            } while (e!=start);
            if (n<=4) {
                faces.push_back({loop[0],loop[1],loop[2]});
                if (n==4) faces.push_back({loop[0],loop[2],loop[3]});
            } else {
                V p{},color{};
                for (int i=0;i<n;++i) { p+=vertices[loop[i]].p; color+=vertices[loop[i]].color; }
                const auto center=append({p/double(n),color/double(n)});
                for (int i=0;i<n;++i) faces.push_back({center,loop[i],loop[(i+1)%n]});
            }
        }
    }
    void denoise(int passes) {
        // Sorted directed edges give one copy of each neighbour. A missing
        // reverse edge marks an open boundary; keep both endpoints fixed.
        std::vector<uint64_t> links;
        links.reserve(3*faces.size());
        auto key=[](uint32_t a,uint32_t b){return (uint64_t(a)<<32)|b;};
        for (auto f:faces) for (int i=0;i<3;++i) links.push_back(key(f[i],f[(i+1)%3]));
        std::sort(links.begin(),links.end());
        std::vector<uint8_t> fixed(vertices.size());
        for (auto edge:links) {
            const auto a=uint32_t(edge>>32),b=uint32_t(edge);
            if (!std::binary_search(links.begin(),links.end(),key(b,a))) fixed[a]=fixed[b]=1;
        }
        std::vector<V> normal(vertices.size()),delta(vertices.size());
        auto cross=[&](Face f) {
            const auto p=vertices[f[0]].p;
            return (vertices[f[1]].p-p).cross(vertices[f[2]].p-p);
        };
        for (int pass=0;pass<passes;++pass) {
            std::fill(normal.begin(),normal.end(),V{});
            for (auto f:faces) {
                const V n=cross(f);
                for (auto i:f) normal[i]+=n;
            }
            for (auto& n:normal) n=cv::normalize(n);
            for (size_t pos=0;pos<links.size();) {
                const auto i=uint32_t(links[pos]>>32);
                double sum=0,weight=0;
                do {
                    const auto j=uint32_t(links[pos++]);
                    const V d=vertices[j].p-vertices[i].p;
                    const double h=d.dot(normal[i]);
                    const double w=std::exp(-.5*d.dot(d)-20*h*h-35*(1-normal[i].dot(normal[j])));
                    weight+=w;
                    sum+=w*h;
                } while (pos<links.size() && links[pos]>>32==i);
                delta[i]=fixed[i]?V{}:normal[i]*std::clamp(.75*sum/(weight+.5),-.08,.08);
            }
            // Veto unsafe moves. Recheck neighbours affected by each veto.
            bool changed;
            do {
                changed=false;
                for (auto f:faces) {
                    const V before=cross(f);
                    auto moved=[&](int k){return vertices[f[k]].p+delta[f[k]];};
                    const V after=(moved(1)-moved(0)).cross(moved(2)-moved(0));
                    // Also limit rotation to ~15 degrees per pass: tiny
                    // triangles can turn nearly vertical while gaining area.
                    const double dot=before.dot(after),area2=before.dot(before);
                    if (dot<.5*area2 || dot*dot<.933*area2*after.dot(after)) {
                        for (auto i:f) delta[i]=V{};
                        changed=true;
                    }
                }
            } while (changed);
            for (size_t i=0;i<vertices.size();++i) vertices[i].p+=delta[i];
        }
    }
    MeshReport write(double step,const MeshOptions& options,const fs::path& path,const Painter& paint) {
        const auto minimum=options.minFaces;
        edges.clear();
        std::vector<uint32_t> parent(vertices.size());
        for (uint32_t i=0;i<parent.size();++i) parent[i]=i;
        auto root=[&](uint32_t i) {
            while (parent[i]!=i) { parent[i]=parent[parent[i]]; i=parent[i]; }
            return i;
        };
        for (auto f:faces) for (auto v:f) parent[root(v)]=root(f[0]);
        std::vector<size_t> counts(vertices.size());
        for (auto f:faces) ++counts[root(f[0])];
        const auto components=std::count_if(counts.begin(),counts.end(),[&](auto n){return n>=minimum;});
        if (!components) throw std::runtime_error("No supported mesh components");
        std::erase_if(faces,[&](auto f){return counts[root(f[0])]<minimum;});
        if (options.denoise) denoise(options.multiscale && options.relief?1:2);
        size_t recolored=0;
        if (options.photoColors) {
            std::vector<V> normals(vertices.size());
            for (auto f:faces) {
                const V p=vertices[f[0]].p;
                const V n=(vertices[f[1]].p-p).cross(vertices[f[2]].p-p);
                for (auto i:f) normals[i]+=n;
            }
            for (auto& n:normals) n=cv::normalize(n);
            recolored=paint(vertices,normals);
        }
        uint32_t used=0;
        std::vector<uint32_t> index(vertices.size(),UINT32_MAX);
        for (uint32_t i=0;i<vertices.size();++i) if (counts[root(i)]>=minimum) index[i]=used++;
        static_assert(std::endian::native==std::endian::little);
        std::ofstream stream(path,std::ios::binary);
        stream.exceptions(std::ios::failbit|std::ios::badbit);
        stream<<"ply\nformat binary_little_endian 1.0\nelement vertex "<<used
              <<"\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\n"
              <<"element face "<<faces.size()<<"\nproperty list uchar int vertex_indices\nend_header\n";
        for (size_t i=0;i<vertices.size();++i) if (index[i]!=UINT32_MAX) {
            auto& v=vertices[i];
            for (int j=0;j<3;++j) {
                const float x=float(v.p[j]*step);
                if (!std::isfinite(x)) throw std::runtime_error("Mesh coordinate overflow");
                stream.write(reinterpret_cast<const char*>(&x),4);
            }
            for (int j=0;j<3;++j) stream.put(char(std::clamp(std::lround(v.color[j]),0L,255L)));
        }
        for (auto f:faces) {
            stream.put(3);
            for (auto i:f) stream.write(reinterpret_cast<const char*>(&index[i]),4);
        }
        stream.close();
        return {used,faces.size(),size_t(components),step,recolored};
    }
};
int offset(int x,int y,int z) { return (x*width+y)*width+z; }
using Blocks=std::map<Key,std::vector<uint32_t>>;
void contour(Mesh& mesh,const Node* grid,Key origin) {
    for (int x=0;x<side;++x) for (int y=0;y<side;++y) for (int z=0;z<side;++z) {
        const Node* first=grid+offset(x,y,z);
        if (!first->valid) continue;
        std::array<const Node*,8> nodes;
        int mask=0;
        for (int j=0;j<8;++j) {
            nodes[j]=first+offset(j&1,(j>>1)&1,j>>2);
            if (!nodes[j]->valid) { mask=0; break; }
            if (nodes[j]->value>0) mask|=1<<j;
        }
        if (mask && mask!=255) mesh.cube({origin[0]+x,origin[1]+y,origin[2]+z},nodes);
    }
}

struct Cell {
    uint32_t sample=UINT32_MAX;
    float distance=4;
    double sum{},weight{};
    unsigned views{};
};
constexpr size_t volume=width*width*width;
constexpr size_t batchSize=512;
using Batch=std::vector<Blocks::const_iterator>;

// Distances use camera Z (positive towards the camera), in grid steps.
// Missing observations do not carve the volume. The nearest oriented
// sample limits support and rejects projections from the opposite side.
std::vector<float> integrate(const Batch& batch,const std::vector<Sample>& samples,double step,
                             const DepthInput& input,std::vector<Cell>& cells) {
    for (auto i:input.maps) {
        auto depths=input.load(i);
        const auto& cam=input.cams[i];
        const auto& k=cam.k;
        const V toward(-cam.r(2,0),-cam.r(2,1),-cam.r(2,2));
        for (size_t j=0;j<batch.size();++j) {
            const auto& key=batch[j]->first;
            const V origin(key[0]*side,key[1]*side,key[2]*side);
            for (int x=0;x<width;++x) for (int y=0;y<width;++y) for (int z=0;z<width;++z) {
                auto& cell=cells[j*volume+offset(x,y,z)];
                if (cell.sample==UINT32_MAX) continue;
                const double dot=toward.dot(samples[cell.sample].direction);
                if (dot<=.15) continue;
                const V p=cam.r*((origin+V(x,y,z))*step)+cam.t;
                if (!(p[2]>0)) continue;
                const double u=k.fx*p[0]/p[2]+k.cx+.5,v=k.fy*p[1]/p[2]+k.cy+.5;
                if (!(u>=0 && u<k.size.width && v>=0 && v<k.size.height)) continue;
                const float measured=depths[size_t(v)*k.size.width+size_t(u)];
                if (!(measured>0)) continue;
                const double delta=(measured-p[2])/step;
                if (std::abs(delta)>=3.) continue;
                const double w=dot*dot*(1.-std::abs(delta)/3.);
                cell.sum+=w*delta; cell.weight+=w; ++cell.views;
            }
        }
    }
    std::vector<float> values(cells.size(),4.f);
    for (size_t j=0;j<cells.size();++j) {
        auto& c=cells[j];
        if (c.views>=2 && c.weight>.1) values[j]=float(c.sum/c.weight);
    }
    return values;
}

// One atomic file per batch. A failed run never publishes a partial field.
uint64_t checksum(const std::vector<float>& values,uint64_t key) {
    uint64_t hash=(14695981039346656037ull^key)*1099511628211ull;
    for (float v:values) hash=(hash^std::bit_cast<uint32_t>(v))*1099511628211ull;
    return hash;
}
bool restore(const fs::path& file,std::vector<float>& values,uint64_t key) {
    if (file.empty() || !fs::exists(file)) return false;
    std::ifstream f(file,std::ios::binary);
    uint64_t expected{};
    f.read(reinterpret_cast<char*>(&expected),8);
    f.read(reinterpret_cast<char*>(values.data()),values.size()*sizeof(float));
    if (!f || f.peek()!=EOF || expected!=checksum(values,key))
        throw std::runtime_error("Damaged TSDF cache; choose a fresh cache directory");
    return true;
}
void save(const fs::path& file,const std::vector<float>& values,uint64_t key) {
    auto temp=file;
    temp+=".tmp-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    std::ofstream f(temp,std::ios::binary);
    f.exceptions(std::ios::badbit|std::ios::failbit);
    const auto hash=checksum(values,key);
    f.write(reinterpret_cast<const char*>(&hash),8);
    f.write(reinterpret_cast<const char*>(values.data()),values.size()*sizeof(float));
    f.close();
    fs::rename(temp,file);
}
MeshReport tsdf(const Blocks& blocks,const std::vector<Sample>& samples,double step,const MeshOptions& options,
                const fs::path& path,const Painter& paint,const DepthInput& input) {
    Mesh mesh;
    std::vector<Node> grid(volume);
    fs::path cache;
    if (options.tsdfCache) {
        cache=*options.tsdfCache/("tsdf-v2-"+std::to_string(input.stamp));
        fs::create_directories(cache);
    }
    size_t batches=0,reused=0;
    auto it=blocks.begin();
    while (it!=blocks.end()) {
        Batch batch;
        while (it!=blocks.end() && batch.size()<batchSize) batch.push_back(it++);
        std::vector<Cell> cells(batch.size()*volume);
        for (size_t j=0;j<batch.size();++j) {
            const auto& [key,ids]=*batch[j];
            for (auto id:ids) {
                const V p=samples[id].point-V(key[0]*side,key[1]*side,key[2]*side);
                auto lo=[&](int k){return std::max(0,int(std::ceil(p[k]-2)));};
                auto hi=[&](int k){return std::min(side,int(std::floor(p[k]+2)));};
                for (int x=lo(0);x<=hi(0);++x) for (int y=lo(1);y<=hi(1);++y)
                    for (int z=lo(2);z<=hi(2);++z) {
                        auto& cell=cells[j*volume+offset(x,y,z)];
                        const V d=p-V(x,y,z);
                        const float dist=float(d.dot(d));
                        if (dist<cell.distance) { cell.sample=id; cell.distance=dist; }
                    }
            }
        }
        fs::path file;
        if (!cache.empty()) file=cache/(std::to_string(batches)+".bin");
        std::vector<float> values(cells.size());
        const auto key=input.stamp^uint64_t(batches);
        if (restore(file,values,key)) ++reused;
        else {
            values=integrate(batch,samples,step,input,cells);
            if (!file.empty()) save(file,values,key);
        }
        ++batches;
        for (size_t j=0;j<batch.size();++j) {
            for (size_t k=0;k<volume;++k) {
                auto& node=grid[k];
                node.value=values[j*volume+k];
                const auto id=cells[j*volume+k].sample;
                node.valid=id!=UINT32_MAX && std::abs(node.value)<=3;
                if (node.valid) {
                    if (std::abs(node.value)<1e-5) node.value=1e-5;
                    node.color=samples[id].color;
                }
            }
            auto key=batch[j]->first;
            for (auto& k:key) k*=side;
            contour(mesh,grid.data(),key);
        }
    }
    auto report=mesh.write(step,options,path,paint);
    report.batches=batches; report.reused=reused;
    return report;
}
}

MeshReport extract(const std::vector<Sample>& samples,double voxel,const MeshOptions& options,const fs::path& path,
                   const Painter& paint,const DepthInput& input) {
    const bool adaptive=options.adaptive;
    const double radius=options.multiscale?10.:(options.tsdf?2.:(adaptive?7.5:5.));
    // Accumulate the same samples in the same order on shared boundaries.
    Blocks blocks;
    for (uint32_t i=0;i<samples.size();++i) {
        const V p=samples[i].point;
        auto low=[&](int j){return int(std::ceil((p[j]-radius)/side))-1;};
        auto high=[&](int j){return int(std::floor((p[j]+radius)/side));};
        for (int x=low(0);x<=high(0);++x) for (int y=low(1);y<=high(1);++y)
            for (int z=low(2);z<=high(2);++z) blocks[{x,y,z}].push_back(i);
        if (blocks.size()>500000) throw std::runtime_error("Too many mesh blocks; increase --voxel");
    }
    if (options.tsdf) return tsdf(blocks,samples,voxel,options,path,paint,input);
    Mesh mesh;
    std::vector<Node> grid(width*width*width);
    std::vector<Node> detail(adaptive?grid.size():0),broad(detail.size());
    std::vector<Node> local(options.relief?grid.size():0);
    std::vector<Node> outer(options.multiscale?grid.size():0);
    size_t processed=0;
    const auto extraction=options.progress.range(.42,.75);
    for (const auto& [block,ids]:blocks) {
        extraction.count(processed++,blocks.size());
        if (ids.size()<4) continue;
        std::fill(grid.begin(),grid.end(),Node{});
        std::fill(detail.begin(),detail.end(),Node{});
        std::fill(broad.begin(),broad.end(),Node{});
        std::fill(local.begin(),local.end(),Node{});
        std::fill(outer.begin(),outer.end(),Node{});
        const int ox=block[0]*side,oy=block[1]*side,oz=block[2]*side;
        for (auto i:ids) {
            const auto& s=samples[i];
            const V p=s.point-V(ox,oy,oz);
            auto lo=[&](int j){return std::max(0,int(std::ceil(p[j]-radius)));};
            auto hi=[&](int j){return std::min(side,int(std::floor(p[j]+radius)));};
            for (int x=lo(0);x<=hi(0);++x) for (int y=lo(1);y<=hi(1);++y)
                for (int z=lo(2);z<=hi(2);++z) {
                    const V d=s.point-V(ox+x,oy+y,oz+z);
                    const double dist=d.dot(d);
                    const int cell=offset(x,y,z);
                    if (dist<25.) grid[cell].add(s,d,dist);
                    if (options.multiscale && dist<100.) outer[cell].add(s,d,dist,40.5);
                    if (adaptive && dist<56.25) {
                        broad[cell].add(s,d,dist,40.5);
                        if (dist<12.25) detail[cell].add(s,d,dist,3.125);
                        if (options.relief && dist<6.25) local[cell].add(s,d,dist,options.multiscale?.72:1.28);
                    }
                }
        }
        for (size_t i=0;i<grid.size();++i) {
            if (adaptive) grid[i].adapt(detail[i],broad[i],options.relief?&local[i]:nullptr,options.multiscale);
            else grid[i].fit();
            // A wider fit can stabilize the normal near creases. Require
            // a nearby measurement to limit extension into open slots.
            if (options.multiscale && !grid[i].valid) {
                outer[i].fit(1.8,2.,.6);
                if (outer[i].valid) grid[i]=outer[i];
            }
        }
        contour(mesh,grid.data(),{ox,oy,oz});
    }
    return mesh.write(voxel,options,path,paint);
}
}
