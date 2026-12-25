#include "surface.hpp"
#include <algorithm>
#include <bit>
#include <fstream>
#include <map>
#include <unordered_map>

namespace ur::surface {
namespace {
using sfm::V;
using sfm::M;
using Key=std::array<int,3>;
using Face=std::array<uint32_t,3>;
constexpr int side=12, width=side+1;
constexpr double radius=5.;
struct Node {
    double weight{},nearest=6.25,value{};
    V sum{},direction{},color{};
    double xx{},xy{},xz{},yy{},yz{},zz{};
    bool valid=false;

    void add(const Sample& s,V d,double dist) {
        // Moments relative to this grid node avoid subtracting large
        // world coordinates in the covariance calculation.
        const double w=std::min(s.count,8u)*std::exp(-dist/18.);
        weight+=w; sum+=w*d; direction+=w*s.direction;
        xx+=w*d[0]*d[0]; xy+=w*d[0]*d[1]; xz+=w*d[0]*d[2];
        yy+=w*d[1]*d[1]; yz+=w*d[1]*d[2]; zz+=w*d[2]*d[2];
        if (dist<nearest) { nearest=dist; color=s.color; }
    }
    void fit() {
        if (nearest>=6.25 || weight<=0) return;
        const V center=sum/weight;
        const M covariance=M(xx,xy,xz,xy,yy,yz,xz,yz,zz)*(1./weight)-center*center.t();
        V spectrum;
        M vectors;
        if (!cv::eigen(covariance,spectrum,vectors) || spectrum[1]<=.8 || spectrum[2]>=.6*spectrum[1]) return;
        const V normal(vectors(2,0),vectors(2,1),vectors(2,2));
        const double facing=normal.dot(direction)/weight;
        if (std::abs(facing)<=.12) return;
        value=normal.dot(center)*(facing>0?-1.:1.);
        // Consistent tie breaking for a surface exactly on a lattice plane.
        if (std::abs(value)<1e-5) value=1e-5;
        valid=true;
    }
};

struct Vertex { V p,color; };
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
    MeshReport write(double step,size_t minimum,const fs::path& path) {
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
        return {used,faces.size(),size_t(components),step};
    }
};
int offset(int x,int y,int z) { return (x*width+y)*width+z; }
}

MeshReport extract(const std::vector<Sample>& samples,double voxel,size_t minFaces,const fs::path& path) {
    // Accumulate the same samples in the same order on shared boundaries.
    std::map<Key,std::vector<uint32_t>> blocks;
    for (uint32_t i=0;i<samples.size();++i) {
        const V p=samples[i].point;
        auto low=[&](int j){return int(std::ceil((p[j]-radius)/side))-1;};
        auto high=[&](int j){return int(std::floor((p[j]+radius)/side));};
        for (int x=low(0);x<=high(0);++x) for (int y=low(1);y<=high(1);++y)
            for (int z=low(2);z<=high(2);++z) blocks[{x,y,z}].push_back(i);
        if (blocks.size()>500000) throw std::runtime_error("Too many mesh blocks; increase --voxel");
    }
    Mesh mesh;
    std::vector<Node> grid(width*width*width);
    for (const auto& [block,ids]:blocks) {
        if (ids.size()<4) continue;
        std::fill(grid.begin(),grid.end(),Node{});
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
                    if (dist<radius*radius) grid[offset(x,y,z)].add(s,d,dist);
                }
        }
        for (auto& node:grid) node.fit();
        for (int x=0;x<side;++x) for (int y=0;y<side;++y) for (int z=0;z<side;++z) {
            const Node* first=&grid[offset(x,y,z)];
            if (!first->valid) continue;
            std::array<const Node*,8> nodes;
            int mask=0;
            for (int j=0;j<8;++j) {
                nodes[j]=first+offset(j&1,(j>>1)&1,j>>2);
                if (!nodes[j]->valid) { mask=0; break; }
                if (nodes[j]->value>0) mask|=1<<j;
            }
            if (mask && mask!=255) mesh.cube({ox+x,oy+y,oz+z},nodes);
        }
    }
    return mesh.write(voxel,minFaces,path);
}
}
