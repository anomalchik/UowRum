#include "surface.hpp"
#include <meshoptimizer.h>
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
    size_t capacity=6000000;

    uint32_t append(Vertex v) {
        if (vertices.size()>=capacity) throw std::runtime_error("Mesh too large; increase --voxel");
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
    double edge=1; // typical edge length in grid steps
    Shade shade{};
    std::vector<uint64_t> links; // sorted directed edges, one copy of each neighbour
    std::vector<uint8_t> fixed;  // open boundary vertices
    static uint64_t key(uint32_t a,uint32_t b) { return (uint64_t(a)<<32)|b; }
    void connect() {
        links.clear();
        links.reserve(3*faces.size());
        for (auto f:faces) for (int i=0;i<3;++i) links.push_back(key(f[i],f[(i+1)%3]));
        std::sort(links.begin(),links.end());
        fixed.assign(vertices.size(),0);
        for (auto e:links) {
            const auto a=uint32_t(e>>32),b=uint32_t(e);
            if (!std::binary_search(links.begin(),links.end(),key(b,a))) fixed[a]=fixed[b]=1;
        }
    }
    V cross(Face f) const {
        const auto p=vertices[f[0]].p;
        return (vertices[f[1]].p-p).cross(vertices[f[2]].p-p);
    }
    std::vector<V> normals() const {
        std::vector<V> result(vertices.size());
        for (auto f:faces) {
            const V n=cross(f);
            for (auto i:f) result[i]+=n;
        }
        for (auto& n:result) n=cv::normalize(n);
        return result;
    }
    // Apply displacements except those that would fold or strongly rotate a face.
    // With gentle, shrink an unsafe displacement a few times before giving it up.
    void displace(std::vector<V>& delta,bool gentle=false) {
        const double turn=gentle?.67:.933,area=gentle?.3:.5;
        std::vector<uint8_t> tries(gentle?vertices.size():0);
        bool changed;
        do {
            changed=false;
            for (auto f:faces) {
                if (delta[f[0]]==V{} && delta[f[1]]==V{} && delta[f[2]]==V{}) continue;
                const V before=cross(f);
                auto moved=[&](int k){return vertices[f[k]].p+delta[f[k]];};
                const V after=(moved(1)-moved(0)).cross(moved(2)-moved(0));
                // Also limit rotation to ~15 degrees per pass: tiny
                // triangles can turn nearly vertical while gaining area.
                const double dot=before.dot(after),area2=before.dot(before);
                if (dot<area*area2 || dot*dot<turn*area2*after.dot(after)) {
                    for (auto i:f) delta[i]=gentle && ++tries[i]<=5?delta[i]*.6:V{};
                    changed=true;
                }
            }
        } while (changed);
        for (size_t i=0;i<vertices.size();++i) vertices[i].p+=delta[i];
    }
    void subdivide() {
        std::unordered_map<uint64_t,uint32_t> middle;
        middle.reserve(faces.size()*3/2);
        auto split=[&](uint32_t a,uint32_t b) {
            const auto [it,created]=middle.emplace(key(std::min(a,b),std::max(a,b)),0);
            if (created) it->second=append({(vertices[a].p+vertices[b].p)*.5,(vertices[a].color+vertices[b].color)*.5,(vertices[a].scale+vertices[b].scale)*.5f});
            return it->second;
        };
        std::vector<Face> result;
        result.reserve(4*faces.size());
        for (auto f:faces) {
            const auto a=split(f[0],f[1]),b=split(f[1],f[2]),c=split(f[2],f[0]);
            for (Face x:{Face{f[0],a,c},Face{a,f[1],b},Face{c,b,f[2]},Face{a,b,c}}) result.push_back(x);
        }
        faces=std::move(result);
        edge*=.5;
        connect();
    }
    // Slide vertices along the surface towards even triangles; slivers block refinement.
    void relax(int passes,const std::vector<float>& calm) {
        for (int pass=0;pass<passes;++pass) {
            const auto normal=normals();
            std::vector<V> delta(vertices.size());
            for (size_t pos=0;pos<links.size();) {
                const auto i=uint32_t(links[pos]>>32);
                V sum{};
                int n=0;
                do { sum+=vertices[uint32_t(links[pos++])].p; ++n; } while (pos<links.size() && links[pos]>>32==i);
                if (fixed[i]) continue;
                const V d=sum/double(n)-vertices[i].p;
                delta[i]=(d-normal[i]*normal[i].dot(d))*.5*calm[i];
            }
            displace(delta,true);
        }
    }
    // Links of vertex i are at starts()[i]..starts()[i+1].
    std::vector<size_t> starts() const {
        std::vector<size_t> first(vertices.size()+1);
        for (auto e:links) ++first[(e>>32)+1];
        for (size_t i=0;i<vertices.size();++i) first[i+1]+=first[i];
        return first;
    }
    // One where the surface bends slowly, zero around steps and ribs a few triangles wide.
    // Noise cancels out in averaged normals, real relief does not.
    std::vector<float> calmness() const {
        const size_t count=vertices.size();
        const auto first=starts();
        auto near=normals(),next=near;
        auto spread=[&](std::vector<V>& n,int rounds) {
            for (int round=0;round<rounds;++round) {
                parallel(count,[&](size_t i) {
                    V sum=n[i];
                    for (size_t k=first[i];k<first[i+1];++k) sum+=n[uint32_t(links[k])];
                    next[i]=cv::normalize(sum);
                });
                n.swap(next);
            }
        };
        spread(near,3);
        auto far=near;
        spread(far,20);
        std::vector<float> calm(count),low(count);
        for (size_t i=0;i<count;++i) calm[i]=float(std::exp(-(1-near[i].dot(far[i]))/.03));
        for (int round=0;round<4;++round) {
            parallel(count,[&](size_t i) {
                low[i]=calm[i];
                for (size_t k=first[i];k<first[i+1];++k) low[i]=std::min(low[i],calm[uint32_t(links[k])]);
            });
            calm.swap(low);
        }
        return calm;
    }
    // Solve for the whole surface at once: photos hold vertices they are sure about, the others
    // follow their neighbours. Only bending finer than the surroundings is removed, so broad
    // curvature stays; creases of the averaged normals separate neighbours.
    void settle(const std::vector<V>& normal,const std::vector<float>& offset,const std::vector<float>& weight,
                const std::vector<float>& trust,const std::vector<float>& calm) {
        const size_t count=vertices.size();
        const auto first=starts();
        auto wide=normals();
        for (int round=0;round<6;++round) {
            auto next=wide;
            parallel(count,[&](size_t i) {
                V sum=wide[i];
                for (size_t k=first[i];k<first[i+1];++k) {
                    const auto& n=wide[uint32_t(links[k])];
                    sum+=n*std::exp(-4*(1-n.dot(wide[i])));
                }
                next[i]=cv::normalize(sum);
            });
            wide.swap(next);
        }
        std::vector<float> tie(links.size()),bend(count);
        parallel(count,[&](size_t i) {
            double total=1e-6,sum=0;
            for (size_t k=first[i];k<first[i+1];++k) {
                const auto j=uint32_t(links[k]);
                tie[k]=float(std::exp(-12*(1-wide[i].dot(wide[j]))));
                total+=tie[k];sum+=tie[k]*(vertices[j].p-vertices[i].p).dot(normal[i]);
            }
            for (size_t k=first[i];k<first[i+1];++k) tie[k]/=float(total);
            bend[i]=float(sum/total);
        });
        auto average=[&](const std::vector<float>& x,size_t i) {
            float sum=0;
            for (size_t k=first[i];k<first[i+1];++k) sum+=tie[k]*x[uint32_t(links[k])];
            return sum;
        };
        auto broad=bend,next=bend;
        for (int round=0;round<24;++round) {
            parallel(count,[&](size_t i){next[i]=.5f*broad[i]+.5f*average(broad,i);});
            broad.swap(next);
        }
        std::vector<float> field(count);
        for (int round=0;round<120;++round) {
            parallel(count,[&](size_t i) {
                if (fixed[i]) { next[i]=0; return; }
                const float free=1-trust[i],pull=calm[i]*(.01f+4*std::pow(free,8.f)),own=5*(1-calm[i])*free*free;
                const float around=average(field,i);
                const float data=weight[i]+.3f;
                next[i]=(data*offset[i]+pull*(around+bend[i]-broad[i]))/(data+pull+.02f+own);
            });
            field.swap(next);
        }
        std::vector<V> delta(count);
        for (size_t i=0;i<count;++i) if (!fixed[i]) delta[i]=normal[i]*field[i];
        displace(delta,true);
    }
    void sculpt(int level,const Refiner& refine,int smooth) {
        struct Pass { double range; bool fine; };
        // The first pass compares half-size photos: they fix wide errors but would flatten narrow relief.
        const std::vector<Pass> passes{{1.5,false},{1.,true},{.6,true},{.4,true}};
        std::vector<float> offset,trust;
        connect();
        auto calm=calmness();
        relax(5,calm);
        for (size_t pass=0;pass<passes.size();++pass) {
            if (level>1 && pass==2 && vertices.size()+faces.size()*8/5<capacity) {
                subdivide();
                calm=calmness();
                relax(2,calm);
            }
            auto normal=normals();
            const auto first=starts();
            // Wider normals keep the search direction stable on noisy geometry.
            for (int i=0;i<2;++i) {
                auto wide=normal;
                parallel(wide.size(),[&](size_t i) {
                    for (size_t k=first[i];k<first[i+1];++k) wide[i]+=normal[uint32_t(links[k])]*.5;
                    wide[i]=cv::normalize(wide[i]);
                });
                normal=std::move(wide);
            }
            refine(vertices,normal,passes[pass].range,passes[pass].fine,double(pass+1)/passes.size(),offset,trust);
            if (pass==0) for (size_t i=0;i<trust.size();++i) trust[i]*=calm[i];
            // Fit a smooth offset field; a measurement far from its neighbourhood loses its vote.
            std::vector<float> field(vertices.size()),weight=trust;
            const double spread=.25*passes[pass].range;
            const float tie=1.2f;
            for (int round=0;round<4;++round) {
                for (int step=0;step<15;++step) {
                    std::vector<float> next(field.size());
                    parallel(field.size(),[&](size_t i) {
                        if (first[i]==first[i+1]) return;
                        float sum=0;
                        for (size_t k=first[i];k<first[i+1];++k) sum+=field[uint32_t(links[k])];
                        next[i]=(weight[i]*offset[i]+tie*sum/int(first[i+1]-first[i]))/(weight[i]+tie+.002f);
                    });
                    field.swap(next);
                }
                for (size_t i=0;i<field.size();++i) {
                    const double d=(offset[i]-field[i])/(spread*vertices[i].scale);
                    weight[i]=trust[i]*float(std::exp(-.5*d*d));
                }
            }
            settle(normal,field,weight,trust,calm);
            calm=calmness();
            relax(1,calm);
        }
        if (smooth) denoise(smooth);
    }
    // Remove closed patches that are too far from measurements or cross space seen as empty.
    // Areas cleared by the user stay open.
    void trim(const std::vector<Sample>& samples,const std::vector<Sample>& removed,int holes,const Judge& empty) {
        const double reach=holes==0?3:10;
        std::vector<uint8_t> state(vertices.size()); // 1: no measurement nearby, 2: remove
        float largest=1;
        for (const auto& v:vertices) largest=std::max(largest,v.scale);
        const Neighbours close(samples,3,largest),wide(samples,reach,largest),cleared(removed,3,largest);
        auto nearest=[](const Neighbours& index,const Vertex& v) {
            double best=INFINITY;
            index.visit(v.p,v.scale,[&](uint32_t,double q){best=std::min(best,q);return true;});
            return best;
        };
        parallel(vertices.size(),[&](size_t i) {
            const double gap=removed.empty()?INFINITY:nearest(cleared,vertices[i]);
            if (gap<9 && gap<nearest(close,vertices[i])) { state[i]=2; return; }
            bool found=false;
            close.visit(vertices[i].p,vertices[i].scale,[&](uint32_t,double){found=true;return false;});
            if (found) return;
            state[i]=1;
            if (holes==2) return;
            wide.visit(vertices[i].p,vertices[i].scale,[&](uint32_t,double){found=true;return false;});
            if (!found) state[i]=2;
        });
        std::vector<V> doubtful;
        for (size_t i=0;i<state.size();++i) if (state[i]==1) doubtful.push_back(vertices[i].p);
        const auto support=empty(doubtful);
        for (size_t i=0,j=0;i<state.size();++i) if (state[i]==1 && !support[j++]) state[i]=2;
        std::erase_if(faces,[&](const Face& f){return state[f[0]]==2 || state[f[1]]==2 || state[f[2]]==2;});
    }
    // Nothing can be measured inside a black opening, so depth maps stretch the surrounding surface
    // over it. Such a film is black from every side and ends abruptly at a much brighter rim, unlike
    // a shadow, which fades, or dark plastic, which is only partly that black and has a dimmer rim.
    void open(const Shade& shade) {
        const auto tone=shade(vertices,normals());
        std::vector<uint32_t> parent(vertices.size());
        for (uint32_t i=0;i<parent.size();++i) parent[i]=i;
        auto root=[&](uint32_t i) {
            while (parent[i]!=i) { parent[i]=parent[parent[i]]; i=parent[i]; }
            return i;
        };
        auto black=[&](uint32_t i){return tone[i].seen>=2 && tone[i].dark*4>=tone[i].seen*3;};
        for (const auto& f:faces) for (int j=0;j<3;++j) {
            const auto a=f[j],b=f[(j+1)%3];
            if (black(a) && black(b)) parent[root(a)]=root(b);
        }
        struct Patch { size_t size{},core{},around{}; double inside{},outside{}; };
        std::vector<Patch> patches(vertices.size());
        std::vector<uint32_t> owner(vertices.size(),UINT32_MAX);
        for (uint32_t i=0;i<vertices.size();++i) if (black(i)) {
            auto& p=patches[owner[i]=root(i)];
            ++p.size;
            p.core+=tone[i].mean<=8;
            p.inside+=tone[i].mean;
        }
        // The rim itself is blurred: compare with the surface a few edges away.
        for (int ring=0;ring<8;++ring) {
            std::vector<std::pair<uint32_t,uint32_t>> next;
            for (const auto& f:faces) for (int j=0;j<3;++j) for (int k=1;k<3;++k) {
                const auto a=f[j],b=f[(j+k)%3];
                if (owner[a]!=UINT32_MAX && owner[b]==UINT32_MAX) next.emplace_back(b,owner[a]);
            }
            for (auto [i,patch]:next) if (owner[i]==UINT32_MAX) {
                owner[i]=patch;
                if (ring<3 || !tone[i].seen) continue;
                ++patches[patch].around;
                patches[patch].outside+=tone[i].mean;
            }
        }
        std::erase_if(faces,[&](const Face& f) {
            return std::ranges::any_of(f,[&](auto i) {
                if (!black(i)) return false;
                const auto& p=patches[root(i)];
                if (p.size<12 || !p.around) return false;
                const double contrast=p.outside/p.around-p.inside/p.size;
                return contrast>=35 && contrast*p.core>=25.*p.size;
            });
        });
        if (faces.empty()) throw std::runtime_error("No supported mesh components");
        compact();
    }
    void compact() {
        std::vector<uint32_t> index(vertices.size(),UINT32_MAX);
        for (auto& f:faces) for (auto& i:f) index[i]=0;
        uint32_t used=0;
        for (size_t i=0;i<index.size();++i) if (!index[i]) { index[i]=used; vertices[used++]=vertices[i]; }
        vertices.resize(used);
        for (auto& f:faces) for (auto& i:f) i=index[i];
    }
    void simplify(size_t limit) {
        if (!limit || faces.size()<=limit) return;
        std::vector<float> position;
        position.reserve(3*vertices.size());
        for (const auto& v:vertices) for (int j=0;j<3;++j) position.push_back(float(v.p[j]));
        // Distant parts give up triangles first: the allowed error follows the local detail size.
        float largest=1;
        for (const auto& v:vertices) largest=std::max(largest,v.scale);
        if (largest>=2) {
            const int levels=int(std::log2(largest))+1;
            for (float error=.05f;faces.size()>limit && error<3;error*=1.6f) {
                std::vector<std::vector<Face>> parts(levels);
                std::vector<int8_t> owner(vertices.size(),-1);
                std::vector<uint8_t> shared(vertices.size());
                for (const auto& f:faces) {
                    const float scale=std::min({vertices[f[0]].scale,vertices[f[1]].scale,vertices[f[2]].scale});
                    const int level=std::clamp(int(std::log2(scale)),0,levels-1);
                    parts[level].push_back(f);
                    for (auto i:f) {
                        if (owner[i]<0) owner[i]=int8_t(level);
                        else if (owner[i]!=level) shared[i]=1;
                    }
                }
                size_t total=faces.size();
                for (int level=levels;level-- && total>limit;) {
                    auto& part=parts[level];
                    if (part.empty()) continue;
                    const size_t spare=total-limit,target=part.size()>spare?part.size()-spare:0;
                    std::vector<Face> result(part.size());
                    const auto count=meshopt_simplifyWithAttributes(result[0].data(),part[0].data(),3*part.size(),
                        position.data(),vertices.size(),12,nullptr,0,nullptr,0,shared.data(),3*target,error*float(1<<level),
                        meshopt_SimplifyRegularizeLight|meshopt_SimplifySparse|meshopt_SimplifyErrorAbsolute,nullptr);
                    total-=part.size()-count/3;
                    result.resize(count/3);
                    part=std::move(result);
                }
                faces.clear();
                for (const auto& part:parts) faces.insert(faces.end(),part.begin(),part.end());
            }
            if (faces.size()<=limit) { compact(); return; }
        }
        std::vector<Face> result(faces.size());
        const auto count=meshopt_simplify(result[0].data(),faces[0].data(),3*faces.size(),position.data(),vertices.size(),12,
                                          3*limit,1.f,meshopt_SimplifyRegularizeLight);
        result.resize(count/3);
        faces=std::move(result);
        compact();
    }
    void denoise(int passes) {
        std::vector<V> delta(vertices.size());
        for (int pass=0;pass<passes;++pass) {
            const auto normal=normals();
            for (size_t pos=0;pos<links.size();) {
                const auto i=uint32_t(links[pos]>>32);
                const double edge=this->edge*vertices[i].scale;
                double sum=0,weight=0;
                do {
                    const auto j=uint32_t(links[pos++]);
                    const V d=(vertices[j].p-vertices[i].p)/edge;
                    const double h=d.dot(normal[i]);
                    const double w=std::exp(-.5*d.dot(d)-20*h*h-35*(1-normal[i].dot(normal[j])));
                    weight+=w;
                    sum+=w*h;
                } while (pos<links.size() && links[pos]>>32==i);
                delta[i]=fixed[i]?V{}:normal[i]*edge*std::clamp(.75*sum/(weight+.5),-.08,.08);
            }
            displace(delta);
        }
    }
    MeshReport write(double step,const MeshOptions& options,const fs::path& path,const Painter& paint,const Refiner& refine) {
        size_t minimum=options.minFaces;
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
        // Poisson turns stray points into separate bubbles.
        if (options.poisson) minimum=std::max(minimum,*std::max_element(counts.begin(),counts.end())/100);
        const auto components=std::count_if(counts.begin(),counts.end(),[&](auto n){return n>=minimum;});
        if (!components) throw std::runtime_error("No supported mesh components");
        std::erase_if(faces,[&](auto f){return counts[root(f[0])]<minimum;});
        compact();
        connect();
        if (options.denoise) denoise(options.multiscale && options.relief?1:2);
        if (options.refine) sculpt(options.refine,refine,options.smooth);
        if (shade) open(shade);
        simplify(options.maxFaces);
        size_t recolored=0;
        if (options.photoColors) {
            recolored=paint(vertices,normals());
        }
        // Rounding to float must not leave empty faces.
        std::erase_if(faces,[&](const Face& f) {
            std::array<V,3> p;
            for (int a=0;a<3;++a) for (int j=0;j<3;++j) p[a][j]=float(vertices[f[a]].p[j]*step);
            const V n=(p[1]-p[0]).cross(p[2]-p[0]);
            return !(n.dot(n)>0);
        });
        static_assert(std::endian::native==std::endian::little);
        std::ofstream stream(path,std::ios::binary);
        stream.exceptions(std::ios::failbit|std::ios::badbit);
        stream<<"ply\nformat binary_little_endian 1.0\nelement vertex "<<vertices.size()
              <<"\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\n"
              <<"element face "<<faces.size()<<"\nproperty list uchar int vertex_indices\nend_header\n";
        for (const auto& v:vertices) {
            for (int j=0;j<3;++j) {
                const float x=float(v.p[j]*step);
                if (!std::isfinite(x)) throw std::runtime_error("Mesh coordinate overflow");
                stream.write(reinterpret_cast<const char*>(&x),4);
            }
            for (int j=0;j<3;++j) stream.put(char(std::clamp(std::lround(v.color[j]),0L,255L)));
        }
        for (auto f:faces) {
            stream.put(3);
            for (auto i:f) stream.write(reinterpret_cast<const char*>(&i),4);
        }
        stream.close();
        return {vertices.size(),faces.size(),size_t(components),step,recolored};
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
                const fs::path& path,const Painter& paint,const Refiner& refine,const DepthInput& input) {
    Mesh mesh;
    mesh.capacity=std::max(mesh.capacity,2*options.maxFaces);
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
    auto report=mesh.write(step,options,path,paint,refine);
    report.batches=batches; report.reused=reused;
    return report;
}
}

MeshReport extract(std::vector<Sample> samples,double voxel,const MeshOptions& options,const fs::path& path,
                   const Painter& paint,const Refiner& refine,const Judge& empty,const DepthInput& input) {
    const bool adaptive=options.adaptive;
    const double radius=options.multiscale?10.:(options.tsdf?2.:(adaptive?7.5:5.));
    if (options.poisson) {
        {
            std::vector<V> points;
            points.reserve(samples.size());
            for (const auto& s:samples) points.push_back(s.point);
            const auto support=empty(points);
            for (size_t i=0;i<samples.size();++i) samples[i].support=support[i];
        }
        std::erase_if(samples,[](const Sample& s){return !(s.support>0);});
        Mesh mesh;
        mesh.capacity=std::max(mesh.capacity,2*options.maxFaces);
        poisson(samples,mesh.vertices,mesh.faces);
        if (input.scale) parallel(mesh.vertices.size(),[&](size_t i){mesh.vertices[i].scale=input.scale(mesh.vertices[i].p);});
        mesh.trim(samples,input.removed,options.holes,empty);
        samples=std::vector<Sample>();
        double length=0;
        size_t edges=0;
        for (size_t i=0;i<mesh.faces.size();i+=16,++edges)
            length+=cv::norm(mesh.vertices[mesh.faces[i][0]].p-mesh.vertices[mesh.faces[i][1]].p)/mesh.vertices[mesh.faces[i][0]].scale;
        if (edges) mesh.edge=length/edges;
        if (options.holes!=2) mesh.shade=input.shade;
        return mesh.write(voxel,options,path,paint,refine);
    }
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
    if (options.tsdf) return tsdf(blocks,samples,voxel,options,path,paint,refine,input);
    Mesh mesh;
    mesh.capacity=std::max(mesh.capacity,2*options.maxFaces);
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
    return mesh.write(voxel,options,path,paint,refine);
}
}
