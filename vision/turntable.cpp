#include "turntable.hpp"
#include "scene.hpp"
#include <algorithm>
#include <set>

namespace ur {
namespace {
using namespace sfm;
using Cameras=std::vector<Camera>;
using Feature=std::pair<size_t,uint32_t>;
Point3 point(V p) { return {p[0],p[1],p[2]}; }
M rotation(V v) { M r; cv::Rodrigues(v,r); return r; }
double quantile(std::vector<double>& a,double q=.5) {
    auto it=a.begin()+size_t(q*a.size());
    std::nth_element(a.begin(),it,a.end());
    return *it;
}
void removeFeatures(std::vector<Edge>& edges,const std::set<Feature>& skip) {
    for (auto& e:edges) {
        const auto count=e.links.size();
        std::erase_if(e.links,[&](const Correspondence& c){
            return skip.contains({c.a.frame,c.a.feature}) || skip.contains({c.b.frame,c.b.feature});
        });
        if (count) e.homographySupport=e.homographySupport*e.links.size()/count;
    }
    std::erase_if(edges,[](const Edge& e){return e.links.empty();});
}
// Least squares intersection of camera rays. Validation withholds the last
// observation from triangulation as well as the whole track from pose fitting.
std::optional<V> intersect(const Cameras& cams,std::span<const Observation> track) {
    M h=M::zeros();
    V b{};
    for (const auto& o:track) {
        const auto& c=cams[o.frame];
        V ray=c.ray(o.pixel);
        const M a=M::eye()-ray*ray.t();
        h+=a; b+=a*c.center();
    }
    V p;
    if (!cv::solve(h,b,p,cv::DECOMP_CHOLESKY)) return {};
    return p;
}
double validation(const Cameras& cams,const Track& t) {
    const auto& o=t.back();
    auto p=intersect(cams,std::span(t).first(t.size()-1));
    return p?std::min(100.,cams[o.frame].error(*p,o.pixel)):100.;
}

// R_i = D_i R_seed, t_i = D_i t_seed + (I-D_i) pivot in camera coordinates.
// Axis is the unit vector least displaced by all relative rotations.
bool constrain(SparseModel& model,std::span<const Pinhole> k,const std::vector<Track>& held,
               TableReport& report,bool check) {
    Cameras original(k.size());
    std::vector<size_t> active;
    for (size_t i=0;i<k.size();++i) if (model.poses[i]) {
        const auto& p=*model.poses[i];
        auto t=p.translation;
        auto& c=original[i];
        c={k[i],M(p.rotation.data()),V(t.x,t.y,t.z),true};
        if (!model.lenses.empty()) { c.k=model.lenses[i].k; c.strict=.5; }
        else { c.k.fx*=model.focalScale; c.k.fy*=model.focalScale; }
        active.push_back(i);
    }
    auto fail=[&](const char* msg){report.reason=msg;return false;};
    if (active.size()<3) return fail("INSUFFICIENT_FRAMES");
    const auto& a=original[model.seedA];
    M h=M::zeros(),basis;
    for (auto i:active) {
        auto d=M::eye()-original[i].r*a.r.t();
        h+=d.t()*d;
    }
    V eigen;
    if (!cv::eigen(h,eigen,basis) || eigen[1]<.01) return fail("INSUFFICIENT_ROTATION");
    V axis(basis(2,0),basis(2,1),basis(2,2));
    int major=0;
    for (int j=1;j<3;++j) if (std::abs(axis[j])>std::abs(axis[major])) major=j;
    if (axis[major]<0) axis=-axis;
    auto& angles=report.radians;
    angles.resize(k.size());
    h=axis*axis.t();
    V b{};
    for (auto i:active) {
        auto r=original[i].r*a.r.t();
        V skew(r(2,1)-r(1,2),r(0,2)-r(2,0),r(1,0)-r(0,1));
        angles[i]=std::atan2(axis.dot(skew),cv::trace(r)-axis.dot(r*axis));
        const M d=rotation(axis*angles[i]),m=M::eye()-d;
        h+=m.t()*m;
        b+=m.t()*(original[i].t-d*a.t);
    }
    V pivot;
    if (!cv::solve(h,b,pivot,cv::DECOMP_CHOLESKY)) return fail("UNSTABLE_AXIS");
    const double radius=cv::norm(pivot.cross(axis));
    if (radius<1e-6) return fail("NO_ORBIT");
    Cameras cams=original;
    auto update=[&](size_t i) {
        auto d=rotation(axis*angles[i]);
        cams[i].r=d*a.r;
        cams[i].t=pivot+d*(a.t-pivot);
    };
    double re=0,ce=0;
    for (auto i:active) {
        update(i);
        re+=std::pow(cv::norm(cams[i].r-original[i].r),2)/2;
        ce+=std::pow(cv::norm(cams[i].center()-original[i].center())/radius,2);
    }
    report.rotationError=std::sqrt(re/active.size());
    report.centreError=std::sqrt(ce/active.size());
    if (report.rotationError>.015 || report.centreError>.015) return fail("AXIS_MISMATCH");
    // Alternate triangulation and one robust scalar Gauss-Newton step per
    // frame. Keep the seed angle and camera fixed; never assume equal steps.
    std::vector<V> points;
    for (int pass=0;pass<=5;++pass) {
        points.clear();
        std::vector<double> num(k.size()),den(k.size());
        for (const auto& lm:model.points) {
            auto p=intersect(cams,lm.observations);
            if (!p) return fail("UNSTABLE_TRACK");
            points.push_back(*p);
            for (auto& o:lm.observations) {
                const auto& c=cams[o.frame];
                V q=c.r*(*p)+c.t;
                if (!(q[2]>0)) return fail("NEGATIVE_DEPTH");
                V v=axis.cross(q-pivot);
                const double x=q[0]/q[2],y=q[1]/q[2];
                const double dx=c.k.fx*(v[0]-x*v[2])/q[2],dy=c.k.fy*(v[1]-y*v[2])/q[2];
                const double u=o.pixel.x-c.k.cx-c.k.fx*x,w=o.pixel.y-c.k.cy-c.k.fy*y;
                const double weight=1./std::max(1.,std::hypot(u,w));
                num[o.frame]+=weight*(u*dx+w*dy);
                den[o.frame]+=weight*(dx*dx+dy*dy);
            }
        }
        if (pass<5) for (auto i:active) if (i!=model.seedA && den[i]>0) {
            angles[i]+=std::clamp(num[i]/den[i],-.01,.01);
            update(i);
        }
    }
    std::vector<double> freeErrors,fixedErrors,errors;
    for (auto t:held) {
        if (!std::ranges::all_of(t,[&](auto& o){return cams[o.frame].active;})) continue;
        if (!model.lenses.empty()) for (auto& o:t) o.pixel=model.lenses[o.frame].correct(o.pixel);
        freeErrors.push_back(validation(original,t));
        fixedErrors.push_back(validation(cams,t));
    }
    if (!freeErrors.empty()) {
        report.validationCount=freeErrors.size();
        report.freeError=quantile(freeErrors);
        report.fixedError=quantile(fixedErrors);
    }
    if (check && freeErrors.size()<10) return fail("INSUFFICIENT_VALIDATION");
    if (check && report.fixedError>report.freeError+1e-6) return fail("VALIDATION_WORSE");
    std::vector<size_t> support(k.size());
    for (size_t j=0;j<points.size();++j) for (const auto& o:model.points[j].observations) {
        double e=cams[o.frame].error(points[j],o.pixel);
        errors.push_back(e);
        support[o.frame]+=e<cams[o.frame].limit();
    }
    for (auto i:active) if (support[i]<10) return fail("LOST_SUPPORT");
    const double median=quantile(errors),p95=quantile(errors,.95);
    if (p95>std::max(1.,model.p95Error*1.5)) return fail("REPROJECTION_WORSE");
    const double baseline=cv::norm(cams[model.seedB].center()-a.center());
    if (!(baseline>1e-6)) return fail("NO_BASELINE");
    for (auto i:active) {
        auto& pose=*model.poses[i];
        std::copy_n(cams[i].r.val,9,pose.rotation.begin());
        pose.translation=point(cams[i].t/baseline);
    }
    for (size_t j=0;j<points.size();++j) model.points[j].point=point(points[j]/baseline);
    model.medianError=median; model.p95Error=p95;
    report.axis=point(a.r.t()*axis);
    report.pivot=point(a.r.t()*(pivot-a.t)/baseline);
    report.constrained=true; report.reason="COMMON_AXIS";
    return true;
}
}

SparseModel alignTable(std::span<const Pinhole> k,std::vector<Edge> edges,bool focal,
                       std::span<const Silhouette> masks,TableSolver solver,Progress progress,
                       std::span<const size_t> lenses) {
    // Weak pairs are mostly wrong matches and would blur the split between object and backdrop.
    std::erase_if(edges,[](const Edge& e){return e.weak;});
    TableReport report;
    std::set<Feature> stationary,validation;
    std::vector<Track> held;
    size_t moving=0;
    for (const auto& t:buildTracks(edges)) {
        const auto p=t.front().pixel;
        if (std::ranges::all_of(t,[&](auto& o){return std::hypot(o.pixel.x-p.x,o.pixel.y-p.y)<1.;})) {
            for (auto& o:t) stationary.emplace(o.frame,o.feature);
            ++report.stationary;
        } else if (++moving%10==0 && t.size()>=3 && solver==TableSolver::hybrid) {
            for (auto& o:t) validation.emplace(o.frame,o.feature);
            held.push_back(t);
        }
    }
    if (moving<16) throw std::runtime_error("BACKGROUND_LOCK: insufficient object motion");
    removeFeatures(edges,stationary);
    const bool validate=solver==TableSolver::hybrid && held.size()>=10;
    auto model=reconstruct(k,edges,focal,masks,progress.range(0,validate?.45:.9),lenses);
    report.reason="FREE";
    if (validate) {
        removeFeatures(edges,validation);
        try {
            auto trial=reconstruct(k,std::move(edges),focal,masks,progress.range(.45,.9),lenses);
            bool same=true;
            for (size_t i=0;i<k.size();++i) if (model.poses[i] && !trial.poses[i]) same=false;
            if (!same) report.reason="LOST_VALIDATION_FRAMES";
            else if (constrain(trial,k,held,report,true)) {
                report.constrained=false;
                constrain(model,k,{},report,false);
            }
        } catch (const std::runtime_error&) { report.reason="VALIDATION_FAILED"; }
    } else if (solver==TableSolver::hybrid) report.reason="INSUFFICIENT_VALIDATION";
    else if (solver==TableSolver::constrained && !constrain(model,k,{},report,false))
        throw std::runtime_error("Cannot constrain turntable: "+report.reason);
    model.table=std::move(report);
    return model;
}
}
