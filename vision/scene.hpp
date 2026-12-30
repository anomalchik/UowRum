#pragma once
#include <uowrum/sfm.hpp>
#include <opencv2/calib3d.hpp>
#include <cmath>
#include <limits>

namespace ur::sfm {
using V=cv::Vec3d;
using M=cv::Matx33d;
struct Camera {
    Pinhole k;
    M r=M::eye();
    V t{};
    bool active=false;
    double strict=1; // Tightens the inlier limit once the lens is calibrated.
    V center() const { return -(r.t()*t); }
    V ray(Pixel p) const {
        return cv::normalize(r.t()*V((p.x-k.cx)/k.fx,(p.y-k.cy)/k.fy,1.));
    }
    double limit() const {
        return strict*std::max(2.5,0.0015*std::max(k.size.width,k.size.height));
    }
    double error(V point,Pixel p) const {
        auto q=r*point+t;
        if (!(q[2]>1e-8)) return std::numeric_limits<double>::infinity();
        return std::hypot(k.fx*q[0]/q[2]+k.cx-p.x,k.fy*q[1]/q[2]+k.cy-p.y);
    }
};
struct MapPoint {
    V xyz{};
    Track inliers;
};
struct Scene {
    std::span<const Silhouette> masks;
    std::vector<Camera> cameras;
    std::vector<MapPoint> points;
    size_t anchor{},second{};
    double logFocalScale=0;
};
size_t adjust(Scene& scene,int iterations,bool refineFocal=false);
}
