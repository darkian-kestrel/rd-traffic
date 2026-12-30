#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace rdte {

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
    Vec2() = default;
    Vec2(double x_, double y_) : x(x_), y(y_) {}
    Vec2 operator+(Vec2 o) const { return {x + o.x, y + o.y}; }
    Vec2 operator-(Vec2 o) const { return {x - o.x, y - o.y}; }
    Vec2 operator*(double k) const { return {x * k, y * k}; }
    Vec2 operator/(double k) const { return {x / k, y / k}; }
    Vec2& operator+=(Vec2 o) { x += o.x; y += o.y; return *this; }
    Vec2& operator-=(Vec2 o) { x -= o.x; y -= o.y; return *this; }
    [[nodiscard]] double dot(Vec2 o) const { return x * o.x + y * o.y; }
    [[nodiscard]] double cross(Vec2 o) const { return x * o.y - y * o.x; }
    [[nodiscard]] double length() const { return std::sqrt(x * x + y * y); }
    [[nodiscard]] double lengthSquared() const { return x * x + y * y; }
    [[nodiscard]] Vec2 normalized() const {
        double l = length();
        return l > 0 ? (*this) / l : Vec2{0, 0};
    }
    // Left-hand normal (rotate +90 degrees CCW): facing along this vector, offset > 0 is to the left.
    [[nodiscard]] Vec2 leftNormal() const { return {-y, x}; }
    [[nodiscard]] Vec2 rightNormal() const { return {y, -x}; }
    [[nodiscard]] double heading() const { return std::atan2(y, x); }
};
inline Vec2 operator*(double k, Vec2 v) { return v * k; }

// Arc-length parameterised polyline. Used for lane centrelines.
class Polyline {
public:
    Polyline() = default;
    explicit Polyline(std::vector<Vec2> points) { setPoints(std::move(points)); }
    void setPoints(std::vector<Vec2> pts) {
        points_ = std::move(pts);
        cumulative_.clear();
        cumulative_.push_back(0.0);
        for (std::size_t i = 1; i < points_.size(); ++i) {
            cumulative_.push_back(cumulative_.back() + (points_[i] - points_[i - 1]).length());
        }
        length_ = cumulative_.empty() ? 0.0 : cumulative_.back();
    }
    [[nodiscard]] const std::vector<Vec2>& points() const { return points_; }
    [[nodiscard]] double length() const { return length_; }
    [[nodiscard]] bool empty() const { return points_.empty(); }
    // Point at arc length s (clamped). Also returns tangent heading if requested.
    [[nodiscard]] Vec2 pointAt(double s, double* headingOut = nullptr) const {
        if (points_.empty()) return {};
        if (points_.size() == 1) {
            if (headingOut) *headingOut = 0.0;
            return points_[0];
        }
        double clamped = std::clamp(s, 0.0, length_);
        // linear scan is fine: centreline segment counts are small; binary search also easy:
        std::size_t lo = 0, hi = cumulative_.size() - 1;
        while (lo + 1 < hi) {
            std::size_t mid = (lo + hi) / 2;
            if (cumulative_[mid] <= clamped) lo = mid; else hi = mid;
        }
        // hi == lo+1 unless clamped == length handled by segment search above until lo is last <= clamped
        while (lo + 1 < cumulative_.size() && cumulative_[lo + 1] <= clamped) ++lo;
        if (lo >= points_.size() - 1) {
            if (headingOut) {
                Vec2 d = points_.back() - points_[points_.size() - 2];
                *headingOut = d.lengthSquared() > 0 ? d.heading() : 0.0;
            }
            return points_.back();
        }
        double segLen = cumulative_[lo + 1] - cumulative_[lo];
        double f = segLen > 0 ? (clamped - cumulative_[lo]) / segLen : 0.0;
        Vec2 d = points_[lo + 1] - points_[lo];
        if (headingOut) *headingOut = d.lengthSquared() > 0 ? d.heading() : 0.0;
        return points_[lo] + d * f;
    }
    // Arc length of the closest point on the polyline to p (projection). Used
    // to map a longitudinal position between neighbouring lanes by true
    // geometry instead of relative arc-length scaling.
    [[nodiscard]] double projectS(Vec2 p) const {
        if (points_.empty()) return 0.0;
        if (points_.size() == 1) return 0.0;
        double bestDist2 = std::numeric_limits<double>::max();
        double bestS = 0.0;
        for (std::size_t i = 0; i + 1 < cumulative_.size(); ++i) {
            Vec2 a = points_[i];
            Vec2 d = points_[i + 1] - a;
            double segLen2 = d.lengthSquared();
            double f = segLen2 > 0 ? std::clamp((p - a).dot(d) / segLen2, 0.0, 1.0) : 0.0;
            Vec2 c = a + d * f;
            double dist2 = (p - c).lengthSquared();
            if (dist2 < bestDist2) {
                bestDist2 = dist2;
                bestS = cumulative_[i] + f * (cumulative_[i + 1] - cumulative_[i]);
            }
        }
        return bestS;
    }
    [[nodiscard]] double headingAt(double s) const {
        double h = 0.0;
        (void)pointAt(s, &h);
        return h;
    }
private:
    std::vector<Vec2> points_;
    std::vector<double> cumulative_;
    double length_ = 0.0;
};

// Offset a point to the left of a travel direction (unit).
inline Vec2 offsetPoint(Vec2 p, Vec2 unitTravelDir, double leftOffset) {
    return p + unitTravelDir.leftNormal() * leftOffset;
}

// Intersection of segments p1-p2 and p3-p4. Returns fraction along first segment in [0,1]
// (and along second via out param) if they properly cross / touch, else nullopt via bool.
inline bool segmentIntersection(Vec2 p1, Vec2 p2, Vec2 p3, Vec2 p4, double& tOut, double& uOut) {
    Vec2 d1 = p2 - p1, d2 = p4 - p3;
    double denom = d1.cross(d2);
    if (std::fabs(denom) < 1e-12) return false;
    Vec2 diff = p3 - p1;
    tOut = diff.cross(d2) / denom;
    uOut = diff.cross(d1) / denom;
    // note sign conventions: solve p1 + t d1 = p3 + u d2  => t = cross(p3-p1, d2)/cross(d1,d2)? verified in tests
    return tOut >= -1e-9 && tOut <= 1.0 + 1e-9 && uOut >= -1e-9 && uOut <= 1.0 + 1e-9;
}

// ---- Curve sampling for imported / authored geometry (audit A6) ----
// Converters (OpenDRIVE/OTS-XML/city data) express curves in their native
// parameterisations; RDTE lanes store polylines, so curves are sampled to
// centreline points at import/authoring time. These helpers provide the
// quadratic/cubic Bezier and clothoid (Euler spiral) samplers OTS uses
// (BezierCubic2d / Clothoid2d), with explicit segment counts so fidelity is
// a deliberate, testable choice rather than a hidden tolerance.

// Quadratic Bezier B(t) = (1-t)^2 P0 + 2(1-t)t P1 + t^2 P2, t in [0,1].
inline Vec2 quadraticBezierPoint(Vec2 p0, Vec2 p1, Vec2 p2, double t) {
    double u = 1.0 - t;
    return p0 * (u * u) + p1 * (2.0 * u * t) + p2 * (t * t);
}
inline std::vector<Vec2> sampleQuadraticBezier(Vec2 p0, Vec2 p1, Vec2 p2, int segments) {
    std::vector<Vec2> pts;
    if (segments < 1) segments = 1;
    pts.reserve(static_cast<std::size_t>(segments) + 1);
    for (int i = 0; i <= segments; ++i) pts.push_back(quadraticBezierPoint(p0, p1, p2, static_cast<double>(i) / segments));
    return pts;
}
// Cubic Bezier (OTS BezierCubic2d parameterisation).
inline Vec2 cubicBezierPoint(Vec2 p0, Vec2 p1, Vec2 p2, Vec2 p3, double t) {
    double u = 1.0 - t;
    return p0 * (u * u * u) + p1 * (3.0 * u * u * t) + p2 * (3.0 * u * t * t) + p3 * (t * t * t);
}
inline std::vector<Vec2> sampleCubicBezier(Vec2 p0, Vec2 p1, Vec2 p2, Vec2 p3, int segments) {
    std::vector<Vec2> pts;
    if (segments < 1) segments = 1;
    pts.reserve(static_cast<std::size_t>(segments) + 1);
    for (int i = 0; i <= segments; ++i) pts.push_back(cubicBezierPoint(p0, p1, p2, p3, static_cast<double>(i) / segments));
    return pts;
}
// Clothoid (Euler spiral) sampling: curvature grows linearly,
// kappa(s) = kappa0 + rate*s, heading theta(s) = theta0 + kappa0*s + rate*s^2/2.
// Integrated with fine midpoint steps (step <= 0.25 m internally) so the
// sampled polyline tracks the true spiral well inside lane-width tolerances.
inline std::vector<Vec2> sampleClothoid(Vec2 start, double heading0, double kappa0, double curvatureRate,
                                        double length, double sampleStep = 2.0) {
    std::vector<Vec2> pts;
    pts.push_back(start);
    if (!(length > 0)) return pts;
    if (!(sampleStep > 0)) sampleStep = 2.0;
    double ds = std::min(0.25, sampleStep);
    Vec2 p = start;
    double sOut = sampleStep;
    for (double s = ds; s <= length + 1e-9; s += ds) {
        double smid = s - 0.5 * ds;
        double theta = heading0 + kappa0 * smid + 0.5 * curvatureRate * smid * smid;
        p += Vec2{std::cos(theta), std::sin(theta)} * ds;
        if (s >= sOut - 1e-9 || s + ds > length) {
            pts.push_back(p);
            sOut += sampleStep;
        }
    }
    if ((pts.back() - p).lengthSquared() > 0) pts.push_back(p);
    return pts;
}

} // namespace rdte
