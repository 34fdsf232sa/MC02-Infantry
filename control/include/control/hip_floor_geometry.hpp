#pragma once

#include <array>
#include <cmath>

namespace control::hip_floor {

// Hip-centred (z up, x forward), metres. Positive rotation is URDF +Y.
struct Point {
  double z, x;
  constexpr Point operator+(Point b) const { return {z + b.z, x + b.x}; }
  constexpr Point operator-(Point b) const { return {z - b.z, x - b.x}; }
  constexpr Point operator*(double a) const { return {z * a, x * a}; }
  double norm() const { return std::sqrt(z*z + x*x); }
  Point rotate(double t) const {
    const double c = std::cos(t), s = std::sin(t);
    return {z*c - x*s, z*s + x*c};
  }
};

struct Cad {
  Point a, c, e, k, f, q, w;
  constexpr Cad(Point o, Point A, Point C, Point E, Point K, Point F, Point Q, Point W)
      : a(A-o), c(C-o), e(E-o), k(K-o), f(F-o), q(Q-o), w(W-o) {}
};

inline constexpr Cad kLeft{
    {0.1466992241219943, -0.0027712883819660775},
    {0.10351062824884173, 0.08519884950476854},
    {0.02396228360145257, -0.0014142023131542701},
    {0.10157607720433416, -0.08976497547814292},
    {0.04770456506794399, -0.19362478573571507},
    {0.15648405342127306, -0.12638620088044114},
    {0.10261254128488079, -0.23024601144646442},
    {-0.1225705943669494, 0.00020599219984460422}};
inline constexpr Cad kRight{
    {0.14669922412198272, -0.00277128694692747},
    {0.10351205418732945, 0.08519955113609388},
    {0.02388880401150002, -0.001344645846897111},
    {0.10148013790089731, -0.08971514378180756},
    {0.047494085983886075, -0.19351546265614344},
    {0.15637880387528724, -0.12635032460891418},
    {0.10239275195827806, -0.23015064348321268},
    {-0.12273179958979147, 0.00035858893575462284}};

inline double Angle(Point u, Point v) {
  return std::atan2(u.z*v.x - u.x*v.z, u.z*v.z + u.x*v.x);
}

inline bool Intersect(Point p, double r, Point t, double s, int branch, Point& out) {
  const double d = (t-p).norm();
  if (!(d > 1e-9 && d < r+s && d > std::abs(r-s))) return false;
  const Point u = (t-p)*(1/d);
  const double l = (r*r - s*s + d*d)/(2*d);
  const double height2 = r*r - l*l;
  if (!(height2 > 1e-14)) return false;  // unresolved near tangency
  out = p + u*l + Point{-u.x, u.z}*(branch*std::sqrt(height2));
  return true;
}

struct Angles { double front, rear; };
struct Pose { Point a, c, e, k, f, q, w; };

inline bool Forward(const Cad& cad, Angles hip, Pose& pose) {
  const Point a = cad.a.rotate(hip.front);
  const Point e = cad.e.rotate(hip.rear), k = cad.k.rotate(hip.rear);
  Point c{};
  if (!Intersect(e, (cad.c-cad.e).norm(), a, (cad.c-cad.a).norm(), +1, c)) return false;
  const double g = Angle(cad.c-cad.e, c-e);
  pose = {a, c, e, k, e + (cad.f-cad.e).rotate(g),
          k + (cad.q-cad.k).rotate(g), k + (cad.w-cad.k).rotate(g)};
  return true;
}

inline bool Inverse(const Cad& cad, Point wheel, Angles& hip) {
  Point k{}, a{};
  if (!Intersect({}, cad.k.norm(), wheel, (cad.w-cad.k).norm(), +1, k)) return false;
  const double h = Angle(cad.k, k), g = Angle(cad.w-cad.k, wheel-k);
  const Point c = cad.e.rotate(h) + (cad.c-cad.e).rotate(g);
  if (!Intersect({}, cad.a.norm(), c, (cad.c-cad.a).norm(), -1, a)) return false;
  const Angles candidate{Angle(cad.a, a), h};
  Pose replay{};
  if (!Forward(cad, candidate, replay) || !((replay.w-wheel).norm() <= 1e-5)) return false;
  hip = candidate;
  return true;
}

// Radians in left front, left rear, right front, right rear order.
struct MeasuredCalibration {
  std::array<float, 4> offsets{}, q{};
};

// Static calibration with wheels below their respective hips. Inverse checks
// the CAD assembly branch by forward replay. Startup limits belong to RL.
inline bool SolveMeasuredOffsets(Point left, Point right,
                                 const std::array<float, 4>& raw,
                                 const std::array<float, 4>& signs,
                                 MeasuredCalibration& out) {
  MeasuredCalibration candidate{};
  for (unsigned side = 0; side < 2; ++side) {
    const Point wheel = side == 0 ? left : right;
    Angles hip{};
    if (!std::isfinite(wheel.z) || !std::isfinite(wheel.x) || wheel.z >= 0 ||
        !Inverse(side == 0 ? kLeft : kRight, wheel, hip)) return false;
    candidate.q[2 * side] = static_cast<float>(hip.front);
    candidate.q[2 * side + 1] = static_cast<float>(hip.rear);
  }
  for (unsigned i = 0; i < 4; ++i) {
    if (!std::isfinite(raw[i]) || std::abs(raw[i]) > 12.5f ||
        std::abs(signs[i]) != 1.f) return false;
    const float offset = raw[i] - signs[i] * candidate.q[i];
    if (!(std::abs(offset) <= 12.5f)) return false;
    candidate.offsets[i] = offset;
  }
  out = candidate;
  return true;
}

// Plane expressed relative to hip origin, normal in body (x,y,z).
struct Plane {
  std::array<double, 3> normal{0, 0, 1};
  double height = 0.193;
  bool Valid() const {
    const auto [x,y,z] = normal;
    return std::abs(x*x+y*y+z*z-1) < 1e-6 && z > 0 && std::abs(y) <= 1 &&
           std::isfinite(height) && height > 0;
  }
  Point Wheel(bool left, double measured_x) const {
    const auto [nx,ny,nz] = normal;
    const double rho = 0.075*std::sqrt(1-ny*ny) + 0.0165*std::abs(ny);
    const double y = left ? 0.2001406355 : -0.2006406305;
    return {(rho-height-nx*measured_x-ny*y)/nz, measured_x};
  }
};

// Caller verifies level belly and wheel contact on the same plane, with
// both K-to-wheel links pointing straight down and K behind the hip.
inline bool SolveVerticalShinOffsets(const std::array<float, 4>& raw,
                                     const std::array<float, 4>& signs,
                                     MeasuredCalibration& out) {
  const auto wheel = [](bool is_left, Point& center) {
    const Cad& cad = is_left ? kLeft : kRight;
    const double wheel_z = Plane{}.Wheel(is_left, 0).z;
    const double knee_z = wheel_z + (cad.w - cad.k).norm();
    const double radius = cad.k.norm();
    if (!(knee_z > 0 && knee_z < radius)) return false;
    center = {wheel_z, -std::sqrt(radius * radius - knee_z * knee_z)};
    return true;
  };
  Point left{}, right{};
  return wheel(true, left) && wheel(false, right) &&
         SolveMeasuredOffsets(left, right, raw, signs, out);
}

}  // namespace control::hip_floor
