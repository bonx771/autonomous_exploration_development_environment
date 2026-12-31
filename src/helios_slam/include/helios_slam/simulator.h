// Synthetic 32-line scanner for tests: hilly road, buildings, trees, exact ground truth.
// Every ray is cast from the pose the robot had at that instant, so turning distorts scans
// exactly as on the real LiDAR.
#pragma once
#include <functional>
#include <random>

#include "helios_slam/core.h"

namespace helios {
class Simulator {
 public:
  struct Box { V3 lo, hi; };
  struct Tree { double x, y, r, h; };
  double slope_start = 40, slope_end = 120, slope = std::tan(8 * M_PI / 180);  // road climbs along +x
  std::vector<Box> boxes;
  std::vector<Tree> trees;

  explicit Simulator(unsigned seed = 1) : rng_(seed) {
    std::uniform_real_distribution<double> u(-1, 1);
    for (double x = -30; x < 170; x += 7) for (int s = -1; s <= 1; s += 2) trees.push_back({x + 1.5 * u(rng_), s * (6 + 0.7 * u(rng_)), 0.12 + 0.05 * u(rng_), 4 + u(rng_)});
    for (const auto& b : std::vector<Box>{{V3(-28, 12, -5), V3(-6, 24, 9)}, {V3(4, 13, -5), V3(26, 26, 9)}, {V3(-25, -26, -5), V3(0, -12, 8)}, {V3(60, 14, -5), V3(80, 24, 16)}, {V3(100, -26, -5), V3(125, -13, 20)}, {V3(150, -10, -5), V3(153, 10, 22)}}) boxes.push_back(b);
  }
  double ground(double x) const { return x < slope_start ? 0 : (std::min(x, slope_end) - slope_start) * slope; }
  // Robot pose standing on the road, LiDAR 1.0 m above it.
  Pose onGround(double x, double y, double yaw) const {
    const double e = 0.4, dz = (ground(x + e) - ground(x - e)) / (2 * e);
    const V3 n = V3(-dz, 0, 1).normalized();
    const V3 f = (V3(std::cos(yaw), std::sin(yaw), 0) - n * n.dot(V3(std::cos(yaw), std::sin(yaw), 0))).normalized();
    M3 R;
    R.col(0) = f; R.col(1) = n.cross(f); R.col(2) = n;
    return Pose(Quat(R), V3(x, y, ground(x)) + n * 1.0);
  }
  double cast(const V3& o, const V3& d) const {
    double best = 120;
    const double seg[4] = {-1e4, slope_start, slope_end, 1e4};
    for (int i = 0; i < 3; ++i) {
      const double k = i == 1 ? slope : 0, z0 = i == 2 ? ground(slope_end) : 0, x0 = i == 1 ? slope_start : 0;
      const double den = d.z() - k * d.x();  // z = z0 + k (x - x0)
      if (std::abs(den) < 1e-9) continue;
      const double t = (z0 + k * (o.x() - x0) - o.z()) / den, x = o.x() + t * d.x();
      if (t > 0 && t < best && x >= seg[i] && x < seg[i + 1]) best = t;
    }
    for (const Box& b : boxes) {
      double lo = 0, hi = best;
      for (int k = 0; k < 3; ++k) {
        const double a = (b.lo(k) - o(k)) / d(k), c = (b.hi(k) - o(k)) / d(k);
        lo = std::max(lo, std::min(a, c)); hi = std::min(hi, std::max(a, c));
      }
      if (lo < hi && lo > 0) best = lo;
    }
    for (const Tree& c : trees) {
      const double ox = o.x() - c.x, oy = o.y() - c.y, A = d.x() * d.x() + d.y() * d.y(), B = ox * d.x() + oy * d.y(), D = B * B - A * (ox * ox + oy * oy - c.r * c.r);
      if (D <= 0) continue;
      const double t = (-B - std::sqrt(D)) / A, z = o.z() + t * d.z();
      if (t > 0 && t < best && z < ground(c.x) + c.h) best = t;
    }
    return best;
  }
  // truth(t): pose at absolute time t. The scan starts at t0 and lasts one period.
  std::vector<ScanPoint> scan(const std::function<Pose(double)>& truth, double t0, double period = 0.05, int cols = 900) {
    std::vector<ScanPoint> out;
    std::normal_distribution<double> noise(0, 0.015);
    static const double el[32] = {-55, -51, -47, -43, -40, -38, -36.7, -33.6, -30.7, -27.6, -24.9, -21.8, -18.9, -15.8, -12.8, -9.8, -7.9, -6.5, -5.1, -4, -2.7, -1.3, 0, 1.3, 2.7, 4, 5.5, 7, 8.9, 10.9, 13, 14.9};
    for (int c = 0; c < cols; ++c) {
      const double t = period * c / cols, az = -2 * M_PI * c / cols;
      const double a = std::remainder(az, 2 * M_PI) * 180 / M_PI;
      if (std::abs(a) > 160) continue;
      const Pose P = truth(t0 + t);
      for (int r = 0; r < 32; ++r) {
        const double e = el[r] * M_PI / 180;
        const V3 d(std::cos(e) * std::cos(az), std::cos(e) * std::sin(az), std::sin(e));
        const double range = cast(P.p, P.q * d);
        if (range < 1.2 || range > 100) continue;
        ScanPoint p;
        p.p = (d * (range + noise(rng_))).cast<float>();
        p.t = float(t);
        p.ring = uint8_t(r);
        out.push_back(p);
      }
    }
    markEdges(&out);
    return out;
  }

 private:
  std::mt19937 rng_;
};
}  // namespace helios
