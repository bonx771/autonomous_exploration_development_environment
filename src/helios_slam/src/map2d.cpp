#include "helios_slam/map2d.h"

#include <algorithm>
#include <cstdio>
#include <functional>
#include <queue>

namespace helios {
namespace {
struct Offset { int dc, dr; float d; };
std::vector<Offset> disc(double radius, double res) {
  std::vector<Offset> o;
  const int n = int(std::ceil(radius / res));
  for (int r = -n; r <= n; ++r)
    for (int c = -n; c <= n; ++c) {
      const float d = float(std::hypot(r, c) * res);
      if ((r || c) && d <= radius + 1e-6) o.push_back({c, r, d});
    }
  return o;
}

constexpr float kNone = -1e9f;  // no ground known

// The surface that the robot has driven on, up to the next kerb, wall or unscanned ground. Kerbs are too low
// for the obstacle map: they show as a step of the ground that is steeper than the ground on both sides of it.
std::vector<uint8_t> roadSurface(int W, int H, const std::vector<float>& ground, const std::vector<uint8_t>& v,
                                 const std::vector<uint8_t>& driven, const Map2DParams& P) {
  const size_t N = ground.size();
  std::vector<uint8_t> kerb(N, 0), road(N, 0);
  // Each cell: ground around it = plane + step across the cell, for four directions of the kerb. The fit
  // over 1.4 m x 1 m averages out the roughness of single cells and a slope is no step.
  const int dirs[4][2] = {{1, 0}, {0, 1}, {1, 1}, {1, -1}};
#pragma omp parallel for schedule(dynamic, 16)
  for (int r = 5; r < H - 5; ++r)
    for (int c = 5; c < W - 5; ++c) {
      const size_t i = size_t(r) * W + c;
      if (v[i] != Map2D::kFree) continue;
      for (const auto& d : dirs) {
        const long along = long(d[1]) * W + d[0], side = long(d[0]) * W - d[1];
        Eigen::Matrix4d A = Eigen::Matrix4d::Zero();
        Eigen::Vector4d y = Eigen::Vector4d::Zero();
        int n[2] = {0, 0};
        const float base = ground[i] != kNone ? ground[i] : ground[i + along];
        for (int u = -3; u <= 3; ++u)
          for (int w = -2; w <= 2; ++w) {
            const size_t j = size_t(long(i) + u * along + w * side);
            if (u == 0 || ground[j] == kNone || std::fabs(ground[j] - base) > 0.6f) continue;
            const Eigen::Vector4d x(1, u, w, u > 0 ? 1 : 0);
            A += x * x.transpose();
            y += x * double(ground[j] - base);
            ++n[u > 0];
          }
        if (n[0] < 8 || n[1] < 8) continue;
        const Eigen::LDLT<Eigen::Matrix4d> solver(A);
        if (solver.vectorD().minCoeff() < 1e-3) continue;
        if (std::fabs(solver.solve(y)(3)) > P.kerb_height) { kerb[i] = 1; break; }
      }
    }
  // Only steps that go on for a while.
  std::vector<uint8_t> seen(N, 0);
  std::vector<size_t> part;
  for (size_t i = 0; i < N; ++i) {
    if (!kerb[i] || seen[i]) continue;
    part.assign(1, i);
    seen[i] = 1;
    int c0 = W, c1 = 0, r0 = H, r1 = 0;
    for (size_t k = 0; k < part.size(); ++k) {
      const int c = int(part[k] % W), r = int(part[k] / W);
      c0 = std::min(c0, c); c1 = std::max(c1, c); r0 = std::min(r0, r); r1 = std::max(r1, r);
      for (int dr = -1; dr <= 1; ++dr)
        for (int dc = -1; dc <= 1; ++dc) {
          const size_t j = size_t(r + dr) * W + (c + dc);
          if (kerb[j] && !seen[j]) { seen[j] = 1; part.push_back(j); }
        }
    }
    if (std::hypot(c1 - c0 + 1, r1 - r0 + 1) * P.resolution < P.kerb_length) for (size_t j : part) kerb[j] = 0;
  }
  for (size_t i = 0; i < N; ++i) if (driven[i]) kerb[i] = 0;
  // Spread from the drive, but only through gaps that the robot fits into: kerbs are never seen without holes.
  const std::vector<Offset> body = disc(P.robot_radius, P.resolution);
  std::vector<uint8_t> tight(N, 0), core(N, 0);
  for (size_t i = 0; i < N; ++i) {
    const bool stop = kerb[i] || v[i] != Map2D::kFree;
    if (!stop) continue;
    tight[i] = 1;
    const int c = int(i % W), r = int(i / W);
    bool rim = false;  // inner cells have nothing to add
    for (int dr = -1; dr <= 1 && !rim; ++dr)
      for (int dc = -1; dc <= 1 && !rim; ++dc) {
        if (c + dc < 0 || r + dr < 0 || c + dc >= W || r + dr >= H) continue;
        const size_t j = size_t(r + dr) * W + (c + dc);
        rim = !kerb[j] && v[j] == Map2D::kFree;
      }
    if (!rim) continue;
    for (const Offset& o : body)
      if (c + o.dc >= 0 && r + o.dr >= 0 && c + o.dc < W && r + o.dr < H) tight[size_t(r + o.dr) * W + (c + o.dc)] = 1;
  }
  part.clear();
  for (size_t i = 0; i < N; ++i) if (driven[i]) { core[i] = 1; part.push_back(i); }
  for (size_t k = 0; k < part.size(); ++k) {
    const int c = int(part[k] % W), r = int(part[k] / W);
    for (int dr = -1; dr <= 1; ++dr)
      for (int dc = -1; dc <= 1; ++dc) {
        if (c + dc < 0 || r + dr < 0 || c + dc >= W || r + dr >= H) continue;
        const size_t j = size_t(r + dr) * W + (c + dc);
        if (!core[j] && !tight[j]) { core[j] = 1; part.push_back(j); }
      }
  }
  for (size_t i : part) {
    road[i] = 1;
    const int c = int(i % W), r = int(i / W);
    for (const Offset& o : body) {
      if (c + o.dc < 0 || r + o.dr < 0 || c + o.dc >= W || r + o.dr >= H) continue;
      const size_t j = size_t(r + o.dr) * W + (c + o.dc);
      if (!kerb[j] && v[j] == Map2D::kFree) road[j] = 1;
    }
  }
  // Marks of single scans: hairlines on the road, below 0.6 m wide and 3 m long. Real beds and islands are wider.
  std::vector<uint8_t> wide(N, 0);
  for (int r = 1; r < H - 1; ++r)
    for (int c = 1; c < W - 1; ++c) {
      const size_t i = size_t(r) * W + c;
      bool full = true;
      for (int dr = -1; dr <= 1 && full; ++dr) for (int dc = -1; dc <= 1 && full; ++dc) full = !road[i + long(dr) * W + dc];
      if (full) for (int dr = -1; dr <= 1; ++dr) for (int dc = -1; dc <= 1; ++dc) wide[i + long(dr) * W + dc] = 1;
    }
  std::fill(seen.begin(), seen.end(), 0);
  const auto hair = [&](size_t i) { return !road[i] && !wide[i] && v[i] == Map2D::kFree; };
  for (size_t i = 0; i < N; ++i) {
    if (!hair(i) || seen[i]) continue;
    part.assign(1, i);
    seen[i] = 1;
    int c0 = W, c1 = 0, r0 = H, r1 = 0;
    for (size_t k = 0; k < part.size(); ++k) {
      const int c = int(part[k] % W), r = int(part[k] / W);
      c0 = std::min(c0, c); c1 = std::max(c1, c); r0 = std::min(r0, r); r1 = std::max(r1, r);
      for (int dr = -1; dr <= 1; ++dr)
        for (int dc = -1; dc <= 1; ++dc) {
          if (c + dc < 0 || r + dr < 0 || c + dc >= W || r + dr >= H) continue;
          const size_t j = size_t(r + dr) * W + (c + dc);
          if (hair(j) && !seen[j]) { seen[j] = 1; part.push_back(j); }
        }
    }
    if (std::hypot(c1 - c0 + 1, r1 - r0 + 1) * P.resolution < 3.0) for (size_t j : part) road[j] = 1;
  }
  return road;
}

bool writePgm(const std::string& file, int width, int height, const std::function<uint8_t(size_t)>& value) {
  FILE* f = std::fopen(file.c_str(), "wb");
  if (!f) return false;
  std::fprintf(f, "P5\n%d %d\n255\n", width, height);
  std::vector<uint8_t> line(width);
  bool ok = true;
  for (int r = height - 1; r >= 0; --r) {  // image row 0 is the top
    for (int c = 0; c < width; ++c) line[c] = value(size_t(r) * width + c);
    ok = std::fwrite(line.data(), 1, line.size(), f) == line.size() && ok;
  }
  return std::fclose(f) == 0 && ok;
}
}  // namespace

Map2D projectMap(const Cloud& map, const std::vector<Pose>& path, const Map2DParams& P) {
  Map2D out;
  if (map.empty() || path.empty()) return out;
  const double res = P.resolution, reach = 100.0;
  // Work area: everything within reach of the path.
  double x0 = 1e18, y0 = 1e18, x1 = -1e18, y1 = -1e18;
  for (const Pose& q : path) { x0 = std::min(x0, q.p.x()); x1 = std::max(x1, q.p.x()); y0 = std::min(y0, q.p.y()); y1 = std::max(y1, q.p.y()); }
  x0 = std::floor((x0 - reach) / res) * res;
  y0 = std::floor((y0 - reach) / res) * res;
  const int W = int(std::ceil((x1 + reach - x0) / res)), H = int(std::ceil((y1 + reach - y0) / res));
  const size_t N = size_t(W) * H;
  auto inside = [&](int c, int r) { return c >= 0 && r >= 0 && c < W && r < H; };
  auto cellOf = [&](double x, double y) -> long {
    const int c = int(std::floor((x - x0) / res)), r = int(std::floor((y - y0) / res));
    return inside(c, r) ? long(r) * W + c : -1;
  };

  // Heights of all points, sorted within each cell.
  std::vector<uint32_t> start(N + 1, 0);
  for (const V3f& p : map) { const long i = cellOf(p.x(), p.y()); if (i >= 0) ++start[i + 1]; }
  for (size_t i = 0; i < N; ++i) start[i + 1] += start[i];
  std::vector<float> z(start[N]);
  {
    std::vector<uint32_t> at(start.begin(), start.end() - 1);
    for (const V3f& p : map) { const long i = cellOf(p.x(), p.y()); if (i >= 0) z[at[i]++] = p.z(); }
  }
  for (size_t i = 0; i < N; ++i) std::sort(z.begin() + start[i], z.begin() + start[i + 1]);

  // How high the LiDAR rides above the ground, measured beside the robot along the drive.
  double lidar_height = 1.2;
  {
    std::vector<double> all;
    const std::vector<Offset> ring = disc(2.5, res);
    const size_t step = std::max<size_t>(1, path.size() / 300);
    for (size_t k = 0; k < path.size(); k += step) {
      const Pose& q = path[k];
      const V3 up = q.q * V3::UnitZ();
      const long c0 = cellOf(q.p.x(), q.p.y());
      std::vector<double> h;
      for (const Offset& o : ring) {
        const int c = int(c0 % W) + o.dc, r = int(c0 / W) + o.dr;
        if (o.d < 0.8 || !inside(c, r)) continue;
        const size_t i = size_t(r) * W + c;
        for (uint32_t j = start[i]; j < start[i + 1]; ++j) {
          const double d = -up.dot(V3(x0 + (c + 0.5) * res, y0 + (r + 0.5) * res, z[j]) - q.p);
          if (d > 0.3 && d < 3.0) { h.push_back(d); break; }  // the lowest point of the cell
        }
      }
      if (h.size() < 30) continue;
      std::nth_element(h.begin(), h.begin() + h.size() / 2, h.end());
      all.push_back(h[h.size() / 2]);
    }
    if (!all.empty()) { std::nth_element(all.begin(), all.begin() + all.size() / 2, all.end()); lidar_height = all[all.size() / 2]; }
  }

  // Follow the ground outwards from the path. Short hops first (cost d^2), so a cell takes its
  // height from its closest known neighbour.
  std::vector<float> ground(N, kNone);
  std::vector<uint8_t> driven(N, 0);
  struct Item { float cost, h; uint32_t cell; bool operator<(const Item& o) const { return cost > o.cost; } };
  std::priority_queue<Item> open;
  const std::vector<Offset> foot = disc(P.robot_radius, res);
  for (size_t k = 0; k < path.size(); ++k) {
    // Key frames are up to 0.8 m apart; fill in between unless there is a gap.
    const Pose& a = path[k];
    const Pose& b = path[std::min(k + 1, path.size() - 1)];
    const double gap = (b.p - a.p).norm();
    const int n = gap < 3.0 ? std::max(1, int(std::ceil(gap / res))) : 1;
    for (int s = 0; s < n; ++s) {
      const V3 g = a.p + (b.p - a.p) * (double(s) / n) - a.q * V3::UnitZ() * lidar_height;
      const long c = cellOf(g.x(), g.y());
      if (c < 0) continue;
      driven[c] = 1;
      open.push({0, float(g.z()), uint32_t(c)});
      for (const Offset& o : foot) {
        const int cc = int(c % W) + o.dc, rr = int(c / W) + o.dr;
        if (inside(cc, rr)) { driven[size_t(rr) * W + cc] = 1; open.push({o.d * o.d, float(g.z()), uint32_t(size_t(rr) * W + cc)}); }
      }
    }
  }
  const std::vector<Offset> hop = disc(P.fill, res);
  const float slope = float(std::tan(P.max_slope_deg * M_PI / 180));
  while (!open.empty()) {
    const Item it = open.top();
    open.pop();
    if (ground[it.cell] != kNone) continue;
    ground[it.cell] = it.h;
    const int c = int(it.cell % W), r = int(it.cell / W);
    for (const Offset& o : hop) {
      if (!inside(c + o.dc, r + o.dr)) continue;
      const size_t j = size_t(r + o.dr) * W + (c + o.dc);
      if (ground[j] != kNone || start[j] == start[j + 1]) continue;
      const float tol = 0.06f + slope * o.d;
      const auto lo = std::lower_bound(z.begin() + start[j], z.begin() + start[j + 1], it.h - tol);
      if (lo == z.begin() + start[j + 1] || *lo > it.h + tol) continue;
      open.push({it.cost + o.d * o.d, *lo, uint32_t(j)});
    }
  }

  // Obstacles: points standing on the nearest ground, at most 2 m away from it.
  std::vector<uint8_t> v(N, uint8_t(Map2D::kUnknown)), tall(N, 0);
  const std::vector<Offset> near = [&] { auto o = disc(2.0, res); std::sort(o.begin(), o.end(), [](const Offset& a, const Offset& b) { return a.d < b.d; }); return o; }();
  for (size_t i = 0; i < N; ++i) {
    if (ground[i] != kNone) v[i] = Map2D::kFree;
    if (start[i] == start[i + 1]) continue;
    float h = ground[i];
    if (h == kNone) {
      const int c = int(i % W), r = int(i / W);
      for (const Offset& o : near)
        if (inside(c + o.dc, r + o.dr) && ground[size_t(r + o.dr) * W + (c + o.dc)] != kNone) { h = ground[size_t(r + o.dr) * W + (c + o.dc)]; break; }
      if (h == kNone) continue;
    }
    const auto b = z.begin() + start[i], e = z.begin() + start[i + 1];
    tall[i] = uint8_t(std::min<long>(255, std::upper_bound(b, e, h + float(P.max_height)) - std::lower_bound(b, e, h + float(P.min_height))));
  }
  for (size_t i = 0; i < N; ++i) {
    if (!tall[i]) continue;
    // A single point is an obstacle only next to a better confirmed one.
    bool ok = tall[i] >= 2;
    const int c = int(i % W), r = int(i / W);
    for (int dr = -1; dr <= 1 && !ok; ++dr)
      for (int dc = -1; dc <= 1 && !ok; ++dc) ok = inside(c + dc, r + dr) && tall[size_t(r + dr) * W + c + dc] >= 2;
    if (ok) v[i] = Map2D::kObstacle;
  }

  // Close small unscanned gaps (grow what is known, then shrink it back).
  {
    const std::vector<Offset> d = disc(P.fill / 2, res);
    std::vector<uint8_t> grown(N, 0);
    for (size_t i = 0; i < N; ++i) {
      if (v[i] == Map2D::kUnknown) continue;
      grown[i] = 1;
      const int c = int(i % W), r = int(i / W);
      for (const Offset& o : d) if (inside(c + o.dc, r + o.dr)) grown[size_t(r + o.dr) * W + c + o.dc] = 1;
    }
    for (size_t i = 0; i < N; ++i) {
      if (v[i] != Map2D::kUnknown || !grown[i]) continue;
      const int c = int(i % W), r = int(i / W);
      bool all = true;
      for (const Offset& o : d) all = all && inside(c + o.dc, r + o.dr) && grown[size_t(r + o.dr) * W + c + o.dc];
      if (all) v[i] = Map2D::kFree;
    }
  }
  for (size_t i = 0; i < N; ++i) if (driven[i]) v[i] = Map2D::kFree;
  const std::vector<uint8_t> road = roadSurface(W, H, ground, v, driven, P);

  // Crop to what is known, with a margin of 1 m.
  int c0 = W, c1 = -1, r0 = H, r1 = -1;
  for (int r = 0; r < H; ++r)
    for (int c = 0; c < W; ++c)
      if (v[size_t(r) * W + c] != Map2D::kUnknown) { c0 = std::min(c0, c); c1 = std::max(c1, c); r0 = std::min(r0, r); r1 = std::max(r1, r); }
  if (c1 < 0) return out;
  const int m = int(std::ceil(1.0 / res));
  c0 = std::max(0, c0 - m); r0 = std::max(0, r0 - m); c1 = std::min(W - 1, c1 + m); r1 = std::min(H - 1, r1 + m);
  out.width = c1 - c0 + 1;
  out.height = r1 - r0 + 1;
  out.resolution = res;
  out.origin_x = x0 + c0 * res;
  out.origin_y = y0 + r0 * res;
  out.v.reserve(size_t(out.width) * out.height);
  out.road.reserve(out.v.capacity());
  for (int r = r0; r <= r1; ++r) {
    out.v.insert(out.v.end(), v.begin() + size_t(r) * W + c0, v.begin() + size_t(r) * W + c1 + 1);
    out.road.insert(out.road.end(), road.begin() + size_t(r) * W + c0, road.begin() + size_t(r) * W + c1 + 1);
  }
  return out;
}

bool writeMap2D(const std::string& dir, const Map2D& m) {
  if (m.v.empty()) return false;
  const bool ok = writePgm(dir + "/map_2D.pgm", m.width, m.height, [&](size_t i) { return m.v[i]; });
  FILE* f = std::fopen((dir + "/map_2D.yaml").c_str(), "w");
  if (!f) return false;
  std::fprintf(f, "image: map_2D.pgm\nresolution: %g\norigin: [%.3f, %.3f, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n", m.resolution, m.origin_x, m.origin_y);
  return std::fclose(f) == 0 && ok;
}

bool writeRoad(const std::string& dir, const Map2D& m) {
  if (m.road.empty() || m.road.size() != size_t(m.width) * m.height) return false;
  return writePgm(dir + "/map_2D_road.pgm", m.width, m.height, [&](size_t i) { return uint8_t(m.road[i] ? 254 : 0); });
}

}  // namespace helios
