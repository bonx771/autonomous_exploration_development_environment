#include "helios_slam/core.h"

#include <ceres/ceres.h>
#include <omp.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <unordered_set>

namespace helios {

Quat expQ(const V3& w) {
  const double a = w.norm();
  if (a < 1e-9) return Quat(1, 0.5 * w.x(), 0.5 * w.y(), 0.5 * w.z()).normalized();
  return Quat(Eigen::AngleAxisd(a, w / a));
}
V3 logQ(const Quat& q0) {
  Quat q = q0.w() < 0 ? Quat(-q0.w(), -q0.x(), -q0.y(), -q0.z()) : q0;
  const double s = q.vec().norm();
  if (s < 1e-9) return 2.0 * q.vec();
  return q.vec() * (2.0 * std::atan2(s, q.w()) / s);
}

// ------------------------------------------------------------------ local map
void LocalMap::rehash(size_t n) {
  keys_.assign(n, 0);
  vals_.assign(n, -1);
  mask_ = n - 1;
  for (size_t b = 0; b < block_key_.size(); ++b) {
    size_t i = mix(block_key_[b]) & mask_;
    while (keys_[i]) i = (i + 1) & mask_;
    keys_[i] = block_key_[b];
    vals_[i] = int32_t(b);
  }
}
int LocalMap::findOrAdd(uint64_t key) {
  const int f = find(key);
  if (f >= 0) return f;
  Block b;
  std::fill(b.c, b.c + 64, -1);
  blocks_.push_back(b);
  block_key_.push_back(key);
  if (blocks_.size() * 2 > keys_.size()) { rehash(keys_.size() * 2); return int(blocks_.size()) - 1; }
  size_t i = mix(key) & mask_;
  while (keys_[i]) i = (i + 1) & mask_;
  keys_[i] = key;
  vals_[i] = int32_t(blocks_.size()) - 1;
  return int(blocks_.size()) - 1;
}
void LocalMap::insert(const V3f& p, float s) {
  const int x = int(std::floor(p.x() * inv_)), y = int(std::floor(p.y() * inv_)), z = int(std::floor(p.z() * inv_));
  int32_t& id = blocks_[findOrAdd(pack(x >> 2, y >> 2, z >> 2))].c[(x & 3) | ((y & 3) << 2) | ((z & 3) << 4)];
  if (id < 0) { id = int32_t(cells_.size()); cells_.emplace_back(); }
  Cell& c = cells_[id];
  int slot = -1;
  for (int i = 0; i < c.n; ++i) {
    const float dx = c.x[i] - p.x(), dy = c.y[i] - p.y(), dz = c.z[i] - p.z();
    if (dx * dx + dy * dy + dz * dz < spacing2_) {
      // Refresh old points, otherwise eviction would leave holes in places still in use.
      if (s - c.s[i] < 20.0f) return;
      slot = i;
      break;
    }
  }
  if (slot < 0) { if (c.n == kMax) return; slot = c.n++; }
  c.x[slot] = p.x(); c.y[slot] = p.y(); c.z[slot] = p.z(); c.s[slot] = s;
}
void LocalMap::evict(float s_min) {
  std::vector<Block> blocks;
  std::vector<uint64_t> keys;
  std::vector<Cell> cells;
  cells.reserve(cells_.size());
  for (size_t b = 0; b < blocks_.size(); ++b) {
    Block nb;
    bool any = false;
    for (int k = 0; k < 64; ++k) {
      nb.c[k] = -1;
      if (blocks_[b].c[k] < 0) continue;
      const Cell& o = cells_[blocks_[b].c[k]];
      Cell c;
      for (int i = 0; i < o.n; ++i)
        if (o.s[i] >= s_min) { c.x[c.n] = o.x[i]; c.y[c.n] = o.y[i]; c.z[c.n] = o.z[i]; c.s[c.n] = o.s[i]; ++c.n; }
      if (c.n) { nb.c[k] = int32_t(cells.size()); cells.push_back(c); any = true; }
    }
    if (any) { blocks.push_back(nb); keys.push_back(block_key_[b]); }
  }
  blocks_.swap(blocks);
  block_key_.swap(keys);
  cells_.swap(cells);
  size_t n = 1 << 12;
  while (n < blocks_.size() * 2) n <<= 1;
  rehash(n);
}
bool LocalMap::occupied(const V3f& p) const {
  const int x = int(std::floor(p.x() * inv_)), y = int(std::floor(p.y() * inv_)), z = int(std::floor(p.z() * inv_));
  const int b = find(pack(x >> 2, y >> 2, z >> 2));
  return b >= 0 && blocks_[b].c[(x & 3) | ((y & 3) << 2) | ((z & 3) << 4)] >= 0;
}
int LocalMap::knn(const V3f& q, float max_d2, int k, V3f* out) const {
  const int x = int(std::floor(q.x() * inv_)), y = int(std::floor(q.y() * inv_)), z = int(std::floor(q.z() * inv_));
  float d[16];
  int n = 0;
  for (int bz = (z - 1) >> 2; bz <= (z + 1) >> 2; ++bz)
    for (int by = (y - 1) >> 2; by <= (y + 1) >> 2; ++by)
      for (int bx = (x - 1) >> 2; bx <= (x + 1) >> 2; ++bx) {
        const int b = find(pack(bx, by, bz));
        if (b < 0) continue;
        const Block& B = blocks_[b];
        for (int cz = std::max(z - 1, bz * 4); cz <= std::min(z + 1, bz * 4 + 3); ++cz)
          for (int cy = std::max(y - 1, by * 4); cy <= std::min(y + 1, by * 4 + 3); ++cy)
            for (int cx = std::max(x - 1, bx * 4); cx <= std::min(x + 1, bx * 4 + 3); ++cx) {
              const int id = B.c[(cx & 3) | ((cy & 3) << 2) | ((cz & 3) << 4)];
              if (id < 0) continue;
              const Cell& c = cells_[id];
              for (int a = 0; a < c.n; ++a) {
                const float dx = c.x[a] - q.x(), dy = c.y[a] - q.y(), dz = c.z[a] - q.z();
                const float dd = dx * dx + dy * dy + dz * dz;
                if (dd > max_d2 || (n == k && dd >= d[n - 1])) continue;
                int e = n < k ? n++ : n - 1;
                for (; e > 0 && d[e - 1] > dd; --e) { d[e] = d[e - 1]; out[e] = out[e - 1]; }
                d[e] = dd;
                out[e] = V3f(c.x[a], c.y[a], c.z[a]);
              }
            }
      }
  return n;
}

Cloud voxelDown(const Cloud& in, double voxel) {
  std::unordered_set<uint64_t> seen;
  seen.reserve(in.size());
  Cloud out;
  out.reserve(in.size() / 2);
  const float inv = float(1.0 / voxel);
  for (const V3f& p : in) {
    const uint64_t k = (uint64_t(int(std::floor(p.x() * inv)) + (1 << 20)) << 42) |
                       (uint64_t(int(std::floor(p.y() * inv)) + (1 << 20)) << 21) |
                       uint64_t(int(std::floor(p.z() * inv)) + (1 << 20));
    if (seen.insert(k * 0x9E3779B97F4A7C15ull).second) out.push_back(p);
  }
  return out;
}

void correctRings(std::vector<ScanPoint>* scan, const std::vector<double>& off) {
  if (off.empty()) return;
  for (ScanPoint& s : *scan) {
    if (s.ring >= off.size()) continue;
    const float a = float(-off[s.ring] * M_PI / 180), d = s.p.head<2>().norm();
    if (d < 1e-3f) continue;
    const float c = std::cos(a), n = std::sin(a), k = (c * d - n * s.p.z()) / d;
    s.p = V3f(s.p.x() * k, s.p.y() * k, n * d + c * s.p.z());
  }
}

void markEdges(std::vector<ScanPoint>* scan) {
  constexpr int kRings = 128;
  std::vector<std::vector<int>> ring(kRings);
  std::vector<float> az(scan->size()), r(scan->size());
  for (size_t i = 0; i < scan->size(); ++i) {
    ScanPoint& s = (*scan)[i];
    s.edge = 0;
    az[i] = std::atan2(s.p.y(), s.p.x());
    r[i] = s.p.norm();
    if (s.ring < kRings) ring[s.ring].push_back(int(i));
  }
  constexpr float kStep = 0.021f;  // about 1.2 deg: neighbours farther apart are not neighbours
  std::vector<std::vector<int>> cand(kRings);
  for (int k = 0; k < kRings; ++k) {
    const std::vector<int>& v = ring[k];
    const int n = int(v.size());
    for (int i = 1; i + 1 < n; ++i) {
      const int c = v[i];
      if (r[c] > 40) continue;
      const float jump = std::max(0.4f, 0.06f * r[c]);
      bool e = false;
      for (int s = -1; s <= 1; s += 2) {
        // Up to two points further, to step over mixed returns on the rim itself.
        for (int d = 1; d <= 2 && i + s * d >= 0 && i + s * d < n; ++d) {
          const int o = v[i + s * d];
          const float da = std::abs(std::remainder(az[o] - az[c], float(2 * M_PI)));
          if (da > kStep * d) break;
          if (r[o] - r[c] > jump) { e = true; break; }
        }
      }
      if (e) cand[k].push_back(c);
    }
    std::sort(cand[k].begin(), cand[k].end(), [&](int x, int y) { return az[x] < az[y]; });
  }
  for (int k = 0; k < kRings; ++k)
    for (int c : cand[k]) {
      const V3f& p = (*scan)[c].p;
      for (int q = std::max(0, k - 2); q <= std::min(kRings - 1, k + 2) && !(*scan)[c].edge; ++q) {
        if (q == k) continue;
        auto it = std::lower_bound(cand[q].begin(), cand[q].end(), az[c] - 0.03f, [&](int x, float a) { return az[x] < a; });
        for (; it != cand[q].end() && az[*it] < az[c] + 0.03f; ++it) {
          const V3f d = (*scan)[*it].p - p;
          if (std::abs(d.z()) > 0.08f && d.head<2>().norm() < 0.4f * std::abs(d.z())) { (*scan)[c].edge = 1; break; }
        }
      }
    }
}

// ------------------------------------------------------------------ registration
namespace {
enum FitType { kNone = 0, kPlane = 1, kLine = 2, kEdge = 3 };
// Plane, or a near-vertical line (trunk, lamp post, wall corner). Lines in any other
// direction are refused: on the ground they are only the scan ring itself.
FitType fit(const V3f* nn, int n, const V3& up, V3* c, V3* dir) {
  c->setZero();
  for (int i = 0; i < n; ++i) *c += nn[i].cast<double>();
  *c /= n;
  M3 S = M3::Zero();
  for (int i = 0; i < n; ++i) { const V3 d = nn[i].cast<double>() - *c; S += d * d.transpose(); }
  S /= n;
  Eigen::SelfAdjointEigenSolver<M3> es;
  es.computeDirect(S);
  const V3 l = es.eigenvalues();
  if (l(0) < 0.0064 && l(0) < 0.1 * l(1) && l(1) > 0.06 * l(2)) { *dir = es.eigenvectors().col(0); return kPlane; }
  if (l(1) < 0.0225 && l(2) > 6.0 * l(1) && std::abs(es.eigenvectors().col(2).dot(up)) > 0.85) { *dir = es.eigenvectors().col(2); return kLine; }
  return kNone;
}
// Upright edge: the neighbours stand on one spot when seen from above.
FitType fitEdge(const V3f* nn, int n, const V3& up, V3* c) {
  c->setZero();
  for (int i = 0; i < n; ++i) *c += nn[i].cast<double>();
  *c /= n;
  double s = 0;
  for (int i = 0; i < n; ++i) { V3 d = nn[i].cast<double>() - *c; d -= up * up.dot(d); s += d.squaredNorm(); }
  return s / n < 0.0225 ? kEdge : kNone;
}
M3 skew(const V3& a) { M3 m; m << 0, -a.z(), a.y(), a.z(), 0, -a.x(), -a.y(), a.x(), 0; return m; }
}  // namespace

AlignResult align(const LocalMap& map, const Cloud& src, const LocalMap& edge_map, const Cloud& edges, const Pose& guess, const V3& up,
                  const std::vector<std::pair<double, double>>& stages, int iters, int threads) {
  AlignResult R;
  R.T = guess;
  constexpr int K = 8;
  const int M = int(src.size()), N = M + int(edges.size());
  struct Corr { V3 c, d; int type; };
  static thread_local std::vector<Corr> corr_store;
  corr_store.resize(N);
  Corr* const corr = corr_store.data();
  for (size_t st = 0; st < stages.size(); ++st) {
    const float max_d2 = float(stages[st].first * stages[st].first);
    const double k2 = stages[st].second * stages[st].second;
    for (int it = 0; it < iters; ++it) {
      double moved_r = 0, moved_t = 0;
      for (int gn = 0; gn < 2; ++gn) {
        M6 H = M6::Zero();
        V6 b = V6::Zero();
        double ww = 0, se = 0;
        int matched = 0, in = 0, close = 0, n_edge = 0;
        const Pose T = R.T;
        const M3 Rm = T.q.toRotationMatrix();
#pragma omp parallel num_threads(threads)
        {
          M6 h = M6::Zero();
          V6 g = V6::Zero();
          double w_ = 0, e_ = 0;
          int m_ = 0, i_ = 0, c_ = 0, ed_ = 0;
          V3f nn[K];
#pragma omp for schedule(dynamic, 64) nowait
          for (int i = 0; i < N; ++i) {
            const V3 rp = Rm * (i < M ? src[i] : edges[i - M]).cast<double>();
            const V3 x = rp + T.p;
            Corr& co = corr[i];
            if (gn == 0) {
              if (i < M) {
                const int n = map.knn(x.cast<float>(), max_d2, K, nn);
                co.type = n < 5 ? int(kNone) : int(fit(nn, n, up, &co.c, &co.d));
              } else {
                const int n = edge_map.knn(x.cast<float>(), std::min(max_d2, 0.64f), 5, nn);
                co.type = n < 3 ? int(kNone) : int(fitEdge(nn, n, up, &co.c));
                co.d = up;
              }
            }
            if (co.type == kNone) continue;
            const V3& d = co.d;
            const V3 e = x - co.c;
            if (co.type == kPlane) {
              const double r = d.dot(e);
              const double k = k2 / (k2 + r * r), w = k * k;
              V6 J;
              J << rp.cross(d), d;
              h.noalias() += (w * J) * J.transpose();
              g.noalias() += w * r * J;
              w_ += w;
              if (std::abs(r) < 0.2) { ++i_; e_ += r * r; }
              c_ += std::abs(r) < 0.07;
            } else {
              const M3 Q = M3::Identity() - d * d.transpose();
              const V3 r = Q * e;
              const double r2 = r.squaredNorm();
              const double k = k2 / (k2 + r2), w = k * k;
              Eigen::Matrix<double, 3, 6> J;
              J << -Q * skew(rp), Q;
              h.noalias() += w * J.transpose() * J;
              g.noalias() += w * J.transpose() * r;
              w_ += w;
              if (co.type == kEdge) { ++ed_; continue; }  // quality is judged on surfaces only
              if (r2 < 0.04) { ++i_; e_ += r2; }
              c_ += r2 < 0.0049;
            }
            ++m_;
          }
#pragma omp critical
          { H += h; b += g; ww += w_; se += e_; matched += m_; in += i_; close += c_; n_edge += ed_; }
        }
        if (gn == 0) {
          R.matched = matched;
          R.edges = n_edge;
          R.inlier = M ? double(in) / M : 0;
          R.score = M ? double(close) / M : 0;
          R.agree = matched ? double(close) / matched : 0;
          R.rmse = in ? std::sqrt(se / in) : 1e9;
          ++R.iterations;
        }
        if (matched < 50) return R;
        R.H = H / ww;
        const V6 dx = -(H + 1e-6 * ww * M6::Identity()).ldlt().solve(b);
        R.T.q = (expQ(dx.head<3>()) * R.T.q).normalized();
        R.T.p += dx.tail<3>();
        moved_r += dx.head<3>().norm();
        moved_t += dx.tail<3>().norm();
      }
      if (moved_r < 3e-4 && moved_t < 3e-3) break;
    }
  }
  Eigen::SelfAdjointEigenSolver<M3> es(R.H.bottomRightCorner<3, 3>());
  R.min_eig = es.eigenvalues()(0);
  return R;
}

// ------------------------------------------------------------------ front end
Slam::Slam(const Params& p) : P_(p), map_(p.map_voxel, p.map_spacing), edge_map_(p.map_voxel, 0.08) {}

Pose Slam::odomPose() const { std::lock_guard<std::mutex> l(m_); return pose_; }
Pose Slam::correction() const { std::lock_guard<std::mutex> l(m_); return corr_; }
std::vector<KeyFrame> Slam::keyframes() const { std::lock_guard<std::mutex> l(m_); return kfs_; }
std::vector<Loop> Slam::loops() const { std::lock_guard<std::mutex> l(m_); return loops_; }
std::vector<std::pair<double, Pose>> Slam::path(bool optimised) const {
  std::lock_guard<std::mutex> l(m_);
  std::vector<std::pair<double, Pose>> out;
  for (const auto& k : kfs_) out.emplace_back(k.stamp, optimised ? k.opt : k.odom);
  return out;
}

FrameInfo Slam::addScan(double stamp, const std::vector<ScanPoint>& scan) {
  const auto t0 = std::chrono::steady_clock::now();
  FrameInfo info;
  const double dt = first_ ? 0.0 : stamp - last_stamp_;
  if (!first_ && dt <= 0) { info.ok = false; return info; }

  Cloud body(scan.size());
  auto deskewPoint = [&](const ScanPoint& s) -> V3f {
    if (!P_.deskew || first_) return s.p;
    // Small-angle form is exact enough here: at 60 deg/s a 0.05 s scan turns 3 deg.
    const V3 p = s.p.cast<double>(), a = w_ * double(s.t);
    return (p + a.cross(p) + 0.5 * a.cross(a.cross(p)) + v_ * double(s.t)).cast<float>();
  };

  Pose T = pose_;
  if (!first_) {
    std::vector<int> sel;
    {
      std::unordered_set<uint64_t> seen;
      seen.reserve(scan.size());
      const float inv = float(1.0 / P_.match_voxel), r2 = float(P_.max_range * P_.max_range);
      for (size_t i = 0; i < scan.size(); ++i) {
        const V3f& p = scan[i].p;
        if (p.squaredNorm() > r2) continue;
        const uint64_t k = (uint64_t(int(std::floor(p.x() * inv)) + (1 << 20)) << 42) | (uint64_t(int(std::floor(p.y() * inv)) + (1 << 20)) << 21) | uint64_t(int(std::floor(p.z() * inv)) + (1 << 20));
        if (seen.insert(k).second) sel.push_back(int(i));
      }
      if (int(sel.size()) > P_.match_points) {
        std::vector<int> s;
        const double st = double(sel.size()) / P_.match_points;
        for (double i = 0; i < sel.size(); i += st) s.push_back(sel[size_t(i)]);
        sel.swap(s);
      }
    }
    std::vector<int> esel;
    for (size_t i = 0; i < scan.size(); ++i) if (scan[i].edge) esel.push_back(int(i));
    Cloud m(sel.size()), me(esel.size());
    const V3 w0 = w_, v0 = v_;
    // Registers the scan starting from an assumed motion (body rates over dt).
    struct Try { AlignResult r; V3 w, v; };
    auto attempt = [&](const V3& w, const V3& v) {
      Try a;
      w_ = w;
      v_ = v;
      const double h = std::min(dt, 1.5);  // after a long gap do not extrapolate further
      Pose pred = pose_ * Pose(expQ(w * h), v * h);
      for (int pass = 0; pass < 2; ++pass) {
        for (size_t i = 0; i < sel.size(); ++i) m[i] = deskewPoint(scan[sel[i]]);
        for (size_t i = 0; i < esel.size(); ++i) me[i] = deskewPoint(scan[esel[i]]);
        a.r = align(map_, m, edge_map_, me, pred, pose_.q * V3::UnitZ(),
                    pass == 0 ? std::vector<std::pair<double, double>>{{1.0, 0.5}, {0.7, 0.15}}
                              : std::vector<std::pair<double, double>>{{0.5, 0.1}},
                    pass == 0 ? 6 : 3, P_.threads);
        info.iterations += a.r.iterations;
        if (a.r.matched < 50) break;
        pred = a.r.T;
        const Pose d = pose_.inv() * pred;
        w_ = logQ(d.q) / dt;
        v_ = d.p / dt;
      }
      a.w = w_;
      a.v = v_;
      return a;
    };
    Try best = attempt(w0, v0);
    // A poor fit can mean the motion changed abruptly (sudden stop while turning, dropped
    // scans). Constant velocity then settles in a wrong minimum, so test other motions.
    if (best.r.score < 0.75 * score_avg_ || best.r.rmse > 0.06) {
      info.retried = true;
      const V3 z = V3::Zero();
      const std::pair<V3, V3> alt[] = {{z, z}, {0.5 * w0, 0.5 * v0}, {z, v0}, {w0, z}};
      for (const auto& a : alt) {
        const Try t = attempt(a.first, a.second);
        if (t.r.score > best.r.score) best = t;
      }
    }
    w_ = best.w;
    v_ = best.v;
    info.inlier = best.r.inlier;
    info.rmse = best.r.rmse;
    // At the very start the map is a single scan: few surfaces can be recognised in it yet.
    info.ok = best.r.matched >= 50 && best.r.score > (travel_ < 5.0 ? 0.02 : 0.10);
    if (info.ok) {
      T = best.r.T;
      score_avg_ = score_avg_ > 0 ? 0.95 * score_avg_ + 0.05 * best.r.score : best.r.score;
    } else {
      // Lost: hold a decaying prediction. Nothing is added to the map from such a scan.
      const double h = std::min(dt, 0.5);
      T = pose_ * Pose(expQ(w0 * h), v0 * h);
      w_ = 0.5 * w0;
      v_ = 0.5 * v0;
      score_avg_ *= 0.98;
    }
  }
  Cloud edges, kept, kept_edges;  // kept: without the sector left out of the map
  for (size_t i = 0; i < scan.size(); ++i) {
    body[i] = deskewPoint(scan[i]);
    if (scan[i].keep) kept.push_back(body[i]);
    if (!scan[i].edge) continue;
    edges.push_back(body[i]);
    if (scan[i].keep) kept_edges.push_back(body[i]);
  }

  const double step = (T.p - pose_.p).norm();
  if (step > 0.02) travel_ += step;
  const Pose di = last_insert_.inv() * T;
  if (first_ || (info.ok && (di.p.norm() > P_.map_update_dist || logQ(di.q).norm() > P_.map_update_angle_deg * M_PI / 180))) {
    const Cloud c = voxelDown(body, 0.15);
    for (const V3f& p : c)
      if (p.squaredNorm() < P_.max_range * P_.max_range) map_.insert((T * p.cast<double>()).cast<float>(), float(travel_));
    for (const V3f& p : edges) edge_map_.insert((T * p.cast<double>()).cast<float>(), float(travel_));
    last_insert_ = T;
    if (travel_ - last_evict_ > 10.0) {
      map_.evict(float(travel_ - P_.window_travel));
      edge_map_.evict(float(travel_ - P_.window_travel));
      last_evict_ = travel_;
    }
  }

  std::lock_guard<std::mutex> l(m_);
  pose_ = T;
  last_scan_ = kept;
  bool kf = kfs_.empty();
  if (!kf) {
    const Pose d = kfs_.back().odom.inv() * T;
    kf = d.p.norm() > P_.kf_dist || logQ(d.q).norm() > P_.kf_angle_deg * M_PI / 180;
  }
  if (kf && info.ok) {
    KeyFrame k;
    k.stamp = stamp;
    k.travel = travel_;
    k.odom = T;
    k.opt = corr_ * T;
    k.cloud = voxelDown(kept, P_.kf_voxel);
    k.edges = kept_edges;
    kfs_.push_back(std::move(k));
    info.keyframe = true;
  }
  first_ = false;
  last_stamp_ = stamp;
  info.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return info;
}

// ------------------------------------------------------------------ loop closure
// Correlative search in (x, y, yaw) on the structure above the ground, then ICP.
// Both key frames stood on the same ground, so relative z / roll / pitch start at 0
// however far the height has drifted.
bool Slam::verify(int from, int to, Loop* out) const {
  Pose guess;
  Cloud tgt, src, tgt_e, src_e;
  {
    std::lock_guard<std::mutex> l(m_);
    const int n = int(kfs_.size());
    const Pose Fi = kfs_[from].odom.inv();
    for (int k = std::max(0, from - P_.loop_submap); k <= std::min(n - 1, from + P_.loop_submap); ++k) {
      const Pose rel = Fi * kfs_[k].odom;
      for (const V3f& p : kfs_[k].cloud) if (p.squaredNorm() < 3600) tgt.push_back((rel * p.cast<double>()).cast<float>());
      for (const V3f& p : kfs_[k].edges) tgt_e.push_back((rel * p.cast<double>()).cast<float>());
    }
    const Pose Ti = kfs_[to].odom.inv();
    for (int k = std::max(0, to - 6); k <= std::min(n - 1, to + 6); k += 2) {
      const Pose rel = Ti * kfs_[k].odom;
      for (const V3f& p : kfs_[k].cloud) if (p.squaredNorm() < 1600) src.push_back((rel * p.cast<double>()).cast<float>());
      for (const V3f& p : kfs_[k].edges) src_e.push_back((rel * p.cast<double>()).cast<float>());
    }
    guess = kfs_[from].opt.inv() * kfs_[to].opt;
  }
  src = voxelDown(src, 0.4);
  src_e = voxelDown(src_e, 0.15);
  LocalMap map(0.5, 0.12), emap(0.5, 0.08);
  for (const V3f& p : tgt) map.insert(p, 0);
  for (const V3f& p : tgt_e) emap.insert(p, 0);

  // Structure clouds: keep what stands well above the LiDAR's own ground.
  auto tall = [](const Cloud& c) { Cloud o; for (const V3f& p : c) if (p.z() > 0.0f && p.z() < 8.0f && p.head<2>().squaredNorm() < 1600) o.push_back(p); return o; };
  Cloud ts = voxelDown(tall(src), 0.8);
  if (ts.size() < 60) return false;
  if (ts.size() > 500) { Cloud o; const double step = ts.size() / 500.0; for (double i = 0; i < ts.size(); i += step) o.push_back(ts[size_t(i)]); ts.swap(o); }
  LocalMap occ(0.6, 0.5);
  for (const V3f& p : tall(tgt)) occ.insert(p, 0);

  const V3 fwd = guess.q * V3::UnitX();
  const double yaw0 = std::atan2(fwd.y(), fwd.x());
  const double span = std::min(P_.loop_radius_max, 3.0 + 0.5 * guess.p.head<2>().norm());
  struct Cand { double s, x, y, yaw; };
  std::vector<Cand> cs;
  for (int a = -6; a <= 6; ++a)
    for (double dx = -span; dx <= span; dx += 0.6)
      for (double dy = -span; dy <= span; dy += 0.6) cs.push_back({0, guess.p.x() + dx, guess.p.y() + dy, yaw0 + a * 2.0 * M_PI / 180});
#pragma omp parallel for num_threads(P_.threads) schedule(dynamic, 32)
  for (int i = 0; i < int(cs.size()); ++i) {
    const float c = float(std::cos(cs[i].yaw)), s = float(std::sin(cs[i].yaw)), x = float(cs[i].x), y = float(cs[i].y);
    int hit = 0;
    for (const V3f& p : ts) hit += occ.occupied(V3f(c * p.x() - s * p.y() + x, s * p.x() + c * p.y() + y, p.z()));
    cs[i].s = double(hit) / ts.size();
  }
  std::partial_sort(cs.begin(), cs.begin() + std::min<size_t>(40, cs.size()), cs.end(), [](const Cand& a, const Cand& b) { return a.s > b.s; });

  // Refine the current estimate, which is right unless the drift is large, and a few distinct candidates.
  const std::vector<std::pair<double, double>> stages{{1.0, 0.6}, {0.8, 0.25}, {0.5, 0.1}};
  AlignResult best = align(map, src, emap, src_e, Pose(Quat(Eigen::AngleAxisd(yaw0, V3::UnitZ())), V3(guess.p.x(), guess.p.y(), 0)), V3::UnitZ(), stages, 12, P_.threads);
  std::vector<Cand> tried;
  for (size_t i = 0; i < std::min<size_t>(40, cs.size()) && tried.size() < 3; ++i) {
    bool dup = false;
    for (const Cand& t : tried) dup |= std::hypot(t.x - cs[i].x, t.y - cs[i].y) < 1.5;
    if (dup) continue;
    tried.push_back(cs[i]);
    const Pose g(expQ(V3(0, 0, cs[i].yaw)), V3(cs[i].x, cs[i].y, 0));
    const AlignResult r = align(map, src, emap, src_e, g, V3::UnitZ(), stages, 12, P_.threads);
    if (r.score > best.score) best = r;
  }
  out->from = from;
  out->to = to;
  out->rel = best.T;
  out->inlier = best.inlier;
  out->rmse = best.rmse;
  if (best.agree < P_.loop_min_agree || best.matched < P_.loop_min_overlap * src.size() || best.rmse > P_.loop_max_rmse) return false;
  if (best.min_eig < 0.02) return false;  // one direction is free, e.g. an empty corridor
  // Both stood on the same ground: a large tilt or height difference is a false match.
  const V3 up = best.T.q * V3::UnitZ();
  if (std::acos(std::min(1.0, up.z())) > 12 * M_PI / 180 || std::abs(best.T.p.z()) > 0.25 * best.T.p.head<2>().norm() + 0.5) return false;
  return true;
}

int Slam::search(int i, double radius, bool all, std::vector<Loop>* out) const {
  // Nearest earlier key frame in x, y for every separate earlier pass.
  std::vector<int> cand;
  {
    std::lock_guard<std::mutex> l(m_);
    const KeyFrame& k = kfs_[i];
    int best = -1;
    double bd = 0;
    double last = -1e9;
    for (int j = 0; j < i; ++j) {
      if (k.travel - kfs_[j].travel < P_.loop_min_travel) break;
      const double r = radius > 0 ? radius : std::min(P_.loop_radius_max, P_.loop_radius + P_.loop_radius_growth * (k.travel - kfs_[j].travel));
      const double d = (k.opt.p - kfs_[j].opt.p).head<2>().norm();
      if (d > r) continue;
      if (best >= 0 && kfs_[j].travel - last > 25) { cand.push_back(best); best = -1; }
      if (best < 0 || d < bd) { best = j; bd = d; }
      last = kfs_[j].travel;
    }
    if (best >= 0) cand.push_back(best);
  }
  if (!all && cand.size() > 2) cand.erase(cand.begin() + 1, cand.end() - 1);
  int n = 0;
  for (int j : cand) {
    Loop lp;
    if (verify(j, i, &lp)) { out->push_back(lp); ++n; }
  }
  return n;
}

int Slam::closeLoops(const std::atomic<bool>* stop) {
  if (!P_.loop) return 0;
  int found = 0;
  while (!(stop && *stop)) {
    int i;
    {
      std::lock_guard<std::mutex> l(m_);
      // A few later key frames are needed to build the source sub-map.
      if (loop_next_ + 6 >= int(kfs_.size())) break;
      i = loop_next_++;
      if (kfs_[i].travel - loop_last_travel_ < P_.loop_every) continue;
      loop_last_travel_ = kfs_[i].travel;
    }
    std::vector<Loop> l;
    if (search(i, 0, false, &l) == 0) continue;
    { std::lock_guard<std::mutex> g(m_); loops_.insert(loops_.end(), l.begin(), l.end()); }
    found += int(l.size());
    optimise();
  }
  return found;
}

int Slam::refineLoops(double radius) {
  int n = size();
  std::vector<Loop> all;
  double last = -1e9;
  for (int i = 0; i < n; ++i) {
    { std::lock_guard<std::mutex> l(m_); if (kfs_[i].travel - last < P_.loop_every) continue; last = kfs_[i].travel; }
    search(i, radius, true, &all);
  }
  if (all.empty()) return 0;
  { std::lock_guard<std::mutex> l(m_); loops_ = all; }
  optimise();
  return int(all.size());
}

// ------------------------------------------------------------------ pose graph
namespace {
struct Between {
  Quat q;
  V3 t;
  double wr, wt;
  template <typename T>
  bool operator()(const T* qa_, const T* pa_, const T* qb_, const T* pb_, T* r_) const {
    Eigen::Map<const Eigen::Quaternion<T>> qa(qa_), qb(qb_);
    Eigen::Map<const Eigen::Matrix<T, 3, 1>> pa(pa_), pb(pb_);
    Eigen::Map<Eigen::Matrix<T, 6, 1>> r(r_);
    const Eigen::Quaternion<T> qai = qa.conjugate();
    r.template head<3>() = T(wt) * (qai * (pb - pa) - t.cast<T>());
    const Eigen::Quaternion<T> dq = q.conjugate().cast<T>() * (qai * qb);
    const T s = dq.w() < T(0) ? T(-2) : T(2);
    r.template tail<3>() = T(wr) * s * dq.vec();
    return true;
  }
  static ceres::CostFunction* make(const Pose& m, double st, double sr) {
    return new ceres::AutoDiffCostFunction<Between, 6, 4, 3, 4, 3>(new Between{m.q, m.p, 1 / sr, 1 / st});
  }
};
}  // namespace

void Slam::optimise() {
  std::vector<Pose> odo, est;
  std::vector<double> tr;
  std::vector<Loop> lp;
  {
    std::lock_guard<std::mutex> l(m_);
    for (const auto& k : kfs_) { odo.push_back(k.odom); est.push_back(k.opt); tr.push_back(k.travel); }
    lp = loops_;
  }
  const int n = int(odo.size());
  if (n < 2) return;
  const double d2r = M_PI / 180;
  for (int round = 0; round < 3; ++round) {
    ceres::Problem prob;
    auto* qp = new ceres::EigenQuaternionParameterization;
    for (int i = 0; i < n; ++i) { prob.AddParameterBlock(est[i].q.coeffs().data(), 4, qp); prob.AddParameterBlock(est[i].p.data(), 3); }
    prob.SetParameterBlockConstant(est[0].q.coeffs().data());
    prob.SetParameterBlockConstant(est[0].p.data());
    for (int i = 0; i + 1 < n; ++i)
      prob.AddResidualBlock(Between::make(odo[i].inv() * odo[i + 1], P_.odom_sigma_t, P_.odom_sigma_r_deg * d2r), nullptr,
                            est[i].q.coeffs().data(), est[i].p.data(), est[i + 1].q.coeffs().data(), est[i + 1].p.data());
    for (const Loop& l : lp)
      if (l.active)
        prob.AddResidualBlock(Between::make(l.rel, P_.loop_sigma_t, P_.loop_sigma_r_deg * d2r), new ceres::CauchyLoss(2.0),
                              est[l.from].q.coeffs().data(), est[l.from].p.data(), est[l.to].q.coeffs().data(), est[l.to].p.data());
    ceres::Solver::Options o;
    o.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
    o.max_num_iterations = 60;
    o.num_threads = P_.threads;
    ceres::Solver::Summary s;
    ceres::Solve(o, &prob, &s);
    for (auto& e : est) e.q.normalize();
    // Drop loops the rest of the graph contradicts, then solve once more.
    int off = 0;
    for (Loop& l : lp) {
      const Pose e = l.rel.inv() * (est[l.from].inv() * est[l.to]);
      const bool ok = e.p.norm() < 0.6 && logQ(e.q).norm() < 2.0 * d2r;
      off += ok != l.active;
      l.active = ok;
    }
    if (!off) break;
  }
  std::lock_guard<std::mutex> l(m_);
  for (int i = 0; i < n; ++i) kfs_[i].opt = est[i];
  ++version_;
  corr_ = est[n - 1] * odo[n - 1].inv();
  for (size_t i = n; i < kfs_.size(); ++i) kfs_[i].opt = corr_ * kfs_[i].odom;
  for (size_t i = 0; i < lp.size() && i < loops_.size(); ++i) loops_[i].active = lp[i].active;
}

// ------------------------------------------------------------------ output
namespace {
struct U64Hash { size_t operator()(uint64_t k) const { k *= 0x9E3779B97F4A7C15ull; return size_t(k ^ (k >> 32)); } };
}  // namespace
Cloud Slam::buildMap(double voxel, int min_hits, bool optimised) const {
  // Points are averaged per voxel. Whether something stood still is judged on cells three
  // times as large, otherwise thinly scanned walls would vanish together with the walkers.
  auto pack = [](const V3f& x, float inv) {
    return (uint64_t(int(std::floor(x.x() * inv)) + (1 << 20)) << 42) | (uint64_t(int(std::floor(x.y() * inv)) + (1 << 20)) << 21) | uint64_t(int(std::floor(x.z() * inv)) + (1 << 20));
  };
  const int n = size();
  const float inv = float(1.0 / voxel), cinv = float(1.0 / (3.0 * voxel));
  constexpr int kPart = 64;  // independent partitions, one hash table each
  auto mix = [](uint64_t k) { k *= 0x9E3779B97F4A7C15ull; return k ^ (k >> 32); };
  struct Raw { V3f p; int kf; };
  std::vector<std::vector<Raw>> part(kPart);
  for (int i = 0; i < n; ++i) {
    KeyFrame k;
    if (!keyframe(i, &k)) break;
    const Pose T = optimised ? k.opt : k.odom;
    const Eigen::Matrix3f R = T.q.toRotationMatrix().cast<float>();
    const V3f t = T.p.cast<float>();
    for (const V3f& p : k.cloud) {
      const V3f x = R * p + t;
      part[(mix(pack(x, cinv)) >> 20) % kPart].push_back({x, i});
    }
  }
  std::vector<Cloud> res(kPart);
#pragma omp parallel for schedule(dynamic, 1) num_threads(P_.threads)
  for (int a = 0; a < kPart; ++a) {
    struct Hit { int last, n; };
    std::unordered_map<uint64_t, Hit, U64Hash> hits;
    hits.reserve(part[a].size() / 8);
    for (const Raw& r : part[a]) {
      Hit& h = hits.emplace(pack(r.p, cinv), Hit{-1, 0}).first->second;
      if (h.last != r.kf) { h.last = r.kf; ++h.n; }
    }
    struct Acc { V3f s; int n; };
    std::unordered_map<uint64_t, Acc, U64Hash> acc;
    acc.reserve(part[a].size() / 3);
    for (const Raw& r : part[a]) {
      if (hits.find(pack(r.p, cinv))->second.n < min_hits) continue;
      Acc& v = acc.emplace(pack(r.p, inv), Acc{V3f::Zero(), 0}).first->second;
      v.s += r.p;
      ++v.n;
    }
    for (const auto& v : acc) res[a].push_back(v.second.s / float(v.second.n));
    std::vector<Raw>().swap(part[a]);
  }
  Cloud out;
  for (const Cloud& r : res) out.insert(out.end(), r.begin(), r.end());
  return out;
}

bool writePly(const std::string& file, const Cloud& c) {
  const std::string tmp = file + ".part";
  FILE* f = std::fopen(tmp.c_str(), "wb");
  if (!f) return false;
  std::fprintf(f, "ply\nformat binary_little_endian 1.0\nelement vertex %zu\nproperty float x\nproperty float y\nproperty float z\nend_header\n", c.size());
  const bool ok = std::fwrite(c.data(), sizeof(V3f), c.size(), f) == c.size();
  return (std::fclose(f) == 0) && ok && std::rename(tmp.c_str(), file.c_str()) == 0;
}

}  // namespace helios
