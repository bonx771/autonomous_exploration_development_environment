// LiDAR SLAM core for a spinning 32-line LiDAR: scan-to-local-map odometry with
// motion compensation, loop closure and pose-graph optimisation. No ROS in here,
// so the offline tool, the tests and the ROS node all run exactly the same code.
#pragma once
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace helios {

using V3 = Eigen::Vector3d;
using V3f = Eigen::Vector3f;
using M3 = Eigen::Matrix3d;
using V6 = Eigen::Matrix<double, 6, 1>;  // (rotation, translation)
using M6 = Eigen::Matrix<double, 6, 6>;
using Quat = Eigen::Quaterniond;

struct Pose {
  Quat q = Quat::Identity();
  V3 p = V3::Zero();
  Pose() {}
  Pose(const Quat& q_, const V3& p_) : q(q_.normalized()), p(p_) {}
  V3 operator*(const V3& x) const { return q * x + p; }
  Pose operator*(const Pose& o) const { return Pose(q * o.q, p + q * o.p); }
  Pose inv() const { return Pose(q.conjugate(), -(q.conjugate() * p)); }
};

Quat expQ(const V3& w);
V3 logQ(const Quat& q);

struct ScanPoint {
  V3f p;             // LiDAR frame
  float t;           // seconds after the scan stamp
  uint8_t ring = 0;  // laser line, 0 = lowest
  uint8_t edge = 0;  // set by markEdges
  uint8_t keep = 1;  // 0: used to follow the motion only, never stored in the map
};
using Cloud = std::vector<V3f>;

// Flags upright edges: trunks, lamp posts, building ends. On a straight road the ground and
// the walls say nothing about progress along the road; these do. An edge needs a real,
// clearly farther return next to it, so the shadows of the robot's own mast do not count,
// and a second edge right above or below it, so ground rings do not count.
void markEdges(std::vector<ScanPoint>* scan);
// Removes a fixed elevation error of each laser line. Even 0.1-0.2 deg makes a flat road look
// slightly hollow, and the map then bends upwards a little with every metre driven.
void correctRings(std::vector<ScanPoint>* scan, const std::vector<double>& offset_deg);

struct Params {
  // front end
  int threads = 4;
  double match_voxel = 0.4;       // scan down-sampling used for matching [m]
  int match_points = 3000;        // upper limit after down-sampling
  double map_voxel = 0.5;         // local-map cell size [m]
  double map_spacing = 0.12;      // minimum distance between points in a cell [m]
  // Scans enter the local map only this far apart. Adding them more often lets the newest scans,
  // which carry the current error, outvote the older map: a change of slope is then missed.
  double map_update_dist = 1.0;   // [m]
  double map_update_angle_deg = 12.0;
  double window_travel = 80.0;    // the local map forgets points older than this travel [m]
  double max_range = 80.0;        // points used for matching [m]
  bool deskew = true;
  // key frames
  double kf_dist = 0.7;           // [m]
  double kf_angle_deg = 12.0;
  double kf_voxel = 0.10;         // resolution stored for the final map [m]
  // loop closure
  bool loop = true;
  double loop_min_travel = 40.0;  // travelled distance before a place counts as a revisit [m]
  double loop_radius = 5.0;       // base search radius (x, y) [m]
  double loop_radius_growth = 0.01;  // added per metre travelled since that place
  double loop_radius_max = 15.0;
  double loop_every = 2.0;        // try a loop every this many metres
  int loop_submap = 12;           // key frames on each side of the candidate
  // Of the points lying on a surface or pole seen in both passes, the share that coincides within
  // 7 cm. Measured on two real drives: at 0.90, 137 of 140 same-place pairs pass; of 600 pairs of
  // different places put on top of each other, the only one above 0.87 (twin buildings) fails.
  double loop_min_agree = 0.90;
  double loop_min_overlap = 0.20;  // share of all points that must lie on such a surface
  double loop_max_rmse = 0.12;    // [m]
  // pose graph, per key frame
  double odom_sigma_t = 0.03;
  double odom_sigma_r_deg = 0.12;
  double loop_sigma_t = 0.08;
  double loop_sigma_r_deg = 0.25;
};

// Grid of points, stored in 4x4x4 blocks so the 27 cells around a query need only a few
// hash look-ups. Each point remembers the travelled distance at insertion.
class LocalMap {
 public:
  static constexpr int kMax = 10;
  struct Cell { int n = 0; float x[kMax], y[kMax], z[kMax], s[kMax]; };
  LocalMap(double cell, double spacing) : inv_(float(1.0 / cell)), spacing2_(float(spacing * spacing)) { rehash(1 << 12); }
  void insert(const V3f& p, float s);
  void evict(float s_min);
  int knn(const V3f& q, float max_d2, int k, V3f* out) const;
  bool occupied(const V3f& q) const;
  size_t cells() const { return cells_.size(); }

 private:
  struct Block { int32_t c[64]; };
  static uint64_t pack(int x, int y, int z) {
    return ((uint64_t(x + (1 << 20)) << 42) | (uint64_t(y + (1 << 20)) << 21) | uint64_t(z + (1 << 20))) + 1;
  }
  static size_t mix(uint64_t k) { k *= 0x9E3779B97F4A7C15ull; return size_t(k ^ (k >> 32)); }
  int find(uint64_t key) const {
    for (size_t i = mix(key) & mask_;; i = (i + 1) & mask_) {
      if (keys_[i] == key) return vals_[i];
      if (keys_[i] == 0) return -1;
    }
  }
  int findOrAdd(uint64_t key);
  void rehash(size_t n);
  float inv_, spacing2_;
  size_t mask_ = 0;
  std::vector<uint64_t> keys_;
  std::vector<int32_t> vals_;
  std::vector<Block> blocks_;
  std::vector<uint64_t> block_key_;
  std::vector<Cell> cells_;
};

struct AlignResult {
  Pose T;
  M6 H = M6::Zero();     // normalised information (per matched point)
  int matched = 0;
  int edges = 0;         // matched upright edges
  double inlier = 0;     // matched with a small residual / all source points
  double rmse = 0;       // of the inliers
  double score = 0;      // share of source points within 7 cm of the map surface
  double agree = 0;      // the same, but only of the points that found a surface
  double min_eig = 0;    // weakest translation direction of H, 0..1/3
  int iterations = 0;
};
// up: "vertical" direction in the map frame, used to accept trunks/poles as line features.
// edge_map / edges constrain only the horizontal position.
AlignResult align(const LocalMap& map, const Cloud& src, const LocalMap& edge_map, const Cloud& edges, const Pose& guess, const V3& up,
                  const std::vector<std::pair<double, double>>& stages /* max distance, kernel */,
                  int iters_per_stage, int threads);

Cloud voxelDown(const Cloud& in, double voxel);

struct KeyFrame {
  double stamp;
  double travel;
  Pose odom;     // smooth, never jumps
  Pose opt;      // after loop closure
  Cloud cloud;   // motion compensated, LiDAR frame
  Cloud edges;
};
struct Loop {
  int from, to;  // key-frame indices, from < to
  Pose rel;      // T_from^-1 * T_to
  double inlier, rmse;
  bool active = true;
};

struct FrameInfo {
  bool ok = true;
  bool keyframe = false;
  double ms = 0;
  double inlier = 0, rmse = 0;
  int iterations = 0;
  bool retried = false;  // other motion hypotheses were tried
};

class Slam {
 public:
  explicit Slam(const Params& p);
  // Front end. Call from one thread.
  FrameInfo addScan(double stamp, const std::vector<ScanPoint>& scan);
  // Back end: look for loops among new key frames and re-optimise when some are found.
  // May run in another thread than addScan. Returns the number of new loops.
  int closeLoops(const std::atomic<bool>* stop = nullptr);
  // Second pass over all key frames with the optimised poses (used when saving / offline).
  int refineLoops(double radius);

  Pose odomPose() const;       // smooth pose
  Pose correction() const;     // global <- smooth frame
  Pose globalPose() const { std::lock_guard<std::mutex> l(m_); return corr_ * pose_; }
  std::vector<KeyFrame> keyframes() const;  // full copy
  std::vector<std::pair<double, Pose>> path(bool optimised) const;
  std::vector<Loop> loops() const;
  Cloud lastScan() const { std::lock_guard<std::mutex> l(m_); return last_scan_; }
  // Global map. min_hits: a spot must be seen by this many key frames (drops moving people).
  Cloud buildMap(double voxel, int min_hits, bool optimised = true) const;
  int size() const { std::lock_guard<std::mutex> l(m_); return int(kfs_.size()); }
  // Increases whenever loop closure moved the key frames.
  int version() const { std::lock_guard<std::mutex> l(m_); return version_; }
  bool keyframe(int i, KeyFrame* k) const { std::lock_guard<std::mutex> l(m_); if (i >= int(kfs_.size())) return false; *k = kfs_[i]; return true; }
  double travel() const { std::lock_guard<std::mutex> l(m_); return kfs_.empty() ? 0 : kfs_.back().travel; }

 private:
  bool verify(int from, int to, Loop* out) const;
  void optimise();
  int search(int i, double radius, bool all, std::vector<Loop>* out) const;

  Params P_;
  mutable std::mutex m_;      // guards kfs_, loops_, corr_, pose_, last_scan_
  LocalMap map_, edge_map_;
  bool first_ = true;
  double last_stamp_ = 0, travel_ = 0, last_insert_travel_ = -1, last_evict_ = 0;
  Pose pose_, last_insert_, corr_;
  V3 w_ = V3::Zero(), v_ = V3::Zero();  // body rates
  Cloud last_scan_;
  double score_avg_ = 0;
  std::vector<KeyFrame> kfs_;
  std::vector<Loop> loops_;
  int loop_next_ = 0, version_ = 0;
  double loop_last_travel_ = -1e9;
};

bool writePly(const std::string& file, const Cloud& c);

}  // namespace helios
