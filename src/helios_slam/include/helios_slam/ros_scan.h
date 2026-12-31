// sensor_msgs/PointCloud2 -> scan with per-point time. Shared by the node and the bag tool.
#pragma once
#include <sensor_msgs/PointCloud2.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

#include "helios_slam/core.h"

namespace helios {

struct ScanFilter {
  double min_range = 1.2;
  double angle_min_deg = -160, angle_max_deg = 160;  // 0 = +X (front), +90 = left
  std::vector<double> ring_offset_deg;               // see config/helios32.yaml
  double scan_period = 0.05;                         // only used when there is no timestamp field
};

inline bool convertScan(const sensor_msgs::PointCloud2& m, const ScanFilter& f, std::vector<ScanPoint>* out) {
  int ox = -1, oy = -1, oz = -1, ot = -1, oring = -1;
  uint8_t tt = 0, tr = 0;
  for (const auto& x : m.fields) {
    if (x.name == "x") ox = x.offset;
    if (x.name == "y") oy = x.offset;
    if (x.name == "z") oz = x.offset;
    if (x.name == "ring") { oring = x.offset; tr = x.datatype; }
    if (x.name == "timestamp" || x.name == "time" || x.name == "t") { ot = x.offset; tt = x.datatype; }
  }
  if (ox < 0 || oy < 0 || oz < 0) return false;
  const double stamp = m.header.stamp.toSec();
  const size_t n = size_t(m.width) * m.height;
  if (m.data.size() < n * m.point_step) return false;
  out->clear();
  out->reserve(n);
  const bool full = f.angle_max_deg - f.angle_min_deg >= 360.0;
  for (size_t i = 0; i < n; ++i) {
    const uint8_t* d = &m.data[i * m.point_step];
    ScanPoint p;
    std::memcpy(&p.p.x(), d + ox, 4);
    std::memcpy(&p.p.y(), d + oy, 4);
    std::memcpy(&p.p.z(), d + oz, 4);
    if (!std::isfinite(p.p.x()) || !std::isfinite(p.p.y()) || !std::isfinite(p.p.z())) continue;
    if (p.p.squaredNorm() < f.min_range * f.min_range) continue;
    const double az = std::atan2(p.p.y(), p.p.x()) * 180.0 / M_PI;
    if (oring >= 0) { uint16_t v = d[oring]; if (tr == sensor_msgs::PointField::UINT16) std::memcpy(&v, d + oring, 2); p.ring = uint8_t(std::min<int>(v, 255)); }
    double t = 0;
    if (ot >= 0 && tt == sensor_msgs::PointField::FLOAT64) { double v; std::memcpy(&v, d + ot, 8); t = v > 1e6 ? v - stamp : v; }
    else if (ot >= 0 && tt == sensor_msgs::PointField::FLOAT32) { float v; std::memcpy(&v, d + ot, 4); t = v; }
    else t = f.scan_period * (az <= 0 ? -az : 360.0 - az) / 360.0;  // the Helios turns clockwise from +X
    if (!(std::abs(t) < 0.3)) t = 0;  // broken clock: no motion compensation is better than a wrong one
    p.t = float(t);
    out->push_back(p);
  }
  if (oring >= 0) { correctRings(out, f.ring_offset_deg); markEdges(out); }
  // The sector behind the robot still helps to follow the motion, above all when reversing.
  if (!full)
    for (ScanPoint& p : *out) {
      const double az = std::atan2(p.p.y(), p.p.x()) * 180.0 / M_PI;
      p.keep = az >= f.angle_min_deg && az <= f.angle_max_deg;
    }
  return true;
}

}  // namespace helios
