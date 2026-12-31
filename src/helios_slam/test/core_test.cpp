#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>

#include "helios_slam/core.h"
#include "helios_slam/output.h"
#include "helios_slam/simulator.h"

using namespace helios;

namespace {
// Way-points (x, y, yaw) driven at constant speed / turn rate.
struct Drive {
  struct Seg { double t0, t1; double x0, y0, a0, x1, y1, a1; };
  std::vector<Seg> s;
  double t = 0, x, y, a;
  Drive(double x_, double y_, double a_) : x(x_), y(y_), a(a_) {}
  Drive& wait(double d) { s.push_back({t, t + d, x, y, a, x, y, a}); t += d; return *this; }
  Drive& go(double d, double v = 1.8) { const double n = std::abs(d) / v; s.push_back({t, t + n, x, y, a, x + d * std::cos(a), y + d * std::sin(a), a}); x = s.back().x1; y = s.back().y1; t += n; return *this; }
  Drive& turn(double deg, double rate = 45) { const double n = std::abs(deg) / rate; s.push_back({t, t + n, x, y, a, x, y, a + deg * M_PI / 180}); a = s.back().a1; t += n; return *this; }
  Pose at(const Simulator& w, double q) const {
    for (const Seg& g : s) if (q <= g.t1 || &g == &s.back()) { const double k = std::min(1.0, std::max(0.0, (q - g.t0) / std::max(1e-9, g.t1 - g.t0))); return w.onGround(g.x0 + k * (g.x1 - g.x0), g.y0 + k * (g.y1 - g.y0), g.a0 + k * (g.a1 - g.a0)); }
    return Pose();
  }
};
struct Err { double end_t, end_r_deg, max_t, max_z; int lost; };
Err run(Slam& s, const Drive& d, double step) {
  Simulator w;
  auto truth = [&](double t) { return d.at(w, t); };
  const Pose T0i = truth(0).inv();
  Err e{0, 0, 0, 0, 0};
  for (double t = 0; t < d.t; t += step) {
    const FrameInfo r = s.addScan(100 + t, w.scan(truth, t, 0.05, 450));
    e.lost += !r.ok;
    if (r.keyframe) s.closeLoops();
    const Pose D = (T0i * truth(t)).inv() * s.globalPose();
    e.end_t = D.p.norm();
    e.end_r_deg = logQ(D.q).norm() * 180 / M_PI;
    e.max_t = std::max(e.max_t, e.end_t);
    e.max_z = std::max(e.max_z, std::abs((T0i * truth(t)).p.z() - s.globalPose().p.z()));
  }
  std::printf("travel %.0f m: end %.3f m %.2f deg, worst %.3f m, worst height %.3f m, lost %d, loops %zu\n", s.travel(), e.end_t, e.end_r_deg, e.max_t, e.max_z, e.lost, s.loops().size());
  return e;
}
}  // namespace

TEST(Math, ExpLogRoundTrip) {
  for (const V3& w : {V3(0, 0, 0), V3(1e-7, 0, 0), V3(0.3, -0.2, 1.1), V3(0, 0, 3.0)}) EXPECT_LT((logQ(expQ(w)) - w).norm(), 1e-9);
}

TEST(LocalMap, NearestMatchesBruteForce) {
  std::mt19937 g(3);
  std::uniform_real_distribution<float> u(-4, 4);
  LocalMap m(0.5, 0.0);
  Cloud pts;
  for (int i = 0; i < 1500; ++i) { V3f p(u(g), u(g), 0.2f * u(g)); pts.push_back(p); m.insert(p, 0); }
  int checked = 0;
  for (int i = 0; i < 200; ++i) {
    const V3f q(u(g), u(g), 0.2f * u(g));
    V3f out[5];
    const int n = m.knn(q, 0.25f, 5, out);
    std::vector<float> d;
    for (const V3f& p : pts) if ((p - q).squaredNorm() <= 0.25f) d.push_back((p - q).squaredNorm());
    std::sort(d.begin(), d.end());
    if (d.size() < 5) continue;
    ASSERT_EQ(n, 5);
    for (int k = 0; k < 5; ++k) EXPECT_NEAR((out[k] - q).squaredNorm(), d[k], 1e-5);
    ++checked;
  }
  EXPECT_GT(checked, 50);
}

TEST(LocalMap, EvictKeepsOnlyRecent) {
  LocalMap m(0.5, 0.1);
  m.insert(V3f(0, 0, 0), 0);
  m.insert(V3f(-9, 4, 1), 50);
  m.evict(25);
  V3f o[1];
  EXPECT_EQ(m.knn(V3f(0, 0, 0), 0.1f, 1, o), 0);
  EXPECT_EQ(m.knn(V3f(-9, 4, 1), 0.1f, 1, o), 1);
}

// A ring error like the one measured on the robot bends the map; the correction must undo it.
TEST(Slam, RingCorrectionKeepsLongRoadLevel) {
  std::vector<double> err(32, 0.0), minus(32, 0.0);
  for (int r = 16; r < 32; ++r) { err[r] = 0.2; minus[r] = -0.2; }
  Simulator w;
  Drive d(-10, 0, 0);
  d.wait(0.3).go(48, 2.5);
  double height[2];
  for (int fix = 0; fix < 2; ++fix) {
    Params p;
    p.loop = false;
    Slam s(p);
    for (double t = 0; t < d.t; t += 0.1) {
      auto c = w.scan([&](double q) { return d.at(w, q); }, t, 0.05, 450);
      correctRings(&c, minus);           // the sensor reports rings 16+ too high
      if (fix) correctRings(&c, err);
      markEdges(&c);
      s.addScan(100 + t, c);
    }
    height[fix] = std::abs(s.odomPose().p.z());
  }
  std::printf("height error after 48 m: %.3f m raw, %.3f m corrected\n", height[0], height[1]);
  EXPECT_LT(height[1], 0.05);
  EXPECT_GT(height[0], 2 * height[1]);
}

// The failure seen on the robot: up a hill, turn round, back down the same road, several turns.
TEST(Slam, HillUpAndDownWithTurns) {
  Params p;
  Slam s(p);
  Drive d(-10, 0, 0);
  d.wait(0.5).turn(60).turn(-120).turn(60).go(25).turn(90).turn(-90).go(105, 2.5).turn(180).go(105, 2.5).turn(-90).turn(90).go(25);
  const Err e = run(s, d, 0.1);
  EXPECT_EQ(e.lost, 0);
  EXPECT_LT(e.max_z, 0.5);
  EXPECT_LT(e.max_t, 0.8);
  EXPECT_LT(e.end_t, 0.25);
  EXPECT_LT(e.end_r_deg, 0.6);
  int used = 0;
  for (const Loop& l : s.loops()) used += l.active;
  EXPECT_GT(used, 5);
}

// Motion compensation must help while turning, not only do no harm.
TEST(Slam, DeskewHelpsInFastTurns) {
  Drive d(-10, 0, 0);
  // 45 deg/s; the fastest turn measured on the robot was 28 deg/s.
  d.wait(0.3).turn(180).turn(-180).go(6).turn(120).turn(-120);
  double err[2];
  for (int k = 0; k < 2; ++k) {
    Params p;
    p.deskew = k;
    p.loop = false;
    Slam s(p);
    const Err e = run(s, d, 0.05);
    err[k] = e.max_t;
    EXPECT_EQ(e.lost, 0);
    if (k == 1) { EXPECT_LT(e.end_t, 0.05); }
  }
  // The simulated robot changes from driving to turning in zero time, which costs a few
  // centimetres for about 0.2 s. A real robot cannot do that; it only has to stay bounded.
  EXPECT_LT(err[1], 0.20);
  EXPECT_LT(err[1], err[0]);
}

// The robot stops dead in the middle of a turn while scans are being dropped (0.8 s apart).
TEST(Slam, SuddenStopWithSparseScans) {
  Params p;
  p.loop = false;
  Slam s(p);
  Drive d(-10, 0, 0);
  d.wait(0.5).go(10).turn(60, 12).wait(12);
  const Err e = run(s, d, 0.8);
  EXPECT_EQ(e.lost, 0);
  EXPECT_LT(e.end_t, 0.15);
  EXPECT_LT(e.end_r_deg, 0.6);
}

// Two places that look alike but are different must not be joined.
TEST(Slam, NoLoopWithoutRevisit) {
  Params p;
  Slam s(p);
  Drive d(-20, 0, 0);
  d.wait(0.5).go(150, 3.0);
  run(s, d, 0.1);
  EXPECT_TRUE(s.loops().empty());
}

TEST(Output, PlyRoundTripAndNoOverwrite) {
  const std::string a = newRunDir("/tmp"), b = newRunDir("/tmp");
  ASSERT_FALSE(a.empty());
  EXPECT_NE(a, b);
  ASSERT_TRUE(writePly(a + "/pointcloud.ply", {V3f(1, 2, 3), V3f(4, 5, 6)}));
  std::ifstream f(a + "/pointcloud.ply", std::ios::binary);
  std::string h, line;
  while (std::getline(f, line) && line != "end_header") h += line + "\n";
  EXPECT_NE(h.find("element vertex 2"), std::string::npos);
  float v[6];
  f.read(reinterpret_cast<char*>(v), sizeof v);
  EXPECT_FLOAT_EQ(v[5], 6);
  std::remove((a + "/pointcloud.ply").c_str());
  ::rmdir(a.c_str());
  ::rmdir(b.c_str());
}

TEST(Output, LatestFollowsTheNewestRunAndSparesARealFolder) {
  char t[] = "/tmp/helios_test_XXXXXX";
  const std::string base = ::mkdtemp(t), link = base + "/latest";
  const auto target = [&] { char b[256]; const ssize_t n = ::readlink(link.c_str(), b, sizeof b); return std::string(b, n > 0 ? n : 0); };
  const std::string a = newRunDir(base), b = newRunDir(base);
  EXPECT_TRUE(linkLatest(a));
  EXPECT_EQ(base + "/" + target(), a);
  EXPECT_TRUE(linkLatest(b));
  EXPECT_EQ(base + "/" + target(), b);
  ::unlink(link.c_str());
  ASSERT_EQ(::mkdir(link.c_str(), 0775), 0);  // made by hand
  EXPECT_FALSE(linkLatest(a));
  EXPECT_EQ(::rmdir(link.c_str()), 0);
  ::rmdir(a.c_str());
  ::rmdir(b.c_str());
  EXPECT_EQ(::rmdir(base.c_str()), 0);
}

namespace {
// A 2D map made from a drive up a slope: the road must be free all the way, walls and trees must not.
struct SlopeMap { Simulator w; Map2D m; Pose T0; };
SlopeMap slopeMap() {
  SlopeMap r;
  Drive d(-10, 0, 0);
  d.wait(0.2).go(100, 3.0);
  auto truth = [&](double t) { return d.at(r.w, t); };
  r.T0 = truth(0);
  Cloud c;
  std::vector<Pose> path;
  for (double t = 0; t < d.t; t += 0.25) {
    const Pose P = r.T0.inv() * truth(t);
    path.push_back(P);
    for (const ScanPoint& p : r.w.scan([&](double) { return truth(t); }, t, 0.05, 900)) c.push_back((P * p.p.cast<double>()).cast<float>());
  }
  r.m = projectMap(voxelDown(c, 0.1), path, Map2DParams());
  return r;
}
}  // namespace

TEST(Map2D, SlopeIsFreeWallsAndTreesAreNot) {
  const SlopeMap r = slopeMap();
  ASSERT_FALSE(r.m.v.empty());
  // Simulator coordinates -> map: the drive starts at (-10, 0) heading +x.
  auto at = [&](double x, double y) { return int(r.m.at(x + 10, y)); };
  int road = 0, blocked = 0;
  for (double x = -9; x < 88; x += 0.5) for (double y = -3; y <= 3; y += 0.5) { ++road; blocked += at(x, y) != Map2D::kFree; }
  EXPECT_EQ(blocked, 0) << "of " << road << " road cells";
  auto wallNear = [&](double x, double y, double rad) { for (double a = -rad; a <= rad; a += 0.1) for (double b = -rad; b <= rad; b += 0.1) if (at(x + a, y + b) == Map2D::kObstacle) return true; return false; };
  int seen = 0;
  for (double x = 6; x < 25; x += 1) seen += wallNear(x, 13, 0.3);  // building front, y = 13
  EXPECT_GE(seen, 17);
  EXPECT_NE(at(15, 18), int(Map2D::kFree));  // inside the building
  int trees = 0, all = 0;
  for (const auto& t : r.w.trees) if (t.x > -5 && t.x < 85) { ++all; trees += wallNear(t.x, t.y, 0.4); }
  EXPECT_GE(trees, all - 1) << "of " << all;
}

// 7 m of road between two kerbs of 15 cm, climbing 8 % and falling 2 % to one side.
TEST(Map2D, RoadEndsAtTheKerbsNotOnASlope) {
  std::mt19937 rng(5);
  std::normal_distribution<double> noise(0, 0.01);
  Cloud c;
  std::vector<Pose> path;
  for (double x = -12; x < 42; x += 0.1)
    for (double y = -9; y < 9; y += 0.1)
      c.push_back(Eigen::Vector3f(x, y, 0.08*x + 0.02*y - 1.2 + (std::fabs(y) > 3.5 ? 0.15 : 0.0) + noise(rng)));
  for (double x = 0; x <= 30; x += 0.5) {
    Pose p;
    p.p = Eigen::Vector3d(x, 0, 0.08*x);
    path.push_back(p);
  }
  const Map2D m = projectMap(c, path, Map2DParams());
  ASSERT_EQ(m.v.size(), m.road.size());
  int lost = 0, leaked = 0, on = 0, off = 0;
  for (double x = 1; x < 29; x += 0.2)
    for (double y = -6; y <= 6; y += 0.2) {
      const int col = int((x - m.origin_x)/m.resolution), row = int((y - m.origin_y)/m.resolution);
      const bool road = m.road[row*m.width + col];
      EXPECT_EQ(int(m.at(x, y)), int(Map2D::kFree));   // a kerb is no wall
      if (std::fabs(y) < 2.9) { ++on; lost += !road; }   // the step takes up 0.5 m
      if (std::fabs(y) > 4.0) { ++off; leaked += road; }
    }
  EXPECT_EQ(lost, 0) << "of " << on;
  EXPECT_EQ(leaked, 0) << "of " << off;
}

TEST(Map2D, FileMatchesMapServerFormat) {
  Map2D m;
  m.width = 3; m.height = 2; m.resolution = 0.2; m.origin_x = -1.4; m.origin_y = 2.6;
  m.v = {0, 205, 254, 254, 254, 0};  // lowest y first
  const std::string d = newRunDir("/tmp");
  ASSERT_TRUE(writeMap2D(d, m));
  std::ifstream f(d + "/map_2D.pgm", std::ios::binary);
  const std::string s((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  EXPECT_EQ(s, std::string("P5\n3 2\n255\n") + std::string("\xFE\xFE\x00\x00\xCD\xFE", 6));  // top row first
  std::ifstream y(d + "/map_2D.yaml");
  const std::string t((std::istreambuf_iterator<char>(y)), std::istreambuf_iterator<char>());
  EXPECT_NE(t.find("origin: [-1.400, 2.600, 0.0]"), std::string::npos);
  EXPECT_FALSE(writeMap2D(d, Map2D()));
  std::remove((d + "/map_2D.pgm").c_str());
  std::remove((d + "/map_2D.yaml").c_str());
  ::rmdir(d.c_str());
}

// Reversing through a door and down a ramp: the change of slope must not be missed.
TEST(Slam, ReversingDownARampKeepsTheHeight) {
  Params p;
  p.loop = false;
  Slam s(p);
  Drive d(52, 0, 0);
  d.wait(0.5).go(-32, 1.0);
  const Err e = run(s, d, 0.1);
  EXPECT_EQ(e.lost, 0);
  EXPECT_LT(e.max_z, 0.15);
  EXPECT_LT(e.end_t, 0.25);
}

int main(int argc, char** argv) { ::testing::InitGoogleTest(&argc, argv); return RUN_ALL_TESTS(); }
