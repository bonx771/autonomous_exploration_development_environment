// helios_slam_road RUN_DIR: makes map_2D_road.pgm (the road surface up to the kerbs) for a map that was saved
// without it, from its pointcloud.ply and trajectory.csv. Every other file stays as it is.
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>

#include "helios_slam/map2d.h"
using namespace helios;

int main(int argc, char** argv) {
  if (argc != 2) { std::printf("usage: helios_slam_road RUN_DIR\n"); return 2; }
  const std::string dir = argv[1];
  std::ifstream ply(dir + "/pointcloud.ply", std::ios::binary);
  std::string line;
  size_t n = 0;
  int properties = 0;
  bool binary = false;
  while (std::getline(ply, line) && line != "end_header") {
    if (line.compare(0, 15, "element vertex ") == 0) n = std::stoul(line.substr(15));
    if (line.compare(0, 15, "property float ") == 0) ++properties;
    if (line == "format binary_little_endian 1.0") binary = true;
  }
  if (!ply || !binary || properties != 3 || n == 0) { std::printf("%s/pointcloud.ply was not saved by helios_slam\n", dir.c_str()); return 1; }
  std::vector<float> raw(3 * n);
  if (!ply.read(reinterpret_cast<char*>(raw.data()), std::streamsize(raw.size() * 4))) { std::printf("pointcloud.ply is cut short\n"); return 1; }
  Cloud map(n);
  for (size_t i = 0; i < n; ++i) map[i] = V3f(raw[3 * i], raw[3 * i + 1], raw[3 * i + 2]);
  std::ifstream csv(dir + "/trajectory.csv");
  std::vector<Pose> path;
  while (std::getline(csv, line)) {
    double t, x, y, z, a, b, c, w;
    if (std::sscanf(line.c_str(), "%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf", &t, &x, &y, &z, &a, &b, &c, &w) != 8) continue;
    Pose p;
    p.p = V3(x, y, z);
    p.q = Eigen::Quaterniond(w, a, b, c).normalized();
    path.push_back(p);
  }
  const Map2D m = projectMap(map, path, Map2DParams());
  // The planner reads both files cell by cell.
  std::ifstream pgm(dir + "/map_2D.pgm", std::ios::binary);
  std::string magic;
  int width = 0, height = 0;
  if (std::getline(pgm, magic)) {
    while (pgm.peek() == '#') std::getline(pgm, line);  // GIMP adds a comment
    pgm >> width >> height;
  }
  if (m.v.empty() || width != m.width || height != m.height) { std::printf("map_2D.pgm is %d x %d, expected %d x %d\n", width, height, m.width, m.height); return 1; }
  if (!writeRoad(dir, m)) { std::printf("cannot write to %s\n", dir.c_str()); return 1; }
  size_t cells = 0;
  for (uint8_t v : m.road) cells += v;
  std::printf("%s/map_2D_road.pgm: %.0f m2 of road\n", dir.c_str(), cells * m.resolution * m.resolution);
  return 0;
}
