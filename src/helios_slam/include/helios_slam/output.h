// Saving a finished map: pointcloud.ply + map_2D.pgm/.yaml + trajectory.csv + loops.csv. Never overwrites.
#pragma once
#include <sys/stat.h>
#include <unistd.h>

#include <cstdio>
#include <ctime>
#include <string>

#include "helios_slam/core.h"
#include "helios_slam/map2d.h"

namespace helios {

inline std::string newRunDir(const std::string& base) {
  char b[64];
  const std::time_t t = std::time(nullptr);
  std::strftime(b, sizeof b, "helios_%Y%m%d_%H%M%S", std::localtime(&t));
  std::string d = base + "/" + b;
  for (int i = 2; ::mkdir(d.c_str(), 0775) != 0; ++i) {
    if (errno != EEXIST || i > 99) return "";
    d = base + "/" + b + "_" + std::to_string(i);
  }
  return d;
}

// The 3D map is written first: it must survive even if the program is killed while saving.
// map_2d_ok tells whether the 2D map was written too.
inline bool saveRun(const Slam& s, const std::string& dir, double voxel, int min_hits, const Map2DParams& p2, size_t* points, bool* map_2d_ok) {
  *map_2d_ok = false;
  const Cloud c = s.buildMap(voxel, min_hits);
  *points = c.size();
  if (c.empty()) { ::rmdir(dir.c_str()); return false; }  // the robot has hardly moved yet: *points is 0
  if (!writePly(dir + "/pointcloud.ply", c)) return false;
  FILE* f = std::fopen((dir + "/trajectory.csv").c_str(), "w");
  if (!f) return false;
  std::fprintf(f, "# time,x,y,z,qx,qy,qz,qw\n");
  for (const auto& p : s.path(true))
    std::fprintf(f, "%.6f,%.4f,%.4f,%.4f,%.7f,%.7f,%.7f,%.7f\n", p.first, p.second.p.x(), p.second.p.y(), p.second.p.z(),
                 p.second.q.x(), p.second.q.y(), p.second.q.z(), p.second.q.w());
  std::fclose(f);
  f = std::fopen((dir + "/loops.csv").c_str(), "w");
  if (!f) return false;
  std::fprintf(f, "# from_keyframe,to_keyframe,inlier,rmse_m,used\n");
  for (const auto& l : s.loops()) std::fprintf(f, "%d,%d,%.3f,%.4f,%d\n", l.from, l.to, l.inlier, l.rmse, int(l.active));
  std::fclose(f);
  std::vector<Pose> path;
  for (const auto& p : s.path(true)) path.push_back(p.second);
  const Map2D flat = projectMap(c, path, p2);
  *map_2d_ok = writeMap2D(dir, flat);
  if (*map_2d_ok) writeRoad(dir, flat);  // optional: without it the route planner knows walls only
  return true;
}

// <save_dir>/latest -> the run just saved. map_localization_observe.launch takes its map from there.
// Replaced in one step, and only if it is a link: a real file or folder of that name is left alone.
inline bool linkLatest(const std::string& dir) {
  const size_t k = dir.rfind('/');
  if (k == std::string::npos) return false;
  const std::string link = dir.substr(0, k) + "/latest", next = link + ".new";
  struct stat st;
  if (::lstat(link.c_str(), &st) == 0 && !S_ISLNK(st.st_mode)) return false;
  ::unlink(next.c_str());
  return ::symlink(dir.substr(k + 1).c_str(), next.c_str()) == 0 && std::rename(next.c_str(), link.c_str()) == 0;
}

}  // namespace helios
