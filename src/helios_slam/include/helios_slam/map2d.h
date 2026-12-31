// 2D map for navigation from the finished 3D map: which ground the robot can drive on.
// The ground is followed outwards from the driven path, so slopes stay free and only things
// standing on the ground become obstacles, however high or low the ground is there.
#pragma once
#include <cmath>
#include <string>
#include <vector>

#include "helios_slam/core.h"

namespace helios {

struct Map2DParams {
  double resolution = 0.2;    // [m] per cell
  double min_height = 0.25;   // lower things can be driven over [m]
  double max_height = 1.8;    // higher things hang above the robot, e.g. branches [m]
  double max_slope_deg = 15;  // steeper ground is not followed
  double fill = 0.8;          // unscanned gaps up to this width count as free [m]
  double robot_radius = 0.6;  // where the robot has driven is free [m]
  double kerb_height = 0.08;  // a step this high ends the road [m]
  double kerb_length = 2.0;   // shorter steps are noise [m]
};

struct Map2D {
  enum : uint8_t { kObstacle = 0, kUnknown = 205, kFree = 254 };  // as map_server's trinary mode
  int width = 0, height = 0;
  double resolution = 0, origin_x = 0, origin_y = 0;  // lower left corner, same x/y as the 3D map
  std::vector<uint8_t> v;                             // row 0 has the smallest y
  std::vector<uint8_t> road;                          // same cells, 1: road surface up to the next kerb or wall
  uint8_t at(double x, double y) const {
    const int c = int(std::floor((x - origin_x) / resolution)), r = int(std::floor((y - origin_y) / resolution));
    return c < 0 || r < 0 || c >= width || r >= height ? uint8_t(kUnknown) : v[size_t(r) * width + c];
  }
};

// map: the finished 3D map, path: LiDAR poses in the same frame. Empty result if there is no ground.
Map2D projectMap(const Cloud& map, const std::vector<Pose>& path, const Map2DParams& p);

// Writes map_2D.pgm and map_2D.yaml for map_server.
bool writeMap2D(const std::string& dir, const Map2D& m);

// Writes map_2D_road.pgm for the route planner: white = road, black = everything else. Same size as map_2D.pgm.
bool writeRoad(const std::string& dir, const Map2D& m);

}  // namespace helios
