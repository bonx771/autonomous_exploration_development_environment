#pragma once
// Route over the 2D map, reduced to the few waypoints that lead localPlanner
// around the walls. ROS free, so that it can be unit tested; routePlanner.cpp
// connects it to the map topic and to the service.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include <waypoint_mission/mission_core.h>

namespace waypoint_mission {

// Distances are measured from the centre of the robot, half its width is 0.7 m.
struct RouteConfig {
  double min_clearance = 1.0;        // m to walls and unscanned ground, never less
  double preferred_clearance = 3.0;  // m, kept wherever there is room
  // m, of the straight legs. The robot turns off up to one waypoint radius (1 m)
  // before a via point and must still get past the corner of the wall.
  double leg_clearance = 1.8;
  double goal_clearance = 0.75;      // m, a waypoint closer to a wall is refused
  // Around the robot and the waypoints min_clearance drops to the clearance
  // they have themselves. Around the robot unscanned ground is allowed too: the
  // mapping run cannot see the place it started from.
  double end_zone = 3.0;             // m
  double clearance_weight = 6.0;     // how much longer a detour away from a wall may be
  double via_cost = 2.0;             // m of detour that one via point less is worth
};

// Occupancy grid with the distance of every cell to the nearest obstacle.
class RouteMap {
 public:
  // cells: row by row as in nav_msgs/OccupancyGrid, -1 unknown, 0 free, 100 wall.
  RouteMap(int width, int height, double resolution, double origin_x, double origin_y,
           const std::vector<int8_t>& cells)
      : width_(width), height_(height), resolution_(resolution), origin_x_(origin_x), origin_y_(origin_y) {
    std::vector<char> wall(cells.size()), blocked(cells.size());
    for (size_t i = 0; i < cells.size(); ++i) {
      wall[i] = cells[i] >= 50;
      blocked[i] = wall[i] || cells[i] < 0;
    }
    wall_ = distances(wall);
    known_ = distances(blocked);
    for (int r = 0; r < height_; ++r)      // nothing is known outside either
      for (int c = 0; c < width_; ++c) {
        const int border = std::min({r + 1, c + 1, height_ - r, width_ - c});
        known_[index(r, c)] = std::min(known_[index(r, c)], static_cast<float>(border*resolution_));
      }
  }

  int width() const { return width_; }
  int height() const { return height_; }
  double resolution() const { return resolution_; }
  // -1: outside
  int cellAt(double x, double y) const {
    const double c = std::floor((x - origin_x_)/resolution_), r = std::floor((y - origin_y_)/resolution_);
    if (!(c >= 0 && r >= 0 && c < width_ && r < height_)) return -1;
    return index(static_cast<int>(r), static_cast<int>(c));
  }
  double x(int cell) const { return origin_x_ + (cell%width_ + 0.5)*resolution_; }
  double y(int cell) const { return origin_y_ + (cell/width_ + 0.5)*resolution_; }
  double toWall(int cell) const { return wall_[cell]; }           // m
  double toWallOrUnknown(int cell) const { return known_[cell]; }  // m, 0: not free

 private:
  int index(int r, int c) const { return r*width_ + c; }

  // Exact Euclidean distance transform (Felzenszwalb and Huttenlocher), in m.
  std::vector<float> distances(const std::vector<char>& blocked) const {
    const double far = 1e10;
    std::vector<double> d(blocked.size());
    for (size_t i = 0; i < d.size(); ++i) d[i] = blocked[i] ? 0.0 : far;
    const int n = std::max(width_, height_);
    std::vector<double> f(n), z(n + 1);
    std::vector<int> v(n);
    const auto pass = [&](int first, int step, int count) {
      for (int i = 0; i < count; ++i) f[i] = d[first + i*step];
      int k = 0;
      v[0] = 0; z[0] = -1e30; z[1] = 1e30;
      for (int q = 1; q < count; ++q) {
        double s;
        while ((s = ((f[q] + double(q)*q) - (f[v[k]] + double(v[k])*v[k]))/(2.0*(q - v[k]))) <= z[k]) --k;
        v[++k] = q; z[k] = s; z[k + 1] = 1e30;
      }
      k = 0;
      for (int q = 0; q < count; ++q) {
        while (z[k + 1] < q) ++k;
        d[first + q*step] = double(q - v[k])*(q - v[k]) + f[v[k]];
      }
    };
    for (int c = 0; c < width_; ++c) pass(c, width_, height_);
    for (int r = 0; r < height_; ++r) pass(r*width_, 1, width_);
    std::vector<float> out(d.size());
    for (size_t i = 0; i < d.size(); ++i) out[i] = static_cast<float>(std::sqrt(d[i])*resolution_);
    return out;
  }

  int width_, height_;
  double resolution_, origin_x_, origin_y_;
  std::vector<float> wall_, known_;
};

struct Route {
  bool ok = false;
  std::string message;
  int failed_goal = -1;             // index of the goal that cannot be reached
  std::vector<Waypoint> waypoints;  // via points and goals in driving order
};

class RoutePlanner {
 public:
  RoutePlanner(const RouteMap& map, const RouteConfig& config) : map_(map), config_(config) {}

  Route plan(const Waypoint& robot, const std::vector<Waypoint>& goals) const {
    Route route;
    if (goals.empty()) return failed("there is no waypoint", -1);
    const int start = map_.cellAt(robot.x, robot.y);
    if (start < 0) return failed("the robot is outside the 2D map", -1);
    if (map_.toWall(start) <= 0) return failed("the robot stands on a wall of the 2D map, check the localization", -1);
    for (size_t i = 0; i < goals.size(); ++i) {
      const std::string why = goalProblem(goals[i]);
      if (!why.empty()) return failed("WP" + std::to_string(i + 1) + " " + why, static_cast<int>(i));
    }
    double length = 0;
    for (size_t i = 0; i < goals.size(); ++i) {
      const Leg leg(map_, config_, i ? goals[i - 1] : robot, goals[i], i == 0);
      const std::vector<int> path = search(leg);
      if (path.empty())
        return failed("WP" + std::to_string(i + 1) + " cannot be reached: every way there is unscanned or less than " +
                      number(2*config_.min_clearance) + " m wide", static_cast<int>(i));
      length += appendLeg(leg, path, &route.waypoints);
    }
    route.ok = true;
    route.message = "route of " + number(length) + " m with " +
                    std::to_string(route.waypoints.size() - goals.size()) + " via points";
    return route;
  }

 private:
  // One leg between two points that the robot has to visit.
  struct Leg {
    Leg(const RouteMap& m, const RouteConfig& c, const Waypoint& a, const Waypoint& b, bool robot)
        : map(m), config(c), from(a), to(b), from_robot(robot),
          from_limit(std::min(c.min_clearance, m.toWall(m.cellAt(a.x, a.y)))),
          to_limit(std::min(c.min_clearance, m.toWall(m.cellAt(b.x, b.y)))) {}
    bool nearFrom(int cell) const { return near(cell, from); }
    bool nearEnd(int cell) const { return near(cell, from) || near(cell, to); }
    bool allowed(int cell) const {
      const bool a = near(cell, from), b = near(cell, to);
      if (!a && !b) return map.toWallOrUnknown(cell) >= config.min_clearance;
      const double limit = std::min(a ? from_limit : to_limit, b ? to_limit : from_limit);
      return map.toWall(cell) >= limit && ((a && from_robot) || map.toWallOrUnknown(cell) > 0);
    }
    double clearance(int cell) const {
      return from_robot && nearFrom(cell) ? map.toWall(cell) : map.toWallOrUnknown(cell);
    }
    bool near(int cell, const Waypoint& w) const {
      const double dx = map.x(cell) - w.x, dy = map.y(cell) - w.y;
      return dx*dx + dy*dy <= config.end_zone*config.end_zone;
    }
    const RouteMap& map;
    const RouteConfig& config;
    Waypoint from, to;
    bool from_robot;
    double from_limit, to_limit;
  };

  static std::string number(double value) {
    char text[32];
    snprintf(text, sizeof(text), "%.1f", value);
    return text;
  }
  static Route failed(const std::string& message, int goal) {
    Route route;
    route.message = message;
    route.failed_goal = goal;
    return route;
  }

  std::string goalProblem(const Waypoint& w) const {
    const int cell = std::isfinite(w.x) && std::isfinite(w.y) ? map_.cellAt(w.x, w.y) : -1;
    if (cell < 0) return "is outside the 2D map";
    if (map_.toWall(cell) < config_.goal_clearance) {
      char text[96];
      snprintf(text, sizeof(text), "is %.1f m from a wall, the robot needs %.2f m", map_.toWall(cell),
               config_.goal_clearance);
      return text;
    }
    if (map_.toWallOrUnknown(cell) <= 0) return "is on unscanned ground (grey in the 2D map)";
    return "";
  }

  // A*. Cells near a wall cost more, so the route keeps away from walls where
  // there is room and still passes narrow places. Empty: no way.
  std::vector<int> search(const Leg& leg) const {
    const int width = map_.width(), height = map_.height();
    const int start = map_.cellAt(leg.from.x, leg.from.y), goal = map_.cellAt(leg.to.x, leg.to.y);
    std::vector<float> cost(static_cast<size_t>(width)*height, 1e30f);
    std::vector<int> parent(cost.size(), -1);
    std::vector<char> closed(cost.size(), 0);
    const auto heuristic = [&](int cell) { return std::hypot(map_.x(cell) - map_.x(goal), map_.y(cell) - map_.y(goal)); };
    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
    cost[start] = 0;
    open.push({heuristic(start), start});
    while (!open.empty()) {
      const int cell = open.top().second;
      open.pop();
      if (closed[cell]) continue;
      closed[cell] = 1;
      if (cell == goal) break;
      const int r = cell/width, c = cell%width;
      for (int dr = -1; dr <= 1; ++dr)
        for (int dc = -1; dc <= 1; ++dc) {
          if ((!dr && !dc) || r + dr < 0 || c + dc < 0 || r + dr >= height || c + dc >= width) continue;
          const int next = cell + dr*width + dc;
          if (closed[next] || !leg.allowed(next)) continue;
          const double lack = std::max(0.0, 1.0 - leg.clearance(next)/config_.preferred_clearance);
          const double total = cost[cell] + map_.resolution()*(dr && dc ? std::sqrt(2.0) : 1.0)*
                                                (1.0 + config_.clearance_weight*lack*lack);
          if (total >= cost[next]) continue;
          cost[next] = static_cast<float>(total);
          parent[next] = cell;
          open.push({total + heuristic(next), next});
        }
    }
    std::vector<int> path;
    if (!closed[goal]) return path;
    for (int cell = goal; cell >= 0; cell = parent[cell]) path.push_back(cell);
    std::reverse(path.begin(), path.end());
    return path;
  }

  bool straight(const Leg& leg, double ax, double ay, double bx, double by, double clearance) const {
    const int steps = static_cast<int>(std::ceil(std::hypot(bx - ax, by - ay)/(0.5*map_.resolution())));
    for (int i = 0; i <= steps; ++i) {
      const double t = steps ? double(i)/steps : 0.0;
      const int cell = map_.cellAt(ax + t*(bx - ax), ay + t*(by - ay));
      if (cell < 0 || !leg.allowed(cell)) return false;
      if (!leg.nearEnd(cell) && leg.clearance(cell) < clearance) return false;
    }
    return true;
  }

  // Replaces the path by as few straight legs as possible: the shortest chain of
  // path points that see each other. Appends the points after leg.from and
  // returns the length of the chain.
  double appendLeg(const Leg& leg, const std::vector<int>& path, std::vector<Waypoint>* out) const {
    std::vector<size_t> at;             // candidates, about every metre
    const size_t stride = std::max<size_t>(1, static_cast<size_t>(1.0/map_.resolution()));
    for (size_t i = 0; i + 1 < path.size(); i += stride) at.push_back(i);
    at.push_back(path.size() - 1);      // the only one if the path is a single cell
    const size_t n = at.size();
    std::vector<Waypoint> point(n);
    for (size_t i = 0; i < n; ++i) point[i] = {map_.x(path[at[i]]), map_.y(path[at[i]]), 0.0};
    if (n > 1) point.front() = leg.from;
    point.back() = leg.to;

    std::vector<double> best(n, 1e30);
    std::vector<size_t> previous(n, 0);
    best[0] = 0;
    for (size_t i = 0; i + 1 < n; ++i) {
      double room = config_.leg_clearance;  // what the path itself keeps from i to j
      size_t k = at[i];
      for (size_t j = i + 1; j < n; ++j) {
        for (; k <= at[j]; ++k)
          if (!leg.nearEnd(path[k])) room = std::min(room, leg.clearance(path[k]) - map_.resolution());
        const double cost = best[i] + std::hypot(point[j].x - point[i].x, point[j].y - point[i].y) + config_.via_cost;
        if (cost >= best[j]) continue;
        // Neighbours always connect, so that there is always a chain.
        if (j > i + 1 && !straight(leg, point[i].x, point[i].y, point[j].x, point[j].y, room)) continue;
        best[j] = cost;
        previous[j] = i;
      }
    }
    std::vector<size_t> chain;
    for (size_t i = n - 1; i > 0; i = previous[i]) chain.push_back(i);
    std::reverse(chain.begin(), chain.end());
    if (chain.empty()) chain.push_back(n - 1);

    double length = 0;
    Waypoint last = leg.from;
    for (size_t i : chain) {
      Waypoint w = point[i];
      w.via = i != n - 1;
      // The map has no heights. Only for display.
      if (w.via) w.z = leg.from.z + (leg.to.z - leg.from.z)*double(at[i])/double(path.size() - 1);
      length += std::hypot(w.x - last.x, w.y - last.y);
      last = w;
      out->push_back(w);
    }
    out->back() = leg.to;
    out->back().via = false;
    return length;
  }

  const RouteMap& map_;
  RouteConfig config_;
};

}  // namespace waypoint_mission
