#pragma once
// Names and RViz markers for a waypoint list, shared by the mission manager and
// the draft shown by the RViz tool.
#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

#include <geometry_msgs/Point.h>
#include <std_msgs/ColorRGBA.h>
#include <visualization_msgs/MarkerArray.h>

namespace waypoint_mission {

inline std_msgs::ColorRGBA color(float r, float g, float b, float a = 1.0f) {
  std_msgs::ColorRGBA c;
  c.r = r; c.g = g; c.b = b; c.a = a;
  return c;
}
inline std_msgs::ColorRGBA pendingColor() { return color(0.6f, 0.6f, 0.6f); }
inline std_msgs::ColorRGBA activeColor() { return color(0.1f, 0.4f, 1.0f); }
inline std_msgs::ColorRGBA reachedColor() { return color(0.1f, 0.8f, 0.2f); }
inline std_msgs::ColorRGBA faultColor() { return color(1.0f, 0.1f, 0.1f); }

// Clicked waypoints are WP1, WP2, ... whatever the planner adds. WP2.1 is the
// first via point on the way to WP2.
inline std::vector<std::string> waypointNames(const std::vector<uint8_t>& via) {
  std::vector<std::string> names;
  int goal = 1, extra = 0;
  for (const uint8_t v : via) {
    std::string name = "WP" + std::to_string(goal);
    if (v) name += "." + std::to_string(++extra);
    else { ++goal; extra = 0; }
    names.push_back(name);
  }
  return names;
}

// line: drawn through these points. previous: number of waypoints published last time in this namespace. Extra
// labels are deleted one by one, DELETEALL would also remove the markers that
// the other publisher has put on the same topic.
inline visualization_msgs::MarkerArray waypointMarkers(
    const std::string& ns, const std::string& frame, const std::vector<geometry_msgs::Point>& points,
    const std::vector<uint8_t>& via, const std::vector<std_msgs::ColorRGBA>& colors,
    const std::vector<geometry_msgs::Point>& line_points, const std::string& suffix, size_t previous) {
  using visualization_msgs::Marker;
  visualization_msgs::MarkerArray out;
  Marker base;
  base.header.frame_id = frame;  // stamp 0: always drawn at the latest transform
  base.pose.orientation.w = 1.0;

  for (const bool small : {false, true}) {   // via points are smaller
    Marker spheres = base;
    spheres.ns = ns + (small ? "_via" : "_points");
    spheres.type = Marker::SPHERE_LIST;
    spheres.scale.x = spheres.scale.y = spheres.scale.z = small ? 0.3 : 0.5;
    spheres.color = color(1, 1, 1);
    for (size_t i = 0; i < points.size(); ++i) {
      if ((via[i] != 0) != small) continue;
      spheres.points.push_back(points[i]);
      spheres.colors.push_back(colors[i]);
    }
    if (spheres.points.empty()) spheres.action = Marker::DELETE;
    out.markers.push_back(spheres);
  }

  Marker line = base;
  line.ns = ns + "_route";
  line.type = Marker::LINE_STRIP;
  line.scale.x = 0.15;
  line.color = color(1.0f, 0.7f, 0.1f, 0.8f);
  line.points = line_points;
  if (line_points.size() < 2) { line.action = Marker::DELETE; line.points.clear(); }
  out.markers.push_back(line);

  const std::vector<std::string> names = waypointNames(via);
  for (size_t i = 0; i < std::max(points.size(), previous); ++i) {
    Marker label = base;
    label.ns = ns + "_labels";
    label.id = static_cast<int>(i);
    label.type = Marker::TEXT_VIEW_FACING;
    if (i < points.size()) {
      label.text = names[i] + suffix;
      label.pose.position = points[i];
      label.pose.position.x += 0.6;
      label.pose.position.z += 0.6;
      label.scale.z = via[i] ? 0.4 : 0.6;
      label.color = color(1, 1, 1);
    } else {
      label.action = Marker::DELETE;
    }
    out.markers.push_back(label);
  }
  return out;
}

}  // namespace waypoint_mission
