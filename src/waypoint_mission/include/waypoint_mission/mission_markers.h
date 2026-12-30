#pragma once
// RViz markers for a waypoint list, shared by the mission manager and the
// draft shown by the RViz tool.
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

// previous: number of waypoints published last time in this namespace. Extra
// labels are deleted one by one, DELETEALL would also remove the markers that
// the other publisher has put on the same topic.
inline visualization_msgs::MarkerArray waypointMarkers(
    const std::string& ns, const std::string& frame, const std::vector<geometry_msgs::Point>& points,
    const std::vector<std_msgs::ColorRGBA>& colors, const std::string& suffix, size_t previous) {
  using visualization_msgs::Marker;
  visualization_msgs::MarkerArray out;
  Marker base;
  base.header.frame_id = frame;  // stamp 0: always drawn at the latest transform
  base.pose.orientation.w = 1.0;

  Marker spheres = base;
  spheres.ns = ns + "_points";
  spheres.type = Marker::SPHERE_LIST;
  spheres.scale.x = spheres.scale.y = spheres.scale.z = 0.5;
  spheres.color = color(1, 1, 1);
  spheres.points = points;
  spheres.colors = colors;
  if (points.empty()) spheres.action = Marker::DELETE;
  out.markers.push_back(spheres);

  Marker line = base;
  line.ns = ns + "_route";
  line.type = Marker::LINE_STRIP;
  line.scale.x = 0.06;
  line.color = color(1.0f, 0.7f, 0.1f, 0.8f);
  line.points = points;
  if (points.size() < 2) { line.action = Marker::DELETE; line.points.clear(); }
  out.markers.push_back(line);

  for (size_t i = 0; i < std::max(points.size(), previous); ++i) {
    Marker label = base;
    label.ns = ns + "_labels";
    label.id = static_cast<int>(i);
    label.type = Marker::TEXT_VIEW_FACING;
    if (i < points.size()) {
      label.text = "WP" + std::to_string(i + 1) + suffix;
      label.pose.position = points[i];
      label.pose.position.x += 0.6;
      label.pose.position.z += 0.6;
      label.scale.z = 0.6;
      label.color = color(1, 1, 1);
    } else {
      label.action = Marker::DELETE;
    }
    out.markers.push_back(label);
  }
  return out;
}

}  // namespace waypoint_mission
