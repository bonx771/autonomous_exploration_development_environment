#ifndef WAYPOINT_RVIZ_PLUGIN_WAYPOINT_TOOL_H
#define WAYPOINT_RVIZ_PLUGIN_WAYPOINT_TOOL_H

#ifndef Q_MOC_RUN
#include <memory>
#include <ros/ros.h>
#include "mission_client.h"
#include "rviz/tool.h"
#endif

namespace rviz
{
class BoolProperty;

// Left click appends a waypoint to the draft shared with MissionPanel. The tool
// stays active, so a whole route can be clicked without pressing W again, and
// nothing moves the robot until the mission is started.
class WaypointTool : public Tool
{
  Q_OBJECT
public:
  WaypointTool();
  void onInitialize() override;
  void activate() override;
  void deactivate() override {}
  int processMouseEvent(ViewportMouseEvent& event) override;

private Q_SLOTS:
  void updateMode();

private:
  void publishDirect(double x, double y);

  std::shared_ptr<waypoint_rviz_plugin::MissionClient> client_;  // null in direct mode
  bool clicking_ = false;  // from the click that set a waypoint to its release

  // Direct mode: one click drives at once, for the simulations of
  // vehicle_simulator that run without a mission manager.
  BoolProperty* direct_property_;
  ros::NodeHandle nh_;
  ros::Publisher pub_waypoint_;
  ros::Publisher pub_joy_;
};
}

#endif  // WAYPOINT_RVIZ_PLUGIN_WAYPOINT_TOOL_H
