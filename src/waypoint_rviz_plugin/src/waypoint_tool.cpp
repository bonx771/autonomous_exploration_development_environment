#include "waypoint_tool.h"

#include <OgrePlane.h>
#include <OgreVector3.h>

#include <geometry_msgs/PointStamped.h>
#include <sensor_msgs/Joy.h>

#include "rviz/display_context.h"
#include "rviz/geometry.h"
#include "rviz/properties/bool_property.h"
#include "rviz/render_panel.h"
#include "rviz/view_controller.h"
#include "rviz/viewport_mouse_event.h"
#include "rviz/window_manager_interface.h"

namespace rviz
{
WaypointTool::WaypointTool()
{
  shortcut_key_ = 'w';
  setCursor(Qt::CrossCursor);
  direct_property_ = new BoolProperty("Direct Mode", false,
                                      "Drive to every click at once instead of collecting a mission. Only for "
                                      "simulations without a mission manager; the real robot stays locked.",
                                      getPropertyContainer(), SLOT(updateMode()), this);
}

void WaypointTool::onInitialize()
{
  setName("Waypoint");
  updateMode();
}

void WaypointTool::updateMode()
{
  if (direct_property_->getBool())
  {
    client_.reset();
    pub_waypoint_ = nh_.advertise<geometry_msgs::PointStamped>("/way_point", 5);
    pub_joy_ = nh_.advertise<sensor_msgs::Joy>("/joy", 5);
  }
  else
  {
    pub_waypoint_.shutdown();
    pub_joy_.shutdown();
    client_ = waypoint_rviz_plugin::MissionClient::instance();
    if (context_->getWindowManager())
      client_->installShortcuts(context_->getWindowManager()->getParentWindow());
  }
}

void WaypointTool::activate()
{
  setStatus(client_ ? "<b>Left-Click:</b> add waypoint. <b>Backspace:</b> remove last. <b>C:</b> clear. "
                      "<b>R:</b> start/resume. <b>P:</b> pause. <b>S:</b> cancel. "
                      "<b>Shift/Middle/Right/Wheel:</b> move the view."
                    : "<b>Left-Click:</b> drive to this point.");
}

int WaypointTool::processMouseEvent(ViewportMouseEvent& event)
{
  if (event.leftDown() && !event.shift() && !event.control() && !event.alt())
  {
    clicking_ = true;
    if (client_ && client_->status().header.frame_id.size() &&
        context_->getFixedFrame() != QString::fromStdString(client_->status().header.frame_id))
    {
      client_->setNotice("Not added: set the RViz Fixed Frame to '" +
                         QString::fromStdString(client_->status().header.frame_id) + "'");
      return Render;
    }
    // Intersect with the ground the robot stands on. In the map frame of the
    // real robot it lies 1.2 m below z = 0, which would shift the waypoint
    // whenever the camera does not look straight down.
    double ground = 0;
    if (client_ && client_->status().robot_position_valid)
      ground = client_->status().robot_position.z;
    Ogre::Plane plane(Ogre::Vector3::UNIT_Z, static_cast<Ogre::Real>(ground));
    Ogre::Vector3 hit;
    if (!getPointOnPlaneFromWindowXY(event.viewport, plane, event.x, event.y, hit))
      return Render;
    if (client_)
    {
      client_->addWaypoint(hit.x, hit.y, ground);
      return Render;
    }
    publishDirect(hit.x, hit.y);
    return Render | Finished;
  }
  if (clicking_)
  {
    // The hand often moves a little while clicking: do not turn the view.
    if (event.leftUp())
      clicking_ = false;
    return 0;
  }
  // Everything else moves the camera, as if the tool were not active.
  if (!event.panel->getViewController())
    return 0;
  event.panel->getViewController()->handleMouseEvent(event);
  activate();  // the view controller has replaced the help text with its own
  return Render;
}

// The joystick message switches localPlanner and pathFollower to autonomy at
// full speed, as the smart joystick of the original demo would.
void WaypointTool::publishDirect(double x, double y)
{
  sensor_msgs::Joy joy;
  joy.header.stamp = ros::Time::now();
  joy.header.frame_id = "waypoint_tool";
  joy.axes = { 0, 0, -1.0, 0, 1.0, 1.0, 0, 0 };
  joy.buttons = { 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0 };
  pub_joy_.publish(joy);

  geometry_msgs::PointStamped waypoint;
  waypoint.header.frame_id = "map";
  waypoint.header.stamp = joy.header.stamp;
  waypoint.point.x = x;
  waypoint.point.y = y;
  pub_waypoint_.publish(waypoint);
  usleep(10000);
  pub_waypoint_.publish(waypoint);
}
}

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rviz::WaypointTool, rviz::Tool)
