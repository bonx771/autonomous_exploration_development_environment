#include <memory>
#include <string>
#include <vector>

#include <nav_msgs/OccupancyGrid.h>
#include <ros/ros.h>

#include <waypoint_mission/PlanRoute.h>
#include <waypoint_mission/route_core.h>

// Answers /mission/plan_route from the 2D map. A node of its own, so that a long
// search never delays the heartbeat of the mission manager. Publishes nothing.
class RoutePlannerNode {
 public:
  RoutePlannerNode() : private_nh_("~") {
    private_nh_.param<std::string>("frame_id", frame_id_, "map");
    private_nh_.param("min_clearance", config_.min_clearance, config_.min_clearance);
    private_nh_.param("preferred_clearance", config_.preferred_clearance, config_.preferred_clearance);
    std::string topic;
    private_nh_.param<std::string>("map_topic", topic, "/map_2D");
    map_subscriber_ = nh_.subscribe(topic, 1, &RoutePlannerNode::mapCallback, this);
    service_ = nh_.advertiseService("/mission/plan_route", &RoutePlannerNode::planCallback, this);
  }

 private:
  // The frame of the grid may lie at another height than frame_id, x and y must
  // be the same.
  void mapCallback(const nav_msgs::OccupancyGridConstPtr& grid) {
    const auto& info = grid->info;
    const auto& q = info.origin.orientation;
    if (!(info.resolution > 0) || info.width == 0 || info.height == 0 ||
        grid->data.size() != static_cast<size_t>(info.width)*info.height ||
        std::fabs(q.x) + std::fabs(q.y) + std::fabs(q.z) > 1e-6) {
      ROS_ERROR("2D map ignored: it is empty or its origin is rotated.");
      return;
    }
    map_.reset(new waypoint_mission::RouteMap(info.width, info.height, info.resolution, info.origin.position.x,
                                              info.origin.position.y, grid->data));
    ROS_INFO("Route planner ready: 2D map of %u x %u cells, %.2f m.", info.width, info.height, info.resolution);
  }

  bool planCallback(waypoint_mission::PlanRoute::Request& request, waypoint_mission::PlanRoute::Response& response) {
    const ros::WallTime begin = ros::WallTime::now();
    waypoint_mission::Route route;
    if (request.header.frame_id != frame_id_) {
      route.message = "frame_id is '" + request.header.frame_id + "', expected '" + frame_id_ + "'";
    } else if (!map_) {
      route.message = "the 2D map has not arrived yet";
    } else {
      std::vector<waypoint_mission::Waypoint> goals;
      for (const auto& p : request.goals) goals.push_back({p.x, p.y, p.z});
      route = waypoint_mission::RoutePlanner(*map_, config_)
                  .plan({request.start.x, request.start.y, request.start.z}, goals);
    }
    response.success = route.ok;
    response.message = route.message;
    response.failed_goal = route.failed_goal;
    for (const auto& w : route.waypoints) {
      geometry_msgs::Point p;
      p.x = w.x; p.y = w.y; p.z = w.z;
      response.waypoints.push_back(p);
      response.via.push_back(w.via);
    }
    ROS_INFO("Route from (%.1f, %.1f) to %zu waypoints: %s (%.0f ms)", request.start.x, request.start.y,
             request.goals.size(), route.message.c_str(), (ros::WallTime::now() - begin).toSec()*1e3);
    return true;
  }

  ros::NodeHandle nh_, private_nh_;
  std::string frame_id_;
  waypoint_mission::RouteConfig config_;
  std::unique_ptr<waypoint_mission::RouteMap> map_;
  ros::Subscriber map_subscriber_;
  ros::ServiceServer service_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "routePlanner");
  RoutePlannerNode node;
  ros::spin();
  return 0;
}
