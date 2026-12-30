#include <algorithm>
#include <string>
#include <vector>

#include <geometry_msgs/PointStamped.h>
#include <local_planner/PlanReport.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <visualization_msgs/MarkerArray.h>

#include <waypoint_mission/MissionCommand.h>
#include <waypoint_mission/MissionRunPermission.h>
#include <waypoint_mission/MissionStatus.h>
#include <waypoint_mission/MotionGateState.h>
#include <waypoint_mission/mission_core.h>
#include <waypoint_mission/mission_markers.h>

using waypoint_mission::MissionCore;
using waypoint_mission::State;

// Drives localPlanner through a list of waypoints, one /way_point at a time,
// and tells cmdVelSafetyBridge whether the robot may move on its own.
// Single threaded: every callback runs from ros::spin().
class WaypointMissionManager {
 public:
  WaypointMissionManager() : private_nh_("~"), core_(readConfig(), ros::Time::now().toSec()) {
    private_nh_.param("sensorOffsetX", sensor_x_, 0.0);
    private_nh_.param("sensorOffsetY", sensor_y_, 0.0);
    private_nh_.param("sensorOffsetZ", sensor_z_, 0.93);
    private_nh_.param("base_height_above_ground", base_height_, 0.30);
    double rate = 10.0;
    private_nh_.param("mission_update_rate", rate, rate);
    if (!(rate >= 5.0)) {
      // The permission expires between two heartbeats otherwise.
      ROS_WARN("mission_update_rate %.1f Hz is too low, using 5 Hz.", rate);
      rate = 5.0;
    }

    waypoint_publisher_ = nh_.advertise<geometry_msgs::PointStamped>("/way_point", 5);
    permission_publisher_ = nh_.advertise<waypoint_mission::MissionRunPermission>("/mission/run_permission", 1);
    status_publisher_ = nh_.advertise<waypoint_mission::MissionStatus>("/mission/status", 5, true);
    route_publisher_ = nh_.advertise<nav_msgs::Path>("/mission/waypoints", 1, true);
    marker_publisher_ = nh_.advertise<visualization_msgs::MarkerArray>("/mission/markers", 2, true);

    const ros::TransportHints hints = ros::TransportHints().tcpNoDelay();
    odometry_subscriber_ = nh_.subscribe("/state_estimation", 5, &WaypointMissionManager::odometryCallback, this, hints);
    report_subscriber_ = nh_.subscribe("/local_planner/plan_report", 5, &WaypointMissionManager::reportCallback, this, hints);
    std::string gate_topic;
    private_nh_.param<std::string>("motion_gate_topic", gate_topic, "/velicle_outdoor/motion_gate");
    gate_subscriber_ = nh_.subscribe(gate_topic, 5, &WaypointMissionManager::gateCallback, this, hints);
    command_service_ = nh_.advertiseService("/mission/command", &WaypointMissionManager::commandCallback, this);
    timer_ = nh_.createTimer(ros::Duration(1.0/rate), &WaypointMissionManager::timerCallback, this);

    ROS_INFO("Mission manager ready: map '%s', frame '%s', radius %.2f m, last waypoint %.2f m, at most %d waypoints.",
             config_.map_id.c_str(), config_.frame_id.c_str(), config_.intermediate_radius, config_.final_radius,
             config_.max_waypoints);
  }

 private:
  waypoint_mission::Config readConfig() {
    waypoint_mission::Config& c = config_;
    private_nh_.param("frame_id", c.frame_id, c.frame_id);
    private_nh_.param("map_id", c.map_id, c.map_id);
    private_nh_.param("intermediate_waypoint_radius", c.intermediate_radius, c.intermediate_radius);
    private_nh_.param("final_waypoint_radius", c.final_radius, c.final_radius);
    private_nh_.param("max_waypoints", c.max_waypoints, c.max_waypoints);
    private_nh_.param("data_timeout", c.data_timeout, c.data_timeout);
    private_nh_.param("waypoint_switch_grace", c.switch_grace, c.switch_grace);
    private_nh_.param("ready_timeout", c.ready_timeout, c.ready_timeout);
    private_nh_.param("fault_timeout", c.fault_timeout, c.fault_timeout);
    private_nh_.param("command_max_age", c.command_max_age, c.command_max_age);
    private_nh_.param("max_pose_jump", c.max_pose_jump, c.max_pose_jump);
    return c;
  }

  void odometryCallback(const nav_msgs::OdometryConstPtr& odom) {
    const ros::Time now = ros::Time::now();
    // Judge the age by the measurement, not by the arrival.
    if (std::fabs((now - odom->header.stamp).toSec()) > config_.data_timeout) return;
    const auto& q = odom->pose.pose.orientation;
    const auto& p = odom->pose.pose.position;
    const tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
    if (!(rotation.length2() > 1e-6) || !std::isfinite(rotation.length2())) return;
    // /state_estimation is the pose of the LiDAR, which leans away from the
    // control centre on a slope.
    const tf2::Vector3 base = tf2::Vector3(p.x, p.y, p.z) -
        tf2::Matrix3x3(rotation.normalized())*tf2::Vector3(sensor_x_, sensor_y_, sensor_z_);
    if (std::isfinite(base.z())) {
      position_.x = base.x();
      position_.y = base.y();
      position_.z = base.z() - base_height_;
    }
    core_.odometry(base.x(), base.y(), odom->twist.twist.linear.x, odom->twist.twist.angular.z, now.toSec());
  }

  void reportCallback(const local_planner::PlanReportConstPtr& report) {
    waypoint_mission::PlanInfo plan;
    plan.goal_token = report->goal_stamp.toNSec();
    plan.autonomy = report->autonomy_mode;
    plan.footprint_active = report->footprint_check_active;
    plan.data_fresh = report->data_fresh;
    plan.path_found = report->path_found;
    plan.state = report->state;
    core_.plan(plan, ros::Time::now().toSec());
  }

  void gateCallback(const waypoint_mission::MotionGateStateConstPtr& message) {
    waypoint_mission::GateInfo gate;
    gate.enabled = message->enabled;
    gate.locked = message->output_locked;
    gate.emergency_stop = message->emergency_stop;
    core_.gate(gate, ros::Time::now().toSec());
  }

  bool commandCallback(waypoint_mission::MissionCommand::Request& request,
                       waypoint_mission::MissionCommand::Response& response) {
    waypoint_mission::Command command;
    command.type = request.command;
    command.mission_id = request.mission_id;
    command.sequence = request.sequence;
    command.stamp = request.header.stamp.toSec();
    command.frame_id = request.header.frame_id;
    command.map_id = request.map_id;
    for (const auto& p : request.waypoints) command.waypoints.push_back({p.x, p.y, p.z});
    waypoint_mission::Reply reply{false, "via and waypoints have different lengths"};
    if (request.via.empty() || request.via.size() == request.waypoints.size()) {
      for (size_t i = 0; i < request.via.size(); ++i) command.waypoints[i].via = request.via[i];
      reply = core_.command(command, ros::Time::now().toSec());
    }
    response.accepted = reply.accepted;
    response.message = reply.message;
    static const char* const names[] = {"?", "START", "PAUSE", "RESUME", "CANCEL"};
    ROS_WARN("Mission command %s '%s' #%u %s: %s", names[request.command <= 4 ? request.command : 0],
             request.mission_id.c_str(), request.sequence, reply.accepted ? "accepted" : "REJECTED",
             reply.message.c_str());
    cycle();  // a PAUSE or CANCEL takes effect now, not at the next tick
    return true;
  }

  void timerCallback(const ros::TimerEvent&) { cycle(); }

  void cycle() {
    const ros::Time now = ros::Time::now();
    core_.update(now.toSec());

    // The waypoint goes out before the permission. Repeated until the planner
    // confirms it, then once per second in case the planner misses one.
    if (core_.hasGoal() && (!core_.goalConfirmed() || std::fabs((now - waypoint_time_).toSec()) >= 1.0)) {
      const waypoint_mission::Waypoint& w = core_.waypoints()[core_.index()];
      geometry_msgs::PointStamped waypoint;
      waypoint.header.frame_id = config_.frame_id;
      waypoint.header.stamp.fromNSec(core_.goalToken());
      waypoint.point = toPoint(w);
      waypoint_publisher_.publish(waypoint);
      waypoint_time_ = now;
    }

    waypoint_mission::MissionRunPermission permission;
    permission.header.stamp = now;
    permission.header.frame_id = config_.frame_id;
    permission.mission_id = core_.missionId();
    permission.allowed = core_.allowed();
    permission_publisher_.publish(permission);

    publishStatus(now);
    publishRoute(now);
  }

  static geometry_msgs::Point toPoint(const waypoint_mission::Waypoint& w) {
    geometry_msgs::Point p;
    p.x = w.x; p.y = w.y; p.z = w.z;
    return p;
  }

  void publishStatus(const ros::Time& now) {
    waypoint_mission::MissionStatus status;
    status.header.stamp = now;
    status.header.frame_id = config_.frame_id;
    status.state = static_cast<uint8_t>(core_.state());
    status.state_name = stateName(core_.state());
    status.message = core_.message();
    status.mission_id = core_.missionId();
    status.last_sequence = core_.lastSequence();
    status.map_id = config_.map_id;
    status.motion_allowed = core_.allowed();
    status.current_waypoint = core_.index();
    for (const auto& w : core_.waypoints()) {
      status.waypoints.push_back(toPoint(w));
      status.via.push_back(w.via);
    }
    status.robot_position_valid = core_.poseValid(now.toSec());
    status.robot_position = position_;
    status.distance_to_waypoint = status.robot_position_valid ? core_.distance() : -1.0;
    status_publisher_.publish(status);

    if (core_.state() != logged_state_ || core_.index() != logged_index_) {
      const bool fault = core_.state() == State::FAULT;
      ROS_LOG(fault ? ros::console::levels::Error : ros::console::levels::Info, ROSCONSOLE_DEFAULT_NAME,
              "Mission '%s' %s, %zu/%zu waypoints reached. %s", core_.missionId().c_str(), stateName(core_.state()),
              core_.index(), core_.waypoints().size(), core_.message().c_str());
      logged_state_ = core_.state();
      logged_index_ = core_.index();
    }
  }

  // Latched, sent only when something changed.
  void publishRoute(const ros::Time& now) {
    if (core_.missionId() == drawn_mission_ && core_.state() == drawn_state_ && core_.index() == drawn_index_) return;
    drawn_mission_ = core_.missionId();
    drawn_state_ = core_.state();
    drawn_index_ = core_.index();

    nav_msgs::Path route;
    route.header.stamp = now;
    route.header.frame_id = config_.frame_id;
    std::vector<geometry_msgs::Point> points;
    std::vector<uint8_t> via;
    std::vector<std_msgs::ColorRGBA> colors;
    for (size_t i = 0; i < core_.waypoints().size(); ++i) {
      points.push_back(toPoint(core_.waypoints()[i]));
      via.push_back(core_.waypoints()[i].via);
      geometry_msgs::PoseStamped pose;
      pose.header = route.header;
      pose.pose.position = points.back();
      pose.pose.orientation.w = 1.0;
      route.poses.push_back(pose);
      colors.push_back(i < core_.index() ? waypoint_mission::reachedColor()
                       : i > core_.index() ? waypoint_mission::pendingColor()
                       : core_.state() == State::FAULT ? waypoint_mission::faultColor()
                       : core_.active() ? waypoint_mission::activeColor() : waypoint_mission::pendingColor());
    }
    route_publisher_.publish(route);
    marker_publisher_.publish(waypoint_mission::waypointMarkers("mission", config_.frame_id, points, via, colors,
                                                                points, "", drawn_points_));
    drawn_points_ = points.size();
  }

  ros::NodeHandle nh_, private_nh_;
  waypoint_mission::Config config_;
  MissionCore core_;
  double sensor_x_ = 0, sensor_y_ = 0, sensor_z_ = 0, base_height_ = 0;
  geometry_msgs::Point position_;
  ros::Time waypoint_time_;
  State logged_state_ = State::IDLE, drawn_state_ = State::IDLE;
  size_t logged_index_ = 0, drawn_index_ = 0, drawn_points_ = 0;
  std::string drawn_mission_;

  ros::Publisher waypoint_publisher_, permission_publisher_, status_publisher_, route_publisher_, marker_publisher_;
  ros::Subscriber odometry_subscriber_, report_subscriber_, gate_subscriber_;
  ros::ServiceServer command_service_;
  ros::Timer timer_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "waypointMissionManager");
  WaypointMissionManager manager;
  ros::spin();
  return 0;
}
