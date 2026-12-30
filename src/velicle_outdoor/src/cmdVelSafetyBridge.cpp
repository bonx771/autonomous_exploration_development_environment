#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>

#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <ros/ros.h>
#include <sensor_msgs/Joy.h>
#include <std_msgs/Bool.h>
#include <std_srvs/SetBool.h>
#include <waypoint_mission/MissionRunPermission.h>
#include <waypoint_mission/MotionGateState.h>

class CmdVelSafetyBridge {
 public:
  CmdVelSafetyBridge() : private_nh_("~") {
    private_nh_.param<std::string>("input_topic", input_topic_,
                                   "/velicle_outdoor/cmd_vel_stamped");
    private_nh_.param<std::string>("output_topic", output_topic_, "/cmd_vel");
    private_nh_.param<std::string>("emergency_stop_topic",
                                   emergency_stop_topic_,
                                   "/velicle_outdoor/emergency_stop");
    private_nh_.param("enabled_on_start", enabled_, false);
    private_nh_.param("output_locked", output_locked_, false);
    if (output_locked_) enabled_ = false;
    private_nh_.param("allow_reverse", allow_reverse_, false);
    private_nh_.param("command_timeout", command_timeout_, 0.30);
    private_nh_.param("publish_rate", publish_rate_, 30.0);
    private_nh_.param("max_linear_speed", max_linear_speed_, 0.35);
    private_nh_.param("max_angular_speed", max_angular_speed_, 0.50);
    private_nh_.param("max_linear_acceleration", max_linear_acceleration_,
                      0.40);
    private_nh_.param("max_angular_acceleration", max_angular_acceleration_,
                      0.70);

    private_nh_.param("require_mission_permission",
                      require_mission_permission_, true);
    private_nh_.param("mission_permission_timeout",
                      mission_permission_timeout_, 0.50);
    private_nh_.param("allow_manual_control", allow_manual_control_, false);
    private_nh_.param("manual_joy_timeout", manual_joy_timeout_, 0.50);
    std::string permission_topic, joy_topic;
    private_nh_.param<std::string>("mission_permission_topic",
                                   permission_topic,
                                   "/mission/run_permission");
    private_nh_.param<std::string>("joy_topic", joy_topic, "/joy");

    command_timeout_ = std::max(0.05, command_timeout_);
    mission_permission_timeout_ = std::max(0.20, mission_permission_timeout_);
    publish_rate_ = std::max(1.0, publish_rate_);
    max_linear_speed_ = std::max(0.0, max_linear_speed_);
    max_angular_speed_ = std::max(0.0, max_angular_speed_);
    max_linear_acceleration_ = std::max(0.0, max_linear_acceleration_);
    max_angular_acceleration_ = std::max(0.0, max_angular_acceleration_);

    command_subscriber_ = nh_.subscribe(
        input_topic_, 10, &CmdVelSafetyBridge::commandCallback, this,
        ros::TransportHints().tcpNoDelay());
    emergency_stop_subscriber_ = nh_.subscribe(
        emergency_stop_topic_, 2,
        &CmdVelSafetyBridge::emergencyStopCallback, this,
        ros::TransportHints().tcpNoDelay());
    if (require_mission_permission_) {
      permission_subscriber_ = nh_.subscribe(
          permission_topic, 1, &CmdVelSafetyBridge::permissionCallback, this,
          ros::TransportHints().tcpNoDelay());
    }
    if (allow_manual_control_) {
      joy_subscriber_ = nh_.subscribe(joy_topic, 5,
                                      &CmdVelSafetyBridge::joyCallback, this);
    }
    command_publisher_ = nh_.advertise<geometry_msgs::Twist>(output_topic_, 5);
    gate_publisher_ = private_nh_.advertise<waypoint_mission::MotionGateState>(
        "/velicle_outdoor/motion_gate", 5);
    hold_publisher_ =
        private_nh_.advertise<std_msgs::Bool>("/velicle_outdoor/motion_hold", 5);
    enable_service_ = private_nh_.advertiseService(
        "set_enabled", &CmdVelSafetyBridge::setEnabled, this);
    timer_ = nh_.createTimer(ros::Duration(1.0 / publish_rate_),
                             &CmdVelSafetyBridge::timerCallback, this);

    last_update_ = ros::Time::now();
    ROS_WARN_STREAM("Command bridge started "
                    << (enabled_ ? "ENABLED" : "DISABLED") << ". "
                    << input_topic_ << " (TwistStamped) -> " << output_topic_
                    << " (Twist), limits " << max_linear_speed_ << " m/s and "
                    << max_angular_speed_ << " rad/s.");
    if (output_locked_) {
      ROS_ERROR("Command output is LOCKED: the footprint collision check or "
                "the mission manager is off, which is only allowed in "
                "simulation or bag replay.");
    }
    if (!require_mission_permission_) {
      ROS_WARN("Command bridge does not wait for a mission: every planner "
               "command drives the robot.");
    }
  }

 private:
  static double clamp(double value, double low, double high) {
    return std::max(low, std::min(value, high));
  }

  static double approach(double current,
                         double target,
                         double maximum_change) {
    return current + clamp(target - current, -maximum_change, maximum_change);
  }

  void commandCallback(const geometry_msgs::TwistStampedConstPtr& message) {
    const double linear = message->twist.linear.x;
    const double angular = message->twist.angular.z;
    if (!std::isfinite(linear) || !std::isfinite(angular)) {
      ROS_ERROR_THROTTLE(1.0, "Rejected non-finite velocity command.");
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    desired_command_ = message->twist;
    last_command_time_ = ros::Time::now();
    have_command_ = true;
  }

  void permissionCallback(
      const waypoint_mission::MissionRunPermissionConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    permission_ = *message;
  }

  void joyCallback(const sensor_msgs::JoyConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    // Same rule as pathFollower: the autonomy trigger is axis 2.
    joy_manual_ = message->axes.size() > 4 && message->axes[2] > -0.1;
    last_joy_time_ = ros::Time::now();
  }

  // The heartbeat is judged by its own stamp, so that neither a dead mission
  // manager nor a delayed message can keep the robot moving.
  bool missionPermitted(const ros::Time& now) const {
    return permission_.allowed &&
           std::fabs((now - permission_.header.stamp).toSec()) <=
               mission_permission_timeout_;
  }

  bool manualControl(const ros::Time& now) const {
    return allow_manual_control_ && joy_manual_ &&
           std::fabs((now - last_joy_time_).toSec()) <= manual_joy_timeout_;
  }

  void emergencyStopCallback(const std_msgs::BoolConstPtr& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    emergency_stop_ = message->data;
    if (emergency_stop_) {
      desired_command_ = geometry_msgs::Twist();
      ROS_ERROR("Outdoor command bridge emergency stop is active.");
    } else {
      ROS_WARN("Outdoor command bridge emergency stop was released.");
    }
  }

  bool setEnabled(std_srvs::SetBool::Request& request,
                  std_srvs::SetBool::Response& response) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (request.data && output_locked_) {
      response.success = false;
      response.message =
          "output is locked: footprint collision check or mission manager is off";
      ROS_ERROR_STREAM("Outdoor command bridge: " << response.message);
      return true;
    }
    enabled_ = request.data;
    desired_command_ = geometry_msgs::Twist();
    output_command_ = geometry_msgs::Twist();
    have_command_ = false;
    response.success = true;
    response.message = enabled_ ? "velocity output enabled"
                                : "velocity output disabled";
    ROS_WARN_STREAM("Outdoor command bridge: " << response.message);
    return true;
  }

  void timerCallback(const ros::TimerEvent& event) {
    geometry_msgs::Twist command_to_publish;
    waypoint_mission::MotionGateState gate;
    std_msgs::Bool hold;
    bool stopped = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const ros::Time now = event.current_real;
      double dt = (now - last_update_).toSec();
      if (!std::isfinite(dt) || dt <= 0.0 || dt > 0.5) {
        dt = 1.0 / publish_rate_;
      }
      last_update_ = now;

      gate.header.stamp = now;
      gate.enabled = enabled_;
      gate.output_locked = output_locked_;
      gate.emergency_stop = emergency_stop_;
      gate.mission_permitted = missionPermitted(now);
      gate.manual_control = manualControl(now);
      gate.blocked = !enabled_ || emergency_stop_ ||
                     (require_mission_permission_ && !gate.mission_permitted &&
                      !gate.manual_control);
      hold.data = gate.blocked;
      // Whatever was commanded while blocked is void after the release.
      if (blocked_ || gate.blocked) have_command_ = false;
      if (gate.blocked != blocked_) {
        blocked_ = gate.blocked;
        ROS_WARN("Outdoor command bridge: motion %s.",
                 blocked_ ? "BLOCKED" : "PERMITTED");
      }

      const bool stale =
          !have_command_ ||
          (now - last_command_time_).toSec() > command_timeout_;
      stopped = blocked_ || stale;

      geometry_msgs::Twist target;
      if (!stopped) {
        const double minimum_linear = allow_reverse_ ? -max_linear_speed_ : 0.0;
        target.linear.x = clamp(desired_command_.linear.x, minimum_linear,
                                max_linear_speed_);
        target.angular.z = clamp(desired_command_.angular.z,
                                 -max_angular_speed_, max_angular_speed_);
      }

      if (stopped) {
        // A stale or disabled command must stop immediately. Acceleration
        // limiting is applied only while tracking a live command.
        output_command_ = geometry_msgs::Twist();
      } else {
        output_command_.linear.x = approach(
            output_command_.linear.x, target.linear.x,
            max_linear_acceleration_ * dt);
        output_command_.angular.z = approach(
            output_command_.angular.z, target.angular.z,
            max_angular_acceleration_ * dt);
      }
      command_to_publish = output_command_;
    }

    command_publisher_.publish(command_to_publish);
    gate_publisher_.publish(gate);
    hold_publisher_.publish(hold);
    if (stopped) {
      ROS_DEBUG_THROTTLE(2.0, "Command bridge is holding zero velocity.");
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber command_subscriber_;
  ros::Subscriber emergency_stop_subscriber_;
  ros::Subscriber permission_subscriber_;
  ros::Subscriber joy_subscriber_;
  ros::Publisher gate_publisher_;
  ros::Publisher hold_publisher_;
  ros::Publisher command_publisher_;
  ros::ServiceServer enable_service_;
  ros::Timer timer_;

  std::mutex mutex_;
  geometry_msgs::Twist desired_command_;
  geometry_msgs::Twist output_command_;
  ros::Time last_command_time_;
  ros::Time last_update_;
  bool have_command_ = false;
  bool enabled_ = false;
  bool output_locked_ = false;
  bool emergency_stop_ = false;
  bool allow_reverse_ = false;

  waypoint_mission::MissionRunPermission permission_;
  bool require_mission_permission_ = true;
  double mission_permission_timeout_ = 0.50;
  bool allow_manual_control_ = false;
  bool joy_manual_ = false;
  double manual_joy_timeout_ = 0.50;
  ros::Time last_joy_time_;
  bool blocked_ = true;

  std::string input_topic_;
  std::string output_topic_;
  std::string emergency_stop_topic_;
  double command_timeout_ = 0.30;
  double publish_rate_ = 30.0;
  double max_linear_speed_ = 0.35;
  double max_angular_speed_ = 0.50;
  double max_linear_acceleration_ = 0.40;
  double max_angular_acceleration_ = 0.70;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "cmdVelSafetyBridge");
  CmdVelSafetyBridge bridge;
  ros::spin();
  return 0;
}

