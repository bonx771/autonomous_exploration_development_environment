#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>

#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_srvs/SetBool.h>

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

    command_timeout_ = std::max(0.05, command_timeout_);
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
    command_publisher_ = nh_.advertise<geometry_msgs::Twist>(output_topic_, 5);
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
      ROS_ERROR("Command output is LOCKED: the footprint collision check is "
                "off, which is only allowed in simulation or bag replay.");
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
      response.message = "output is locked: footprint collision check is off";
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
    bool stopped = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const ros::Time now = event.current_real;
      double dt = (now - last_update_).toSec();
      if (!std::isfinite(dt) || dt <= 0.0 || dt > 0.5) {
        dt = 1.0 / publish_rate_;
      }
      last_update_ = now;

      const bool stale =
          !have_command_ ||
          (now - last_command_time_).toSec() > command_timeout_;
      stopped = !enabled_ || emergency_stop_ || stale;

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
    if (stopped) {
      ROS_DEBUG_THROTTLE(2.0, "Command bridge is holding zero velocity.");
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber command_subscriber_;
  ros::Subscriber emergency_stop_subscriber_;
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

