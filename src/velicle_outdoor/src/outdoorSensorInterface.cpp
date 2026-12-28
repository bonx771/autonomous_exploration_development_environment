#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/Transform.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl_ros/transforms.h>
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace {

template <typename MessagePtr>
ros::Time messageStamp(const MessagePtr& message) {
  return message->header.stamp;
}

bool finiteQuaternion(const geometry_msgs::Quaternion& q) {
  return std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
         std::isfinite(q.w) &&
         (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 1e-12;
}

tf2::Quaternion normalizedQuaternion(const geometry_msgs::Quaternion& message) {
  tf2::Quaternion quaternion(message.x, message.y, message.z, message.w);
  quaternion.normalize();
  return quaternion;
}

}  // namespace

class OutdoorSensorInterface {
 public:
  OutdoorSensorInterface()
      : private_nh_("~"),
        tf_listener_(tf_buffer_) {
    private_nh_.param<std::string>("odom_topic", odom_topic_,
                                   "/outdoor_waypoint_nav/odometry/filtered");
    private_nh_.param<std::string>("imu_topic", imu_topic_, "/imu/data_new");
    private_nh_.param<std::string>("cloud_topic", cloud_topic_,
                                   "/rslidar_points");
    private_nh_.param<std::string>("state_topic", state_topic_,
                                   "/state_estimation");
    private_nh_.param<std::string>("registered_cloud_topic",
                                   registered_cloud_topic_,
                                   "/registered_scan");
    private_nh_.param<std::string>("terrain_topic", terrain_topic_,
                                   "/terrain_map");
    private_nh_.param<std::string>("target_frame", target_frame_, "map");
    private_nh_.param<std::string>("base_frame", base_frame_, "base_link");
    private_nh_.param<std::string>("sensor_frame", sensor_frame_, "rslidar");
    private_nh_.param<std::string>("state_child_frame", state_child_frame_,
                                   "sensor");

    private_nh_.param("use_imu_roll_pitch", use_imu_roll_pitch_, true);
    private_nh_.param("imu_roll_sign", imu_roll_sign_, 1.0);
    private_nh_.param("imu_pitch_sign", imu_pitch_sign_, 1.0);
    private_nh_.param("imu_roll_offset", imu_roll_offset_, 0.0);
    private_nh_.param("imu_pitch_offset", imu_pitch_offset_, 0.0);
    private_nh_.param("max_odom_age", max_odom_age_, 0.15);
    private_nh_.param("max_imu_age", max_imu_age_, 0.15);
    private_nh_.param("history_duration", history_duration_, 2.0);
    private_nh_.param("tf_timeout", tf_timeout_, 0.10);
    private_nh_.param("publish_sensor_tf", publish_sensor_tf_, true);
    private_nh_.param("publish_state_on_odom", publish_state_on_odom_, true);
    private_nh_.param("adjust_z_from_terrain", adjust_z_from_terrain_, true);
    private_nh_.param("base_height_above_ground", base_height_above_ground_,
                      0.30);
    private_nh_.param("terrain_radius", terrain_radius_, 0.8);
    private_nh_.param("terrain_ground_intensity_threshold",
                      terrain_ground_intensity_threshold_, 0.10);
    private_nh_.param("terrain_min_points", terrain_min_points_, 20);
    private_nh_.param("terrain_z_smoothing", terrain_z_smoothing_, 0.20);
    private_nh_.param("terrain_max_z_step", terrain_max_z_step_, 0.20);

    history_duration_ = std::max(0.5, history_duration_);
    max_odom_age_ = std::max(0.0, max_odom_age_);
    max_imu_age_ = std::max(0.0, max_imu_age_);
    tf_timeout_ = std::max(0.0, tf_timeout_);
    terrain_radius_ = std::max(0.1, terrain_radius_);
    terrain_min_points_ = std::max(1, terrain_min_points_);
    terrain_z_smoothing_ =
        std::max(0.0, std::min(1.0, terrain_z_smoothing_));
    terrain_max_z_step_ = std::max(0.01, terrain_max_z_step_);

    state_publisher_ = nh_.advertise<nav_msgs::Odometry>(state_topic_, 20);
    registered_cloud_publisher_ =
        nh_.advertise<sensor_msgs::PointCloud2>(registered_cloud_topic_, 3);

    odom_subscriber_ = nh_.subscribe(odom_topic_, 200,
                                     &OutdoorSensorInterface::odomCallback, this,
                                     ros::TransportHints().tcpNoDelay());
    imu_subscriber_ = nh_.subscribe(imu_topic_, 400,
                                    &OutdoorSensorInterface::imuCallback, this,
                                    ros::TransportHints().tcpNoDelay());
    cloud_subscriber_ = nh_.subscribe(cloud_topic_, 5,
                                      &OutdoorSensorInterface::cloudCallback,
                                      this,
                                      ros::TransportHints().tcpNoDelay());
    terrain_subscriber_ = nh_.subscribe(
        terrain_topic_, 2, &OutdoorSensorInterface::terrainCallback, this,
        ros::TransportHints().tcpNoDelay());

    ROS_INFO_STREAM("Outdoor sensor interface ready: " << odom_topic_ << " + "
                    << imu_topic_ << " + " << cloud_topic_ << " -> "
                    << state_topic_ << " + " << registered_cloud_topic_
                    << " in frame " << target_frame_);
  }

 private:
  using OdomPtr = nav_msgs::OdometryConstPtr;
  using ImuPtr = sensor_msgs::ImuConstPtr;

  template <typename MessagePtr>
  MessagePtr nearestMessage(const std::deque<MessagePtr>& messages,
                            const ros::Time& stamp,
                            double maximum_age) const {
    if (messages.empty()) {
      return MessagePtr();
    }

    const auto best = std::min_element(
        messages.begin(), messages.end(),
        [&stamp](const MessagePtr& lhs, const MessagePtr& rhs) {
          return std::fabs((messageStamp(lhs) - stamp).toSec()) <
                 std::fabs((messageStamp(rhs) - stamp).toSec());
        });

    if (best == messages.end()) {
      return MessagePtr();
    }
    if (stamp.isZero() || messageStamp(*best).isZero()) {
      return *best;
    }
    if (std::fabs((messageStamp(*best) - stamp).toSec()) > maximum_age) {
      return MessagePtr();
    }
    return *best;
  }

  template <typename MessagePtr>
  void prune(std::deque<MessagePtr>& messages) {
    if (messages.empty()) {
      return;
    }
    const ros::Time newest = messageStamp(messages.back());
    while (messages.size() > 2 &&
           (newest - messageStamp(messages.front())).toSec() >
               history_duration_) {
      messages.pop_front();
    }
  }

  void odomCallback(const OdomPtr& odom) {
    ImuPtr imu;
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      odom_history_.push_back(odom);
      prune(odom_history_);
      imu = nearestMessage(imu_history_, odom->header.stamp, max_imu_age_);
    }

    if (!publish_state_on_odom_) {
      return;
    }
    if (use_imu_roll_pitch_ && !imu) {
      ROS_WARN_THROTTLE(2.0,
                        "Waiting for IMU close to odometry timestamp; state "
                        "publication is held.");
      return;
    }

    tf2::Transform target_to_sensor;
    if (!sensorPose(*odom, imu, odom->header.stamp, sensor_frame_,
                    target_to_sensor)) {
      return;
    }
    publishState(*odom, imu, odom->header.stamp, target_to_sensor);
  }

  void imuCallback(const ImuPtr& imu) {
    if (!finiteQuaternion(imu->orientation)) {
      ROS_WARN_THROTTLE(2.0, "Ignoring IMU message with invalid orientation.");
      return;
    }
    std::lock_guard<std::mutex> lock(history_mutex_);
    imu_history_.push_back(imu);
    prune(imu_history_);
  }

  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud) {
    const ros::Time cloud_stamp =
        cloud->header.stamp.isZero() ? ros::Time::now() : cloud->header.stamp;

    OdomPtr odom;
    ImuPtr imu;
    {
      std::lock_guard<std::mutex> lock(history_mutex_);
      odom = nearestMessage(odom_history_, cloud_stamp, max_odom_age_);
      imu = nearestMessage(imu_history_, cloud_stamp, max_imu_age_);
    }

    if (!odom) {
      ROS_WARN_THROTTLE(2.0,
                        "Dropping LiDAR cloud: no odometry within %.3f s.",
                        max_odom_age_);
      return;
    }
    if (use_imu_roll_pitch_ && !imu) {
      ROS_WARN_THROTTLE(2.0,
                        "Dropping LiDAR cloud: no IMU orientation within "
                        "%.3f s.",
                        max_imu_age_);
      return;
    }
    if (cloud->header.frame_id.empty()) {
      ROS_WARN_THROTTLE(2.0, "Dropping LiDAR cloud with an empty frame_id.");
      return;
    }

    tf2::Transform target_to_cloud;
    if (!sensorPose(*odom, imu, cloud_stamp, cloud->header.frame_id,
                    target_to_cloud)) {
      return;
    }

    sensor_msgs::PointCloud2 registered_cloud;
    const geometry_msgs::Transform transform_message =
        tf2::toMsg(target_to_cloud);
    pcl_ros::transformPointCloud(target_frame_, transform_message, *cloud,
                                 registered_cloud);
    registered_cloud.header.stamp = cloud_stamp;
    registered_cloud.header.frame_id = target_frame_;
    registered_cloud_publisher_.publish(registered_cloud);

    tf2::Transform target_to_sensor = target_to_cloud;
    if (cloud->header.frame_id != sensor_frame_) {
      if (!sensorPose(*odom, imu, cloud_stamp, sensor_frame_,
                      target_to_sensor)) {
        return;
      }
    }
    publishState(*odom, imu, cloud_stamp, target_to_sensor);
  }

  void terrainCallback(const sensor_msgs::PointCloud2ConstPtr& terrain) {
    if (!adjust_z_from_terrain_) {
      return;
    }

    double sensor_x = 0.0;
    double sensor_y = 0.0;
    {
      std::lock_guard<std::mutex> lock(terrain_mutex_);
      if (!have_latest_sensor_position_) {
        return;
      }
      sensor_x = latest_sensor_x_;
      sensor_y = latest_sensor_y_;
    }

    pcl::PointCloud<pcl::PointXYZI> cloud;
    pcl::fromROSMsg(*terrain, cloud);
    std::vector<double> ground_heights;
    ground_heights.reserve(cloud.size());
    const double radius_squared = terrain_radius_ * terrain_radius_;
    for (const pcl::PointXYZI& point : cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
          !std::isfinite(point.z) || !std::isfinite(point.intensity)) {
        continue;
      }
      const double dx = point.x - sensor_x;
      const double dy = point.y - sensor_y;
      if (dx * dx + dy * dy <= radius_squared &&
          point.intensity < terrain_ground_intensity_threshold_) {
        ground_heights.push_back(point.z);
      }
    }

    if (static_cast<int>(ground_heights.size()) < terrain_min_points_) {
      return;
    }
    const auto middle = ground_heights.begin() + ground_heights.size() / 2;
    std::nth_element(ground_heights.begin(), middle, ground_heights.end());
    const double desired_base_z = *middle + base_height_above_ground_;

    std::lock_guard<std::mutex> lock(terrain_mutex_);
    if (!have_terrain_adjusted_z_) {
      terrain_adjusted_z_ = desired_base_z;
      have_terrain_adjusted_z_ = true;
      ROS_INFO("Terrain-relative Z initialized at %.3f m.",
               terrain_adjusted_z_);
      return;
    }
    const double limited_error =
        std::max(-terrain_max_z_step_,
                 std::min(desired_base_z - terrain_adjusted_z_,
                          terrain_max_z_step_));
    terrain_adjusted_z_ += terrain_z_smoothing_ * limited_error;
  }

  bool sensorPose(const nav_msgs::Odometry& odom,
                  const ImuPtr& imu,
                  const ros::Time& stamp,
                  const std::string& requested_sensor_frame,
                  tf2::Transform& target_to_sensor) {
    if (!finiteQuaternion(odom.pose.pose.orientation)) {
      ROS_WARN_THROTTLE(2.0, "Odometry orientation is invalid.");
      return false;
    }

    const std::string odom_frame = odom.header.frame_id;
    if (odom_frame.empty()) {
      ROS_WARN_THROTTLE(2.0, "Odometry frame_id is empty.");
      return false;
    }
    if (!odom.child_frame_id.empty() && odom.child_frame_id != base_frame_) {
      ROS_WARN_THROTTLE(5.0,
                        "Odometry child frame is '%s', expected '%s'. Pose is "
                        "still treated as the base pose.",
                        odom.child_frame_id.c_str(), base_frame_.c_str());
    }

    double odom_roll = 0.0;
    double odom_pitch = 0.0;
    double odom_yaw = 0.0;
    tf2::Matrix3x3(normalizedQuaternion(odom.pose.pose.orientation))
        .getRPY(odom_roll, odom_pitch, odom_yaw);

    double roll = odom_roll;
    double pitch = odom_pitch;
    if (use_imu_roll_pitch_) {
      if (!imu || !finiteQuaternion(imu->orientation)) {
        return false;
      }
      double imu_roll = 0.0;
      double imu_pitch = 0.0;
      double imu_yaw_unused = 0.0;
      tf2::Matrix3x3(normalizedQuaternion(imu->orientation))
          .getRPY(imu_roll, imu_pitch, imu_yaw_unused);
      roll = imu_roll_sign_ * imu_roll + imu_roll_offset_;
      pitch = imu_pitch_sign_ * imu_pitch + imu_pitch_offset_;
    }

    tf2::Quaternion base_orientation;
    base_orientation.setRPY(roll, pitch, odom_yaw);
    base_orientation.normalize();

    const auto& position = odom.pose.pose.position;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
        !std::isfinite(position.z)) {
      ROS_WARN_THROTTLE(2.0, "Odometry position is invalid.");
      return false;
    }
    double base_z = position.z;
    if (adjust_z_from_terrain_) {
      std::lock_guard<std::mutex> lock(terrain_mutex_);
      if (have_terrain_adjusted_z_) {
        base_z = terrain_adjusted_z_;
      }
    }
    const tf2::Transform odom_to_base(
        base_orientation, tf2::Vector3(position.x, position.y, base_z));

    tf2::Transform target_to_odom = tf2::Transform::getIdentity();
    tf2::Transform base_to_sensor = tf2::Transform::getIdentity();
    try {
      if (target_frame_ != odom_frame) {
        const geometry_msgs::TransformStamped transform =
            tf_buffer_.lookupTransform(target_frame_, odom_frame, stamp,
                                       ros::Duration(tf_timeout_));
        tf2::fromMsg(transform.transform, target_to_odom);
      }
      if (requested_sensor_frame != base_frame_) {
        const geometry_msgs::TransformStamped transform =
            tf_buffer_.lookupTransform(base_frame_, requested_sensor_frame,
                                       stamp, ros::Duration(tf_timeout_));
        tf2::fromMsg(transform.transform, base_to_sensor);
      }
    } catch (const tf2::TransformException& error) {
      ROS_WARN_THROTTLE(2.0, "Cannot build outdoor sensor pose: %s",
                        error.what());
      return false;
    }

    target_to_sensor = target_to_odom * odom_to_base * base_to_sensor;
    return true;
  }

  void publishState(const nav_msgs::Odometry& source_odom,
                    const ImuPtr& imu,
                    const ros::Time& stamp,
                    const tf2::Transform& target_to_sensor) {
    nav_msgs::Odometry state;
    state.header.stamp = stamp;
    state.header.frame_id = target_frame_;
    state.child_frame_id = state_child_frame_;
    state.pose.pose.position.x = target_to_sensor.getOrigin().x();
    state.pose.pose.position.y = target_to_sensor.getOrigin().y();
    state.pose.pose.position.z = target_to_sensor.getOrigin().z();
    state.pose.pose.orientation = tf2::toMsg(target_to_sensor.getRotation());
    state.pose.covariance = source_odom.pose.covariance;
    state.twist = source_odom.twist;
    if (imu) {
      state.twist.twist.angular.x = imu->angular_velocity.x;
      state.twist.twist.angular.y = imu->angular_velocity.y;
    }
    state_publisher_.publish(state);

    {
      std::lock_guard<std::mutex> lock(terrain_mutex_);
      latest_sensor_x_ = target_to_sensor.getOrigin().x();
      latest_sensor_y_ = target_to_sensor.getOrigin().y();
      have_latest_sensor_position_ = true;
    }

    if (publish_sensor_tf_) {
      geometry_msgs::TransformStamped transform;
      transform.header = state.header;
      transform.child_frame_id = state_child_frame_;
      transform.transform = tf2::toMsg(target_to_sensor);
      tf_broadcaster_.sendTransform(transform);
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Subscriber odom_subscriber_;
  ros::Subscriber imu_subscriber_;
  ros::Subscriber cloud_subscriber_;
  ros::Subscriber terrain_subscriber_;
  ros::Publisher state_publisher_;
  ros::Publisher registered_cloud_publisher_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;

  std::mutex history_mutex_;
  std::deque<OdomPtr> odom_history_;
  std::deque<ImuPtr> imu_history_;

  std::mutex terrain_mutex_;
  bool have_latest_sensor_position_ = false;
  bool have_terrain_adjusted_z_ = false;
  double latest_sensor_x_ = 0.0;
  double latest_sensor_y_ = 0.0;
  double terrain_adjusted_z_ = 0.0;

  std::string odom_topic_;
  std::string imu_topic_;
  std::string cloud_topic_;
  std::string state_topic_;
  std::string registered_cloud_topic_;
  std::string terrain_topic_;
  std::string target_frame_;
  std::string base_frame_;
  std::string sensor_frame_;
  std::string state_child_frame_;

  bool use_imu_roll_pitch_ = true;
  bool publish_sensor_tf_ = true;
  bool publish_state_on_odom_ = true;
  bool adjust_z_from_terrain_ = true;
  double imu_roll_sign_ = 1.0;
  double imu_pitch_sign_ = 1.0;
  double imu_roll_offset_ = 0.0;
  double imu_pitch_offset_ = 0.0;
  double max_odom_age_ = 0.15;
  double max_imu_age_ = 0.15;
  double history_duration_ = 2.0;
  double tf_timeout_ = 0.10;
  double base_height_above_ground_ = 0.30;
  double terrain_radius_ = 0.8;
  double terrain_ground_intensity_threshold_ = 0.10;
  int terrain_min_points_ = 20;
  double terrain_z_smoothing_ = 0.20;
  double terrain_max_z_step_ = 0.20;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "outdoorSensorInterface");
  OutdoorSensorInterface interface;
  ros::AsyncSpinner spinner(3);
  spinner.start();
  ros::waitForShutdown();
  return 0;
}

