// ROS node around the SLAM core. Topic names match the A-LOAM launch so RViz and the
// existing tools keep working; /laser_cloud_map and /aft_mapped_path are loop-corrected.
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/Marker.h>

#include <atomic>
#include <condition_variable>
#include <csignal>
#include <deque>
#include <memory>
#include <thread>

#include "helios_slam/output.h"
#include "helios_slam/ros_scan.h"

using namespace helios;

namespace {
volatile std::sig_atomic_t g_stop = 0;
void onSignal(int) { g_stop = 1; }

sensor_msgs::PointCloud2 toMsg(const Cloud& c, const std::string& frame, const ros::Time& t) {
  sensor_msgs::PointCloud2 m;
  m.header.frame_id = frame;
  m.header.stamp = t;
  m.height = 1;
  m.width = c.size();
  m.point_step = 12;
  m.row_step = 12 * c.size();
  m.is_dense = true;
  const char* names[3] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i) {
    sensor_msgs::PointField f;
    f.name = names[i];
    f.offset = 4 * i;
    f.datatype = sensor_msgs::PointField::FLOAT32;
    f.count = 1;
    m.fields.push_back(f);
  }
  m.data.resize(m.row_step);
  if (!c.empty()) std::memcpy(m.data.data(), c.data(), m.data.size());
  return m;
}
geometry_msgs::Pose toMsg(const Pose& p) {
  geometry_msgs::Pose m;
  m.position.x = p.p.x(); m.position.y = p.p.y(); m.position.z = p.p.z();
  m.orientation.x = p.q.x(); m.orientation.y = p.q.y(); m.orientation.z = p.q.z(); m.orientation.w = p.q.w();
  return m;
}
}  // namespace

class Node {
 public:
  Node() : pnh_("~") {
    Params p;
    pnh_.param("threads", p.threads, p.threads);
    pnh_.param("deskew", p.deskew, p.deskew);
    pnh_.param("max_range", p.max_range, p.max_range);
    pnh_.param("window_travel", p.window_travel, p.window_travel);
    pnh_.param("map_update_distance", p.map_update_dist, p.map_update_dist);
    pnh_.param("keyframe_distance", p.kf_dist, p.kf_dist);
    pnh_.param("loop_closure", p.loop, p.loop);
    pnh_.param("loop_radius", p.loop_radius, p.loop_radius);
    pnh_.param("loop_radius_max", p.loop_radius_max, p.loop_radius_max);
    pnh_.param("loop_min_travel", p.loop_min_travel, p.loop_min_travel);
    pnh_.param("loop_min_agree", p.loop_min_agree, p.loop_min_agree);
    pnh_.param("minimum_range", filter_.min_range, filter_.min_range);
    pnh_.param("horizontal_angle_min_deg", filter_.angle_min_deg, filter_.angle_min_deg);
    pnh_.param("horizontal_angle_max_deg", filter_.angle_max_deg, filter_.angle_max_deg);
    pnh_.param("scan_period", filter_.scan_period, filter_.scan_period);
    pnh_.param("ring_elevation_offset_deg", filter_.ring_offset_deg, std::vector<double>());
    pnh_.param<std::string>("map_frame", frame_, "camera_init");
    pnh_.param<std::string>("lidar_frame", child_, "aft_mapped");
    pnh_.param("display_voxel", display_voxel_, 0.25);
    pnh_.param("save_voxel", save_voxel_, 0.10);
    pnh_.param("min_hits", min_hits_, 3);
    pnh_.param("map_2d_resolution", map_2d_.resolution, map_2d_.resolution);
    pnh_.param("map_2d_min_height", map_2d_.min_height, map_2d_.min_height);
    pnh_.param("map_2d_max_height", map_2d_.max_height, map_2d_.max_height);
    pnh_.param<std::string>("save_dir", save_dir_, "");
    pnh_.param("save_on_exit", save_on_exit_, true);
    slam_.reset(new Slam(p));
    loop_on_ = p.loop;

    pub_odom_ = nh_.advertise<nav_msgs::Odometry>("aft_mapped_to_init", 50);
    pub_path_ = nh_.advertise<nav_msgs::Path>("aft_mapped_path", 1, true);
    pub_scan_ = nh_.advertise<sensor_msgs::PointCloud2>("helios_cloud_registered", 5);
    pub_map_ = nh_.advertise<sensor_msgs::PointCloud2>("laser_cloud_map", 1, true);
    pub_status_ = pnh_.advertise<std_msgs::String>("status", 5, true);
    pub_loops_ = pnh_.advertise<visualization_msgs::Marker>("loops", 1, true);
    srv_ = pnh_.advertiseService("save_map", &Node::onSave, this);
    sub_ = nh_.subscribe("points", 20, &Node::onScan, this, ros::TransportHints().tcpNoDelay());
    front_ = std::thread(&Node::frontLoop, this);
    back_ = std::thread(&Node::backLoop, this);
    ROS_INFO("helios_slam: LiDAR only, deskew %s, loop closure %s, ring correction %s, %d threads", p.deskew ? "on" : "off", p.loop ? "on" : "off",
             filter_.ring_offset_deg.empty() ? "off" : "on", p.threads);
  }
  ~Node() { stop(); }

  void stop() {
    if (stopping_.exchange(true)) return;
    cv_.notify_all();
    front_.join();
    back_.join();
    if (save_on_exit_ && slam_->travel() > 5.0) { std::string msg; save(&msg); }
  }

 private:
  void onScan(const sensor_msgs::PointCloud2ConstPtr& m) {
    std::lock_guard<std::mutex> l(qm_);
    queue_.push_back(m);
    // Behind by more than half a second: skip ahead evenly instead of falling further back.
    if (queue_.size() > 10) {
      std::deque<sensor_msgs::PointCloud2ConstPtr> q;
      for (size_t i = 1; i < queue_.size(); i += 2) q.push_back(queue_[i]);
      dropped_ += int(queue_.size() - q.size());
      queue_.swap(q);
      ROS_WARN_THROTTLE(5.0, "helios_slam: cannot keep up, %d scans skipped so far", int(dropped_));
    }
    cv_.notify_one();
  }

  void frontLoop() {
    std::vector<ScanPoint> scan;
    while (!stopping_) {
      sensor_msgs::PointCloud2ConstPtr m;
      {
        std::unique_lock<std::mutex> l(qm_);
        cv_.wait_for(l, std::chrono::milliseconds(200), [&] { return stopping_ || !queue_.empty(); });
        if (stopping_) return;
        if (queue_.empty()) continue;
        m = queue_.front();
        queue_.pop_front();
      }
      if (m->header.stamp.isZero()) continue;  // the driver's first scan after start-up is incomplete
      if (!convertScan(*m, filter_, &scan)) { ROS_ERROR_THROTTLE(5.0, "helios_slam: cloud has no x/y/z fields"); continue; }
      if (scan.size() < 200) { ROS_WARN_THROTTLE(5.0, "helios_slam: only %zu valid points in the scan", scan.size()); continue; }
      const FrameInfo r = slam_->addScan(m->header.stamp.toSec(), scan);
      ++scans_;
      ms_ = 0.95 * ms_ + 0.05 * r.ms;
      if (!r.ok) { ++lost_; ROS_WARN_THROTTLE(1.0, "helios_slam: scan does not fit the map (fit %.2f). Slow down or stop.", r.inlier); }
      fit_ = r.inlier;
      publishPose(m->header.stamp);
      if (r.keyframe || pub_scan_.getNumSubscribers()) publishScan(m->header.stamp);
    }
  }

  void publishPose(const ros::Time& t) {
    const Pose p = slam_->globalPose();
    nav_msgs::Odometry o;
    o.header.stamp = t;
    o.header.frame_id = frame_;
    o.child_frame_id = child_;
    o.pose.pose = toMsg(p);
    pub_odom_.publish(o);
    geometry_msgs::TransformStamped tf;
    tf.header = o.header;
    tf.child_frame_id = child_;
    tf.transform.translation.x = p.p.x(); tf.transform.translation.y = p.p.y(); tf.transform.translation.z = p.p.z();
    tf.transform.rotation = o.pose.pose.orientation;
    br_.sendTransform(tf);
  }
  void publishScan(const ros::Time& t) {
    if (!pub_scan_.getNumSubscribers()) return;
    const Pose p = slam_->globalPose();
    Cloud c = slam_->lastScan();
    for (V3f& x : c) x = (p * x.cast<double>()).cast<float>();
    pub_scan_.publish(toMsg(c, frame_, t));
  }

  // Loop closure and the display map live here so they never delay the front end.
  void backLoop() {
    int shown = 0, version = 0;
    ros::WallTime last_map(0), last_status(0);
    struct Vox { V3f p; };
    std::unordered_map<uint64_t, V3f> vox;
    while (!stopping_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      if (loop_on_) {
        const int n = slam_->closeLoops(&stopping_);
        if (n) {
          loops_ += n;
          ROS_INFO("helios_slam: %d loop(s) closed, %d in total, map corrected", n, int(loops_));
          publishLoops();
        }
      }
      if (stopping_) return;
      const ros::WallTime now = ros::WallTime::now();
      if ((now - last_map).toSec() > 2.0 && slam_->size() != shown) {
        last_map = now;
        if (slam_->version() != version) { version = slam_->version(); vox.clear(); shown = 0; }
        KeyFrame k;
        const float inv = float(1.0 / display_voxel_);
        while (!stopping_ && slam_->keyframe(shown, &k)) {
          ++shown;
          const Eigen::Matrix3f R = k.opt.q.toRotationMatrix().cast<float>();
          const V3f t = k.opt.p.cast<float>();
          for (const V3f& p : k.cloud) {
            const V3f x = R * p + t;
            const uint64_t key = (uint64_t(int(std::floor(x.x() * inv)) + (1 << 20)) << 42) | (uint64_t(int(std::floor(x.y() * inv)) + (1 << 20)) << 21) | uint64_t(int(std::floor(x.z() * inv)) + (1 << 20));
            vox.emplace(key, x);
          }
        }
        Cloud c;
        c.reserve(vox.size());
        for (const auto& v : vox) c.push_back(v.second);
        pub_map_.publish(toMsg(c, frame_, ros::Time::now()));
        nav_msgs::Path path;
        path.header.frame_id = frame_;
        path.header.stamp = ros::Time::now();
        for (const auto& p : slam_->path(true)) {
          geometry_msgs::PoseStamped s;
          s.header.frame_id = frame_;
          s.header.stamp.fromSec(p.first);
          s.pose = toMsg(p.second);
          path.poses.push_back(s);
        }
        pub_path_.publish(path);
      }
      if ((now - last_status).toSec() > 1.0) {
        last_status = now;
        const Pose p = slam_->globalPose();
        char b[256];
        std::snprintf(b, sizeof b, "scans=%d skipped=%d lost=%d ms=%.0f fit=%.2f keyframes=%d travel=%.0f loops=%d x=%.1f y=%.1f z=%.1f",
                      int(scans_), int(dropped_), int(lost_), double(ms_), double(fit_), slam_->size(), slam_->travel(), int(loops_), p.p.x(), p.p.y(), p.p.z());
        std_msgs::String s;
        s.data = b;
        pub_status_.publish(s);
      }
    }
  }

  void publishLoops() {
    visualization_msgs::Marker m;
    m.header.frame_id = frame_;
    m.header.stamp = ros::Time::now();
    m.ns = "loops";
    m.type = visualization_msgs::Marker::LINE_LIST;
    m.action = visualization_msgs::Marker::ADD;
    m.pose.orientation.w = 1;
    m.scale.x = 0.3;
    m.color.r = 1; m.color.g = 0.2; m.color.b = 1; m.color.a = 1;
    const auto path = slam_->path(true);
    for (const Loop& l : slam_->loops()) {
      if (!l.active) continue;
      for (int i : {l.from, l.to}) {
        geometry_msgs::Point q;
        q.x = path[i].second.p.x(); q.y = path[i].second.p.y(); q.z = path[i].second.p.z() + (i == l.to ? 1.5 : 0.0);
        m.points.push_back(q);
      }
    }
    pub_loops_.publish(m);
  }

  bool save(std::string* msg) {
    std::lock_guard<std::mutex> l(save_m_);
    if (save_dir_.empty()) { *msg = "save_dir is not set"; return false; }
    if (slam_->size() < 2) { *msg = "nothing to save yet"; return false; }
    const std::string d = newRunDir(save_dir_);
    size_t n = 0;
    bool map_2d = false;
    if (d.empty() || !saveRun(*slam_, d, save_voxel_, min_hits_, map_2d_, &n, &map_2d)) {
      *msg = !d.empty() && n == 0 ? "nothing to save yet, drive a few metres first" : "could not write to " + save_dir_;
      std::fprintf(stderr, "helios_slam: %s\n", msg->c_str());
      return false;
    }
    *msg = "saved 3D map (" + std::to_string(n) + " points) and " + (map_2d ? "2D map" : "NO 2D map (no ground found)") + " to " + d;
    // Both maps or none: driving with the 3D map of one run and the 2D map of another is wrong.
    *msg += "; " + save_dir_ + "/latest " + (map_2d && linkLatest(d) ? "now points to it" : "was NOT changed");
    std::printf("helios_slam: %s\n", msg->c_str());  // rosout may already be gone on exit
    std::fflush(stdout);
    return true;
  }
  bool onSave(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& r) { r.success = save(&r.message); return true; }

  ros::NodeHandle nh_, pnh_;
  std::unique_ptr<Slam> slam_;
  ScanFilter filter_;
  std::string frame_, child_, save_dir_;
  double display_voxel_, save_voxel_;
  int min_hits_;
  Map2DParams map_2d_;
  bool save_on_exit_, loop_on_;
  ros::Publisher pub_odom_, pub_path_, pub_scan_, pub_map_, pub_status_, pub_loops_;
  ros::ServiceServer srv_;
  ros::Subscriber sub_;
  tf2_ros::TransformBroadcaster br_;
  std::mutex qm_, save_m_;
  std::condition_variable cv_;
  std::deque<sensor_msgs::PointCloud2ConstPtr> queue_;
  std::atomic<bool> stopping_{false};
  std::atomic<int> scans_{0}, dropped_{0}, lost_{0}, loops_{0};
  std::atomic<double> ms_{0}, fit_{0};
  std::thread front_, back_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "helios_slam", ros::init_options::NoSigintHandler);
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  {
    Node node;
    ros::AsyncSpinner spinner(2);
    spinner.start();
    while (ros::ok() && !g_stop) ros::WallDuration(0.05).sleep();
    spinner.stop();
    node.stop();
  }
  ros::shutdown();
  return 0;
}
