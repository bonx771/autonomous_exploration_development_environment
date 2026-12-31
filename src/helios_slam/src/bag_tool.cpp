// helios_slam_bag BAG OUT_DIR LIDAR_YAML [topic] [threads]: builds the map from a recorded bag, no ROS master needed.
#include <rosbag/bag.h>
#include <rosbag/view.h>

#include <chrono>
#include <fstream>
#include <sstream>

#include "helios_slam/output.h"
#include "helios_slam/ros_scan.h"
using namespace helios;
int main(int argc, char** argv) {
  if (argc < 4) { std::printf("usage: helios_slam_bag BAG OUT_DIR LIDAR_YAML [topic=/rslidar_points] [threads=6]\n"); return 2; }
  const std::string topic = argc > 4 ? argv[4] : "/rslidar_points";
  Params p;
  p.threads = argc > 5 ? std::atoi(argv[5]) : 6;
  Slam slam(p);
  ScanFilter f;
  {
    std::ifstream y(argv[3]);
    std::string line;
    const std::string key = "ring_elevation_offset_deg:";
    while (std::getline(y, line)) {
      if (line.compare(0, key.size(), key) != 0) continue;
      std::string v = line.substr(key.size());
      for (char& c : v) if (c == '[' || c == ']' || c == ',') c = ' ';
      std::istringstream s(v);
      for (double d; s >> d;) f.ring_offset_deg.push_back(d);
    }
  }
  std::printf("ring correction: %zu lines\n", f.ring_offset_deg.size());
  std::vector<ScanPoint> scan;
  int n = 0, lost = 0;
  rosbag::Bag bag(argv[1]);
  rosbag::View view(bag, rosbag::TopicQuery(topic));
  for (const auto& m : view) {
    const auto c = m.instantiate<sensor_msgs::PointCloud2>();
    if (!c || c->header.stamp.isZero() || !convertScan(*c, f, &scan) || scan.size() < 200) continue;
    const FrameInfo r = slam.addScan(c->header.stamp.toSec(), scan);
    lost += !r.ok;
    if (r.keyframe) slam.closeLoops();
    if (++n % 500 == 0) { std::printf("%d / %u scans, %.0f m, %zu loops, %d lost\n", n, view.size(), slam.travel(), slam.loops().size(), lost); std::fflush(stdout); }
  }
  if (n < 2) { std::printf("no usable scans on %s\n", topic.c_str()); return 1; }
  std::printf("final pass over all revisited places...\n");
  slam.refineLoops(6.0);
  const std::string d = newRunDir(argv[2]);
  size_t pts = 0;
  bool map_2d = false;
  const auto t0 = std::chrono::steady_clock::now();
  if (d.empty() || !saveRun(slam, d, 0.10, 3, Map2DParams(), &pts, &map_2d)) {
    if (!d.empty() && pts == 0) std::printf("nothing to save: the robot moved only %.1f m\n", slam.travel());
    else std::printf("cannot write to %s\n", argv[2]);
    return 1;
  }
  if (!map_2d) std::printf("the 2D map could not be made\n");
  std::printf("saved in %.1f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  std::printf("%d scans, %d lost, %.0f m, %zu loops, %zu points -> %s\n", n, lost, slam.travel(), slam.loops().size(), pts, d.c_str());
  return 0;
}
