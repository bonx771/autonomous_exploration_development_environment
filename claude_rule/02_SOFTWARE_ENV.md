# 02. Môi trường phần mềm

## 1. Jetson trên xe (VERIFIED 2026-12-30)

| Thành phần | Phiên bản |
|---|---|
| OS | Ubuntu 20.04.6, aarch64, L4T R35.6.1 |
| ROS | 1 Noetic (`/opt/ros/noetic`), chạy trực tiếp, không Docker |
| GCC / CMake | 9.4.0 / 3.16.3 |
| Python | 3.8.10 |
| PCL / OpenCV / Eigen / Ceres | 1.10.0 / 4.5.4 / 3.3.7 / 1.14.0 |
| CUDA | 11.4 có sẵn, repo không dùng |
| GTSAM, `evo` | Chưa cài |

## 2. Thứ tự workspace

```text
/opt/ros/noetic  <-  /home/cuong/warthog/devel  <-  workspace này
```

- VERIFIED từ `devel/_setup_util.py`: chỉ cần `source devel/setup.bash` của workspace này là có cả `warthog`.
- `/home/cuong/warthog_full` **không** nằm trong chuỗi, nên `aloam_velodyne` không tìm thấy. Quét bản đồ phải source thêm, xem [08, mục 7](08_BUILD_DEPLOY.md).
- `~/.bashrc` chỉ source `warthog_full` rồi `warthog`. Terminal mới **chưa** thấy workspace này; vào thư mục workspace rồi gõ `sb` (alias của `source devel/setup.bash`).
- `~/.bashrc` đặt `ROS_MASTER_URI=http://192.168.166.1:11311`: mọi lệnh ROS trong terminal mặc định đi thẳng tới **xe thật**.

## 3. Phụ thuộc nằm ngoài repo

| Package | Dùng cho | Ở đâu (VERIFIED bằng `rospack find`) |
|---|---|---|
| `outdoor_waypoint_nav`, `robot_localization` | EKF | `/home/cuong/warthog/src` |
| `imu_pkg` | IMU | `/home/cuong/warthog/src` |
| `rslidar_sdk` | Driver LiDAR | `/home/cuong/warthog/src/lidar_pkg`, symlink tới `/home/cuong/warthog_full/src/warthog_slam/rslidar_sdk` |
| `map_server` | Bản đồ 2D | `/home/cuong/warthog/src/navigation` |
| `warthog_description`, `warthog_control`, `warthog_gazebo` | Mô tả xe, mô phỏng | `/home/cuong/warthog/src` |
| `aloam_velodyne` | Lập bản đồ | `/home/cuong/warthog_full/src/warthog_slam/A-LOAM` |

Các gói ROS từ apt (`pcl_ros`, `rviz`, `gazebo_ros`, `tf2_geometry_msgs`, …) đã cài đủ.

`rslidar_sdk` được build ở cả `warthog` và `warthog_full`; bản mà workspace này chạy là bản trong `warthog/devel`.

## 4. Chuẩn biên dịch trong repo

| Package | Chuẩn | Build type |
|---|---|---|
| Package CMU có mã C++ | Mặc định của compiler | `Release` đặt trong CMakeLists |
| `velicle_outdoor`, `waypoint_mission` | C++14, `-Wall -Wextra` | **Không đặt**; bản build hiện tại đang chạy **không có tối ưu** (KI-10) |

## 5. Nền tảng mục tiêu (PLANNED)

| Thành phần | Ghi chú |
|---|---|
| Ubuntu 24.04 + ROS 2 Jazzy | Repo hiện tại không chạy trên đó |
| JetPack 7.2 | NVIDIA công bố nền Ubuntu 24.04 và hỗ trợ họ Orin |
| `rslidar_sdk` cho Jazzy | Có trên docs.ros.org, bản 1.5.20 |

Nguồn: [references/TECHNICAL_DOCS.md](references/TECHNICAL_DOCS.md). Nâng JetPack là cài lại máy đang điều khiển xe: không làm khi chưa có máy dự phòng.

## 6. Quy tắc

Không cài, nâng cấp hoặc đổi phiên bản dependency khi chưa đánh giá theo mục 10 của [09_DEVELOPMENT_RULES.md](09_DEVELOPMENT_RULES.md).
