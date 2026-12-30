# Repository liên quan

Mọi link đã mở được ngày 2026-12-30. "Đã đọc mã" nghĩa là đã clone và đọc phần liên quan.

## Nguồn gốc của repo này

| Repository | Quan hệ | Ghi chú |
|---|---|---|
| [HongbiaoZ/autonomous_exploration_development_environment](https://github.com/HongbiaoZ/autonomous_exploration_development_environment) | **Upstream** | Nhánh gồm `noetic`, `humble`, `jazzy`, `lyrical`; đã diff `noetic@bf0cba7` |
| [jizhang-cmu/ground_based_autonomy_basic](https://github.com/jizhang-cmu/ground_based_autonomy_basic) | Dự án gốc mà upstream fork | |
| [jizhang-cmu/autonomy_stack_mecanum_wheel_platform](https://github.com/jizhang-cmu/autonomy_stack_mecanum_wheel_platform) | Hệ CMU đầy đủ, có nhánh `jazzy` | Tham khảo cách gắn SLAM |
| [ros-drivers/joystick_drivers](https://github.com/ros-drivers/joystick_drivers) | Bản chép trong `src/` | |
| [DataspeedInc/velodyne_simulator](https://bitbucket.org/DataspeedInc/velodyne_simulator) | Bản chép trong `src/` | |

Remote của workspace này: [bonx771/autonomous_exploration_development_environment](https://github.com/bonx771/autonomous_exploration_development_environment), nhánh `main` (VERIFIED `git remote -v`).

Repo liên quan trên cùng máy: `warthog` → `bonx771/warthog_main`; `warthog_full` → `bonx771/warthog_full`; `slam_3d` → `svcuong/slam_3d`.

## Phụ thuộc khi chạy

| Repository | Vai trò | Ghi chú |
|---|---|---|
| [RoboSense-LiDAR/rslidar_sdk](https://github.com/RoboSense-LiDAR/rslidar_sdk) | Driver LiDAR | Bản đang dùng đã sửa, ở `/home/cuong/warthog_full/src/warthog_slam/rslidar_sdk` |
| [HKUST-Aerial-Robotics/A-LOAM](https://github.com/HKUST-Aerial-Robotics/A-LOAM) | Lập bản đồ | Bản đang dùng đã sửa, ở `/home/cuong/warthog_full/src/warthog_slam/A-LOAM`; khác biệt ở [04, mục 6](../04_SLAM_ALGORITHM.md) |
| [cra-ros-pkg/robot_localization](https://github.com/cra-ros-pkg/robot_localization) | EKF | |
| [warthog-cpr/warthog](https://github.com/warthog-cpr/warthog) | Mô tả và điều khiển Warthog | |

## Ứng viên SLAM và công cụ

| Repository | Ghi chú |
|---|---|
| [PRBonn/kinematic-icp](https://github.com/PRBonn/kinematic-icp) | Đã đọc README: Humble, Iron, Jazzy; yêu cầu chuyển động phẳng |
| [PRBonn/kiss-icp](https://github.com/PRBonn/kiss-icp) | LiDAR odometry thuần |
| [koide3/glim](https://github.com/koide3/glim) | |
| [koide3/glim_ext](https://github.com/koide3/glim_ext) | Đã đọc README: có module GNSS, ScanContext; ghi rõ mã chưa hoàn thiện |
| [hku-mars/FAST_LIO](https://github.com/hku-mars/FAST_LIO) | Nhánh `ROS2` |
| [TixiaoShan/LIO-SAM](https://github.com/TixiaoShan/LIO-SAM) | Nhánh `ros2` |
| [uc-vision/liorf](https://github.com/uc-vision/liorf) | Biến thể LIO-SAM, hỗ trợ IMU 6 trục và RoboSense |
| [MichaelGrupp/evo](https://github.com/MichaelGrupp/evo) | Đánh giá ATE/RPE |
| [realsenseai/realsense-ros](https://github.com/realsenseai/realsense-ros) | Driver D455 |
| [KumarRobotics/ublox](https://github.com/KumarRobotics/ublox) | Driver u-blox, chưa đánh giá với ZED-F9P |
