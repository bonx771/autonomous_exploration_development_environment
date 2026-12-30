# 00. Tổng quan dự án

Cập nhật: 2026-12-30. Phiên bản tài liệu: 1.1, viết cho workspace `/home/cuong/autonomous_exploration_development_environment` trên Jetson của xe. Bản gốc 1.0 viết cho repo `slam_3d` trên máy PC, còn giữ ở `/home/cuong/slam_3d/claude_rule`.

## Quy ước trạng thái (dùng trong toàn bộ `claude_rule/`)

| Nhãn | Nghĩa |
|---|---|
| **VERIFIED** | Đã kiểm tra trực tiếp: đọc trong mã, đo từ log hoặc trên xe, hoặc đã chạy |
| **INFERRED** | Suy luận từ mã/tài liệu, chưa xác nhận bằng thực nghiệm |
| **PLANNED** | Định hướng, chưa tồn tại trong repo |
| **NEED VERIFICATION** | Thiếu dữ liệu; phải kiểm tra trên xe hoặc với nhà sản xuất |

## 1. Repo này là gì

> **Repo điều hướng ngoài trời cho Clearpath Warthog thật, viết bằng ROS 1 Noetic. KHÔNG có SLAM trực tuyến và CHƯA có định vị LiDAR trên bản đồ:** `map → odom` là hằng số trong launch. (VERIFIED)

- Remote `origin`: `bonx771/autonomous_exploration_development_environment`, nhánh `main`. Nguồn gốc: bộ khung CMU, nhánh `noetic`, commit `bf0cba7`; nguồn gốc từng package ở [05_SOURCE_CODE_MAP.md](05_SOURCE_CODE_MAP.md).
- Bài toán giải quyết: từ pose EKF và scan LiDAR, phân tích địa hình, tránh vật cản, bám đường và chạy nhiệm vụ nhiều waypoint, có tìm đường vòng qua tường trên bản đồ 2D.
- SLAM duy nhất được gọi tới là **A-LOAM** trong `/home/cuong/warthog_full`, chỉ để quét bản đồ ngoại tuyến.
- Bộ định vị LiDAR (`lidar_localization`) và planner trên đồ thị (`route_planner`) nằm ở repo khác, `/home/cuong/slam_3d/src`, **chưa đưa vào đây** và chưa chạy trên xe. Kế hoạch: [PROMPT_JETSON_DINH_VI_LIDAR.md](../PROMPT_JETSON_DINH_VI_LIDAR.md).

## 2. Mục tiêu nghiên cứu

1. Định vị, dẫn đường GNSS/waypoint.
2. Lập bản đồ và định vị bằng SLAM 3D.
3. Nhận thức môi trường bằng LiDAR và camera.
4. Nhận diện, theo dõi đối tượng bằng AI.
5. Hợp nhất đa cảm biến.
6. Điều hướng, tránh vật cản.

## 3. Hiện trạng theo chức năng

| Chức năng | Trạng thái | Ở đâu |
|---|---|---|
| Wheel + IMU odometry 2D | Có, **ngoài repo** (VERIFIED) | EKF trong `outdoor_waypoint_nav`, workspace `warthog` |
| Khử méo và đăng ký scan theo pose EKF | Có (VERIFIED) | `velicle_outdoor` |
| Phân tích địa hình, bù dốc | Có (VERIFIED) | `terrain_analysis` |
| Tránh vật cản theo footprint | Có (VERIFIED) | `local_planner` |
| Nhiệm vụ nhiều waypoint | Có (VERIFIED) | `waypoint_mission` |
| Tìm đường vòng qua tường | Có trên bản đồ 2D (VERIFIED mã và unit test) | `routePlanner` trong `waypoint_mission` |
| Lập bản đồ | Thủ công, ngoại tuyến, qua A-LOAM ngoài | [08_BUILD_DEPLOY.md](08_BUILD_DEPLOY.md) |
| Định vị trên bản đồ | **Không có ở đây**; bản mô phỏng ở `slam_3d` | – |
| GNSS | Có `gps_pkg` ở workspace `warthog`, launch outdoor không dùng | – |
| Camera, AI | Không có trong repo | – |

## 4. Nền tảng

| | Mục tiêu dự án | Hiện tại (VERIFIED) |
|---|---|---|
| OS | Ubuntu 24.04 | Ubuntu 20.04.6, aarch64, L4T R35.6.1 |
| Middleware | ROS 2 Jazzy | ROS 1 Noetic, 100% mã ROS 1 |
| Máy tính | Jetson Orin NX / AGX Orin | Jetson AGX Orin Developer Kit |

## 5. Các workspace liên quan trên máy này

| Đường dẫn | Vai trò |
|---|---|
| `/home/cuong/autonomous_exploration_development_environment` | **Workspace này** |
| `/home/cuong/warthog` | Workspace nền: EKF, IMU, driver LiDAR, `navigation`, mô tả xe. Có thêm `warthog_campus_navigation` là **bản chép** mã của workspace này cho `final_3D.launch` |
| `/home/cuong/warthog_full` | `aloam_velodyne`, mã nguồn `rslidar_sdk` |
| `/home/cuong/slam_3d` | Repo khác: bản trước của mã này cộng `lidar_localization`, `route_planner` |

Sửa ở đây **không** tự lan sang `warthog_campus_navigation` hay `slam_3d`, và ngược lại.

## 6. Nên đọc gì tiếp

- Kiến trúc: [03_SYSTEM_ARCHITECTURE.md](03_SYSTEM_ARCHITECTURE.md)
- Tìm mã: [05_SOURCE_CODE_MAP.md](05_SOURCE_CODE_MAP.md)
- Lỗi đang tồn tại: [11_KNOWN_ISSUES.md](11_KNOWN_ISSUES.md) — **đọc trước khi chạy xe**
- Việc kế tiếp: [12_DEVELOPMENT_ROADMAP.md](12_DEVELOPMENT_ROADMAP.md)
