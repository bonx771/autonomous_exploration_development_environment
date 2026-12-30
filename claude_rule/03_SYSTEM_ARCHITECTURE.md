# 03. Kiến trúc hệ thống

Tài liệu kiến trúc trung tâm. Chi tiết topic ở [06_ROS_INTERFACE.md](06_ROS_INTERFACE.md), thuật toán ở [04_SLAM_ALGORITHM.md](04_SLAM_ALGORITHM.md).

## 1. Kiến trúc hiện tại (VERIFIED từ mã và launch)

### 1.1. Phiên chạy tự hành

```mermaid
flowchart LR
  subgraph EXT["Ngoài repo"]
    ENC["Warthog controller<br/>odom 20 Hz"]
    IMU["imu_node<br/>25 Hz"]
    LID["rslidar_sdk<br/>20 Hz"]
    EKF["EKF 2D<br/>robot_localization"]
    MUX["twist_mux + base"]
  end
  subgraph REPO["Workspace này"]
    OSI["outdoorSensorInterface<br/>khử méo + đăng ký"]
    TA["terrainAnalysis"]
    TAX["terrainAnalysisExt"]
    LP["localPlanner"]
    PF["pathFollower"]
    MM["waypointMissionManager"]
    RP["routePlanner"]
    BR["cmd_vel_safety_bridge"]
  end
  ENC -->|"vx, vy"| EKF
  IMU -->|"yaw"| EKF
  EKF -->|"x, y, yaw"| OSI
  IMU -->|"roll, pitch"| OSI
  LID --> OSI
  OSI -->|"/state_estimation"| TA & LP & PF & MM
  OSI -->|"/registered_scan"| TA & TAX
  TA -->|"terrain_map_raw"| OSI
  OSI -->|"/terrain_map"| LP & TAX
  RVIZ["RViz plugin"] -->|"/mission/plan_route"| RP
  RVIZ -->|"/mission/command"| MM
  MM -->|"/way_point"| LP
  LP -->|"/path"| PF
  LP -->|"plan_report"| MM
  PF -->|"cmd_vel_stamped"| BR
  MM -->|"run_permission"| BR
  BR -->|"motion_gate"| MM
  BR -->|"/cmd_vel"| MUX
```

**Điểm mấu chốt:** LiDAR chỉ *dùng* pose, không *sửa* pose. `map → odom` là hằng số, nên sai số odometry tích lũy không giới hạn và xe phải xuất phát đúng vị trí gốc.

### 1.1b. Tìm đường trên bản đồ 2D (VERIFIED từ mã và unit test)

```mermaid
flowchart LR
  PGM["maps/map_2D/map_2D.pgm"] --> MS["map_2D_server"]
  MS -->|"/map_2D"| RP["routePlanner"]
  RVIZ["RViz plugin hoặc<br/>mission_command.py --route"] -->|"/mission/plan_route"| RP
  RP -->|"waypoints + via"| RVIZ
  RVIZ -->|"START"| MM["waypointMissionManager"]
  MM -->|"từng /way_point"| REST["localPlanner … safety bridge"]
```

- `routePlanner` chỉ trả lời service, không phát topic và không làm xe chạy.
- Bản đồ 2D chỉ biết tường có lúc quét. Vật cản mới do `localPlanner` tránh; vật chặn hẳn lối đi thì xe đứng chờ, chưa tự tìm đường khác.
- Đường đi chỉ đúng khi pose đúng trên bản đồ: planner này **không** sửa được sai số định vị.

### 1.1c. Định vị LiDAR (PLANNED, mã ở `/home/cuong/slam_3d`)

`lidarLocalization` khớp `/registered_scan` với `pointcloud.ply` và phát `map → odom` thay TF tĩnh. Mới đạt trong mô phỏng trên máy khác. Trước khi ghép vào đây phải xử lý:

- `campus_navigation.launch` của `slam_3d` đặt tên node là `routePlanner`, **trùng** với `routePlanner` của `waypoint_mission`. roslaunch từ chối hai node cùng tên, nên phải truyền `run_map_2D:=false` xuống `system_campus_outdoor.launch` hoặc đổi tên một node.
- `MissionCommand.srv` và `MissionStatus.msg` ở đây có thêm trường `via`; phải build lại `route_planner` với bản này.

### 1.2. Phiên lập bản đồ (chạy riêng)

```mermaid
flowchart LR
  L["/rslidar_points"] --> A["A-LOAM (warthog_full)"]
  A -->|"/helios_cloud_registered"| B["rosbag"]
  B --> P["PCD → PLY<br/>CloudCompare, thủ công"]
  P --> M["maps/pointcloud.ply"]
  M -->|"chiếu 2D"| M2["maps/map_2D"]
  M --> V["visualizationTools"]
  V -->|"/overall_map, chỉ hiển thị"| R["RViz"]
```

### 1.3. Ánh xạ vào chuỗi SLAM chuẩn

| Khâu | Thực tế |
|---|---|
| Sensor Input | Có |
| Preprocessing | Có: lọc thân xe, lọc tia bị che, khử méo |
| Odometry | EKF bánh xe + IMU, ngoài repo; không có LiDAR odometry |
| Mapping | Chỉ bản đồ địa hình cục bộ; bản đồ toàn cục làm ngoại tuyến |
| Optimization | **Không có** |
| Map Output | PLY thủ công |

## 2. Phân chia module và phụ thuộc

```mermaid
flowchart TD
  VO["velicle_outdoor"] --> WM["waypoint_mission"]
  WM --> LPK["local_planner (PlanReport)"]
  WRP["waypoint_rviz_plugin"] --> WM
  VO -.->|"chỉ qua topic/launch"| TAK["terrain_analysis(_ext)"]
  VO -.-> SSG["sensor_scan_generation"]
  VO -.-> VT["visualization_tools"]
  VO -.-> MS["map_server"]
  VO -.-> EXT["outdoor_waypoint_nav, rslidar_sdk, aloam_velodyne"]
```

Mũi tên liền là phụ thuộc khi build (message/header); nét đứt là khi chạy.

| Module | Trách nhiệm duy nhất | Không được làm |
|---|---|---|
| `outdoorSensorInterface` | Tạo `/state_estimation`, `/registered_scan` | Lập kế hoạch, phát `/cmd_vel` |
| `terrainAnalysis(_ext)` | Độ cao vật cản so với đất | Sửa pose |
| `localPlanner` | Chọn đường an toàn | Quyết định nhiệm vụ |
| `pathFollower` | Bám `/path` | Kiểm tra va chạm |
| `waypointMissionManager` | Thứ tự waypoint, quyền chạy | Tránh vật cản |
| `routePlanner` | Tìm đường trên bản đồ 2D, trả về waypoint trung gian | Làm xe chạy, tránh vật cản mới |
| `cmd_vel_safety_bridge` | Cửa duy nhất ra `/cmd_vel` | Lập kế hoạch |

## 3. Hợp đồng giao diện (điểm cắm SLAM)

Mọi thuật toán định vị/SLAM phải cung cấp đúng hai đầu ra sau. Giữ hợp đồng này thì lớp điều hướng không phải viết lại.

| Topic | Yêu cầu | Trạng thái |
|---|---|---|
| `/state_estimation` | `nav_msgs/Odometry`, `map → sensor`, x trước/y trái/z lên; twist trong thân xe, có `linear.x`, `angular.z` | VERIFIED: các node đang giả định như vậy |
| | Stamp không cũ quá 0,5 s (planner, follower, mission) | VERIFIED |
| | Tần số ≥ 50 Hz | PLANNED (EKF hiện cấu hình 50 Hz) |
| `/registered_scan` | `PointCloud2` có `x y z intensity`, frame `map`, đã khử méo, **đã lọc điểm thân xe** | VERIFIED |

Pose là pose của **LiDAR**, không phải `base_link`. Các node tự trừ `sensorOffset*`.

Adapter mẫu có sẵn: [loamInterface.cpp](../src/loam_interface/src/loamInterface.cpp) (đổi trục LOAM và đổi tên topic). Nó **không** lọc thân xe.

## 4. Kiến trúc mục tiêu (PLANNED)

```mermaid
flowchart TB
  subgraph L1["L1 Driver"]
    D1["rslidar_sdk"]; D2["imu"]; D3["wheel odom"]; D4["ublox"]; D5["realsense"]
  end
  subgraph L2["L2 Xử lý cảm biến"]
    P1["lọc thân xe"]; P2["khử méo"]; P3["kiểm tra thời gian"]
  end
  subgraph L3["L3 Ước lượng trạng thái"]
    E1["LiDAR / LiDAR-inertial odometry"]; E2["EKF bánh xe + IMU (dự phòng)"]
  end
  subgraph L4["L4 SLAM"]
    S1["submap"]; S2["loop closure"]; S3["pose graph"]; S4["global_localizer: map→odom"]
  end
  AD["slam_adapter<br/>/state_estimation + /registered_scan"]
  subgraph L5["L5 Điều hướng: GIỮ NGUYÊN"]
    N1["terrain_analysis"]; N2["local_planner"]; N3["waypoint_mission"]; N4["safety bridge"]
  end
  subgraph L6["L6 Ứng dụng"]
    A1["RViz"]; A2["quản lý bản đồ"]; A3["AI perception"]
  end
  L1 --> L2 --> L3 --> L4
  L3 --> AD
  L4 --> AD
  AD --> L5 --> L6
  D4 --> S4
```

### Quyết định kiến trúc

| ID | Quyết định | Lý do |
|---|---|---|
| AD-01 | Giữ hợp đồng ở mục 3 làm ranh giới | Thay SLAM mà không đụng planner |
| AD-02 | `slam_adapter` mở rộng từ `loam_interface`, **thay** `outdoorSensorInterface` khi bật SLAM | Tránh hai node cùng phát `/state_estimation` |
| AD-03 | Tách lọc thân xe thành bước dùng chung trước SLAM | Thiếu nó, điểm ma quay lại terrain map |
| AD-04 | `odom → base_link` liên tục, chỉ `map → odom` được phép nhảy | REP 105 |
| AD-05 | Mỗi cạnh TF có đúng một node sở hữu | Tránh TF tranh chấp |
| AD-06 | SLAM có cờ OK / SUY GIẢM / MẤT; MẤT thì chặn quyền chạy | Hiện mission chỉ phát hiện pose nhảy > 1 m |
| AD-07 | Sau hiệu chỉnh `map → odom` lớn, phải phát `/map_clearing` hoặc chuyển planner sang `odom` | Planner tích lũy vật cản trong `map` |
| AD-08 | Bước đầu dùng định vị trên bản đồ cố định, đặt `lidarLocalization` *trước* `outdoorSensorInterface` qua TF (không dùng `slam_adapter`). Chưa tích hợp ở đây, xem 1.1c | Giữ khử méo, lọc thân xe; không sửa mã cũ |
| AD-09 | Không có vùng cấm cứng quanh thân xe; khoảng cách tới vật chỉ là chi phí mềm | Người phụ trách chốt 29/12: vài điểm LiDAR lạc gần xe không được làm xe đứng yên |

Thay đổi các quyết định này phải được người phụ trách đồng ý và ghi vào [13_CHANGELOG.md](13_CHANGELOG.md).
