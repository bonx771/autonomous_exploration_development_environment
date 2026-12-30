# 06. Giao diện ROS

Áp dụng cho `system_campus_outdoor.launch` với tham số mặc định. VERIFIED từ mã và launch. Phần của xe (`twist_mux`, controller) đã đối chiếu trên ROS master của xe ngày 30/12; phần còn lại chưa đối chiếu bằng `rosnode info` khi chạy đủ hệ.

## 1. Sơ đồ

```mermaid
flowchart LR
  odom(["/outdoor_waypoint_nav/odometry/filtered"]) --> OSI[outdoorSensorInterface]
  imu(["/imu/data_new"]) --> OSI
  pts(["/rslidar_points"]) --> OSI
  OSI --> se(["/state_estimation"])
  OSI --> rs(["/registered_scan"])
  OSI --> tm(["/terrain_map"])
  OSI --> sas(["/velicle_outdoor/state_at_scan"])
  se --> TA[terrainAnalysis]
  rs --> TA
  TA --> raw(["/velicle_outdoor/terrain_map_raw"]) --> OSI
  rs --> TAX[terrainAnalysisExt]
  tm --> TAX --> tme(["/terrain_map_ext"])
  tm --> LP[localPlanner]
  se --> LP
  WMM[waypointMissionManager] --> wp(["/way_point"]) --> LP
  LP --> path(["/path"]) --> PF[pathFollower]
  LP --> pr(["/local_planner/plan_report"]) --> WMM
  PF --> cvs(["/velicle_outdoor/cmd_vel_stamped"]) --> BR[cmd_vel_safety_bridge]
  WMM --> perm(["/mission/run_permission"]) --> BR
  BR --> gate(["/velicle_outdoor/motion_gate"]) --> WMM
  BR --> hold(["/velicle_outdoor/motion_hold"]) --> PF
  BR --> cv(["/cmd_vel"])
  sas --> SSG[sensorScanGeneration]
  rs --> SSG --> ss(["/sensor_scan"])
  MS[map_2D_server] --> m2(["/map_2D"]) --> RP[routePlanner]
```

## 2. Node

| Node (tên khi chạy) | Package / file chạy | `required` / `respawn` |
|---|---|---|
| `outdoorSensorInterface` | velicle_outdoor | required |
| `terrainAnalysis` | terrain_analysis | required |
| `terrainAnalysisExt` | terrain_analysis_ext | required |
| `localPlanner`, `pathFollower` | local_planner | required |
| `waypointMissionManager` | waypoint_mission | respawn, khởi động lại ở IDLE |
| `/velicle_outdoor/cmd_vel_safety_bridge` | velicle_outdoor / `cmdVelSafetyBridge` | required |
| `sensorScanGeneration` | sensor_scan_generation | required |
| `routePlanner` | waypoint_mission | respawn; chỉ khi `run_map_2D=true` |
| `map_2D_server`, `map_to_map_2D` | map_server, tf2_ros | –; chỉ khi `run_map_2D=true` |
| `visualizationToolsOutdoor` | visualization_tools / `visualizationTools` | – |
| `map_to_odom_static`, `sensor_to_vehicle` | tf2_ros | – |
| `rvizCampusOutdoor` | rviz | – |

`required` nghĩa là node chết thì cả launch dừng. Node ngoài repo được include: `imu_node`, `ekf_se_odom`, driver LiDAR.

## 3. Topic

| Topic | Kiểu | Phát | Nhận |
|---|---|---|---|
| `/outdoor_waypoint_nav/odometry/filtered` | nav_msgs/Odometry | EKF (ngoài) | outdoorSensorInterface |
| `/imu/data_new` | sensor_msgs/Imu | imu_node (ngoài) | outdoorSensorInterface, EKF |
| `/rslidar_points` | sensor_msgs/PointCloud2 | rslidar_sdk (ngoài) | outdoorSensorInterface |
| `/state_estimation` | nav_msgs/Odometry | outdoorSensorInterface | terrain*, planner, follower, mission, visualization |
| `/registered_scan` | sensor_msgs/PointCloud2 | outdoorSensorInterface | terrain*, planner¹, scan generation, visualization |
| `/velicle_outdoor/terrain_map_raw` | sensor_msgs/PointCloud2 | terrainAnalysis (remap) | outdoorSensorInterface |
| `/terrain_map` | sensor_msgs/PointCloud2, `intensity` = độ cao so với đất | outdoorSensorInterface | localPlanner, terrainAnalysisExt |
| `/terrain_map_ext` | sensor_msgs/PointCloud2 | terrainAnalysisExt | RViz |
| `/velicle_outdoor/state_at_scan` | nav_msgs/Odometry | outdoorSensorInterface | sensorScanGeneration (remap) |
| `/sensor_scan`, `/state_estimation_at_scan` | PointCloud2, Odometry | sensorScanGeneration | – |
| `/way_point` | geometry_msgs/PointStamped | waypointMissionManager | localPlanner |
| `/path` | nav_msgs/Path, frame `vehicle` | localPlanner | pathFollower |
| `/free_paths` | sensor_msgs/PointCloud2 | localPlanner | RViz |
| `/local_planner/plan_report` | local_planner/PlanReport | localPlanner | waypointMissionManager |
| `/local_planner/status` | std_msgs/String | localPlanner | gỡ lỗi |
| `/local_planner/{robot,safety,selected_swept}_footprint`, `/local_planner/collision_points` | visualization_msgs/Marker | localPlanner | RViz |
| `/velicle_outdoor/cmd_vel_stamped` | geometry_msgs/TwistStamped | pathFollower (remap từ `/cmd_vel`) | bridge |
| `/cmd_vel` | geometry_msgs/**Twist** | bridge, **duy nhất** | twist_mux trên xe, ưu tiên 1 (thấp nhất) |
| `/mission/run_permission` | waypoint_mission/MissionRunPermission | waypointMissionManager, **duy nhất** | bridge |
| `/mission/status` | waypoint_mission/MissionStatus | waypointMissionManager | RViz plugin, `mission_command.py` |
| `/mission/waypoints`, `/mission/markers` | nav_msgs/Path, MarkerArray | waypointMissionManager; RViz plugin cũng phát markers | RViz |
| `/velicle_outdoor/motion_gate` | waypoint_mission/MotionGateState | bridge | waypointMissionManager |
| `/velicle_outdoor/motion_hold` | std_msgs/Bool | bridge | pathFollower |
| `/velicle_outdoor/emergency_stop` | std_msgs/Bool | người vận hành | bridge |
| `/map_2D` | nav_msgs/OccupancyGrid, frame `map_2D`, latched | map_2D_server | routePlanner, RViz |
| `/overall_map`, `/explored_areas`, `/trajectory` | sensor_msgs/PointCloud2 | visualizationToolsOutdoor | RViz |

¹ Chỉ dùng khi `useTerrainAnalysis=false`.

Plugin RViz có thuộc tính **Direct Mode** (mặc định tắt). Khi bật, nó phát thẳng `/way_point` và `/joy`, bỏ qua Mission Manager. Chỉ dùng cho mô phỏng; trên xe thật bridge vẫn khóa.

Đầu vào tùy chọn: `/joy`, `/speed`, `/stop`, `/check_obstacle`, `/navigation_boundary`, `/added_obstacles`, `/map_clearing` (terrainAnalysis, localPlanner), `/cloud_clearing` (terrainAnalysisExt).

## 4. Service và Action

| Service | Kiểu | Ghi chú |
|---|---|---|
| `/mission/command` | waypoint_mission/MissionCommand | START / PAUSE / RESUME / CANCEL. **START làm xe chạy.** Không tự tìm đường. Hợp đồng đầy đủ: [README](../src/waypoint_mission/README.md) |
| `/velicle_outdoor/cmd_vel_safety_bridge/set_enabled` | std_srvs/SetBool | Khóa/mở đầu ra vận tốc |
| `/mission/plan_route` | waypoint_mission/PlanRoute | Trả về waypoint và cờ `via` để vòng qua tường. Chỉ tính, không làm xe chạy |

Không có Action.

## 5. TF

```mermaid
flowchart TD
  map -->|"tĩnh: map_to_odom_static"| odom
  odom -->|"EKF, ngoài repo"| base_link
  base_link -->|"tĩnh 0 0 0.93"| rslidar
  base_link -->|"tĩnh 0.5 0 0.2"| imu_link
  map -->|"tĩnh 0 0 -1.226: map_to_map_2D"| map_2D
  map -->|"outdoorSensorInterface"| sensor
  sensor -->|"tĩnh: sensor_to_vehicle"| vehicle
  map -->|"sensorScanGeneration"| sensor_at_scan
```

- `map → odom` = (0,022; −0,030; −0,926), quaternion (0; 0; 0,918791; 0,394744), yaw ≈ 133,5°. Chỉ đúng khi xe **khởi động ở vị trí gốc đã đo**.
- `base_link` theo EKF là phẳng, `sensor` có roll/pitch: hai nhánh lệch nhau khi xe nghiêng, đúng theo thiết kế.
- `map_2D` trùng `map` về x, y; chỉ hạ xuống độ cao mặt đất tại điểm xuất phát.
- `/path` ở frame `vehicle`, chỉ xoay theo yaw khi planner tính.

## 6. Launch

| Launch | Dùng cho |
|---|---|
| [system_campus_outdoor.launch](../src/velicle_outdoor/launch/system_campus_outdoor.launch) | **Xe thật** |
| [system_campus_warthog_sim.launch](../src/velicle_outdoor/launch/system_campus_warthog_sim.launch) | Warthog trong Gazebo; đặt `run_map_2D=false` |
| [aloam_lidar_only_mapping.launch](../src/velicle_outdoor/launch/aloam_lidar_only_mapping.launch) | Quét bản đồ; cần source thêm `warthog_full` |
| [system_real_robot.launch](../src/vehicle_simulator/launch/system_real_robot.launch) | Mẫu CMU, dùng `loam_interface`; planner để thân xe 0,6×0,6 m và 2 m/s, **không dùng cho Warthog** |
| `system_{campus,forest,garage,indoor,tunnel}.launch` trong [vehicle_simulator](../src/vehicle_simulator/launch) | Mô phỏng CMU gốc |

ROS 1 không bảo đảm thứ tự khởi động; các node tự chờ dữ liệu.

## 7. Tham số quan trọng (đầu launch outdoor)

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `max_speed`, `autonomy_speed` | 0,80 m/s | README vẫn ghi 0,50 (KI-08) |
| `max_angular_speed` | 0,60 rad/s | |
| `use_footprint_collision` | true | Tắt trên xe thật thì đầu ra bị khóa |
| `use_mission_manager` | true | Tắt trên xe thật thì đầu ra bị khóa |
| `footprint_safety_margin` | 0,0 m | Không có vùng đệm cứng, theo AD-09; **không tăng** |
| `preferred_clearance`, `clearance_weight` | 0,4 m; 0,5 | Ưu tiên mềm đi xa vật cản |
| `intermediate_waypoint_radius`, `final_waypoint_radius` | 1,0 m | Khoảng cách coi là đã tới |
| `run_map_2D` | true | Tắt thì không có `routePlanner`, xe đi thẳng tới từng waypoint |
| `route_min_clearance`, `route_preferred_clearance` | 1,0 m; 3,0 m | Khoảng cách tâm xe tới tường; không đặt mức tối thiểu dưới 0,75 |
| `adjust_z_from_terrain` | true | **Nên đặt false** cho tới khi sửa KI-01 |
| `terrain_radius` | 0,8 m | **Không tăng** trước khi sửa KI-01 |
| `terrain_max_comp_slope` | 15° | Dốc tối đa được bù |
| `terrain_decay_time` | 0,15 s | Thời gian giữ điểm |
| `planner_data_timeout` | 0,5 s | Dữ liệu cũ hơn thì dừng |
| `mission_permission_timeout` | 0,5 s | Mất quyền thì dừng |
| `command_output_enabled` | true | Đặt false khi chỉ thu dữ liệu |
| `mission_map_id` | `campus_warthog` | Lệnh START phải khớp |
