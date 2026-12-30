# 05. Bản đồ mã nguồn

Số dòng đúng tại 2026-12-30. Nếu lệch, tìm theo tên hàm.

## 1. Nguồn gốc package (VERIFIED bằng `git diff bf0cba7`, bỏ qua khác biệt CRLF)

| Package | Nguồn gốc | Thay đổi cục bộ |
|---|---|---|
| [velicle_outdoor](../src/velicle_outdoor) | **Dự án** | Toàn bộ |
| [waypoint_mission](../src/waypoint_mission) | **Dự án** | Toàn bộ |
| [local_planner](../src/local_planner) | CMU | **Sửa lớn** (+1533/−24 dòng): footprint, bộ nhớ vật cản, watchdog, `PlanReport` |
| [waypoint_rviz_plugin](../src/waypoint_rviz_plugin) | CMU | **Sửa lớn** (+879/−67): panel, client nhiệm vụ, xem trước đường vòng |
| [terrain_analysis](../src/terrain_analysis) | CMU | Sửa (+119/−1): bù dốc |
| [vehicle_simulator](../src/vehicle_simulator) | CMU | Chỉ launch/rviz + tài liệu tạo bản đồ |
| [visualization_tools](../src/visualization_tools) | CMU | Chỉ shebang `realTimePlot.py` |
| [loam_interface](../src/loam_interface), [sensor_scan_generation](../src/sensor_scan_generation), [terrain_analysis_ext](../src/terrain_analysis_ext), [waypoint_example](../src/waypoint_example) | CMU | Không |
| [joystick_drivers](../src/joystick_drivers), [velodyne_simulator](../src/velodyne_simulator) | Bên thứ ba, đi kèm CMU | Không |

Tên `velicle_outdoor` viết sai chính tả nhưng **là tên chính thức**. Không đổi.

`lidar_localization` và `route_planner` (Python) **không có** trong repo này; chúng ở `/home/cuong/slam_3d/src`. Đừng nhầm `route_planner` đó với node `routePlanner` của `waypoint_mission`.

## 2. Đọc theo thứ tự nào

1. [system_campus_outdoor.launch](../src/velicle_outdoor/launch/system_campus_outdoor.launch) — toàn bộ hệ thống và tham số.
2. [outdoorSensorInterface.cpp](../src/velicle_outdoor/src/outdoorSensorInterface.cpp)
3. [terrainAnalysis.cpp](../src/terrain_analysis/src/terrainAnalysis.cpp)
4. [localPlanner.cpp](../src/local_planner/src/localPlanner.cpp), rồi [footprint_planner.h](../src/local_planner/include/local_planner/footprint_planner.h)
5. [mission_core.h](../src/waypoint_mission/include/waypoint_mission/mission_core.h), rồi [route_core.h](../src/waypoint_mission/include/waypoint_mission/route_core.h)
6. [cmdVelSafetyBridge.cpp](../src/velicle_outdoor/src/cmdVelSafetyBridge.cpp)

## 3. File, class, function

### `velicle_outdoor`

| File | Thành phần | Chức năng |
|---|---|---|
| [outdoorSensorInterface.cpp](../src/velicle_outdoor/src/outdoorSensorInterface.cpp) | `registerCloud` 449 | Lọc, khử méo, đăng ký |
| | `interpolationBounds` 226, `interpolatedSensorPose` 274 | Pose tại thời điểm bất kỳ |
| | `blockedByRobot` 417, `loadSelfOcclusion` | Tia bị thân xe che |
| | `odomCallback` 646, `cloudCallback` 683 | Luồng chính |
| | `terrainCallback` 742 | Phát lại terrain map; bám z (**KI-01**) |
| | `sensorPose` 823, `makeState`, `publishState` | Tạo `/state_estimation` và TF |
| [cmdVelSafetyBridge.cpp](../src/velicle_outdoor/src/cmdVelSafetyBridge.cpp) | `timerCallback` 183 | Quyết định chặn/mở, giới hạn vận tốc |
| | `missionPermitted` 140, `emergencyStopCallback` 151, `setEnabled` 162 | Các khóa an toàn |
| [self_occlusion.yaml](../src/velicle_outdoor/config/self_occlusion.yaml) | – | Bảng góc bị che, đo trên xe |
| [maps/map_2D/](../src/velicle_outdoor/maps/map_2D) | `map_2D.pgm`, `map_2D.yaml`, `map_2D_original.pgm` | Bản đồ 2D đang dùng (đã sửa tay), mô tả, bản chưa sửa |
| `maps/pointcloud.ply` | – | Bản đồ A-LOAM, 930 MB, ngoài Git |
| [mission_system_test.py](../src/velicle_outdoor/test/mission_system_test.py), [fake_warthog.py](../src/velicle_outdoor/test/fake_warthog.py) | `Flow`, `Safety`, `Obstacle`, `Route`; `WORLDS` | 6 kịch bản hệ thống với xe giả |

### `local_planner`

| File | Thành phần | Chức năng |
|---|---|---|
| [localPlanner.cpp](../src/local_planner/src/localPlanner.cpp) | `main` 654 | Vòng lặp 100 Hz, chấm điểm, phát `/path` |
| | `terrainCloudHandler` 221, `odometryHandler` 164 | Đầu vào |
| | `footprintObstacles` 581, `bodyCenterOffset` 573 | Vật cản quanh tâm thân xe |
| | `readPathList` 464, `readCorrespondences` 502, `readFootprintLibrary` 541 | Nạp thư viện quỹ đạo |
| [pathFollower.cpp](../src/local_planner/src/pathFollower.cpp) | `main` 201, `pathHandler` 127, `holdHandler` 195 | Bám đường |
| [footprint_planner.h](../src/local_planner/include/local_planner/footprint_planner.h) | `FootprintPlanner::plan` 49, `check` 143, `confirm` 158 | Không phụ thuộc ROS |
| [footprint_collision.h](../src/local_planner/include/local_planner/footprint_collision.h) | `Footprint` 23, `ObstacleField` 112, `TrajectoryLibrary` 300, `rollout` 379 | Hình học va chạm |
| [obstacle_memory.h](../src/local_planner/include/local_planner/obstacle_memory.h) | `SensorView` 19, `ObstacleMemory` 72 | Vật bị khuất |
| [paths/](../src/local_planner/paths) | `*.ply`, `correspondences.txt` | Dữ liệu sinh bởi [path_generator.m](../src/local_planner/paths/path_generator.m); **không sửa tay** |

### `waypoint_mission` và RViz

| File | Thành phần | Chức năng |
|---|---|---|
| [mission_core.h](../src/waypoint_mission/include/waypoint_mission/mission_core.h) | `MissionCore` 69: `command` 90, `update` 102, `operatorStop` 172, `dataProblem` 186, `passedVia` 215 | Máy trạng thái, không phụ thuộc ROS |
| [waypointMissionManager.cpp](../src/waypoint_mission/src/waypointMissionManager.cpp) | `cycle`, `commandCallback` | Nối ROS |
| [route_core.h](../src/waypoint_mission/include/waypoint_mission/route_core.h) | `RouteConfig` 20, `RouteMap` 36, `RoutePlanner` 115: `plan` 119 | Tìm đường trên bản đồ 2D, không phụ thuộc ROS |
| [routePlanner.cpp](../src/waypoint_mission/src/routePlanner.cpp) | `mapCallback`, `planCallback` | Service `/mission/plan_route` |
| [mission_markers.h](../src/waypoint_mission/include/waypoint_mission/mission_markers.h) | `waypointMarkers` | Marker dùng chung cho manager và RViz |
| [mission_command.py](../src/waypoint_mission/scripts/mission_command.py) | `to_request`, `add_route` | Gửi nhiệm vụ từ JSON, `--route` để tìm đường |
| [mission_client.cpp](../src/waypoint_rviz_plugin/src/mission_client.cpp), [mission_panel.cpp](../src/waypoint_rviz_plugin/src/mission_panel.cpp), [waypoint_tool.cpp](../src/waypoint_rviz_plugin/src/waypoint_tool.cpp) | – | Giao diện RViz |

### Các package còn lại

| File | Thành phần chính |
|---|---|
| [terrainAnalysis.cpp](../src/terrain_analysis/src/terrainAnalysis.cpp) | `medianSlope` 127, `estimateGroundGradient` 159, `slopeOffset` 199, `laserCloudHandler` 242, `main` 294 |
| [terrainAnalysisExt.cpp](../src/terrain_analysis_ext/src/terrainAnalysisExt.cpp) | `laserCloudHandler` 107, `main` 169 |
| [loamInterface.cpp](../src/loam_interface/src/loamInterface.cpp) | `odometryHandler` 45, `laserCloudHandler` 86 |
| [sensorScanGeneration.cpp](../src/sensor_scan_generation/src/sensorScanGeneration.cpp) | `laserCloudAndOdometryHandler` 42 |
| [visualizationTools.cpp](../src/visualization_tools/src/visualizationTools.cpp) | `odometryHandler` 79, `laserCloudHandler` 144 |
| [vehicleSimulator.cpp](../src/vehicle_simulator/src/vehicleSimulator.cpp) | `scanHandler` 99, `terrainCloudHandler` 181 |

## 4. Muốn sửa X thì mở đâu

| Việc | File | Ảnh hưởng tới |
|---|---|---|
| Đường vòng qua tường | `route_core.h` + unit test; `route_min_clearance`, `route_preferred_clearance` | Waypoint trung gian |
| Tường, vùng cấm trên bản đồ | `maps/map_2D/map_2D.pgm` (GIMP, giữ nguyên kích thước) | `routePlanner` |
| Thay nguồn định vị / gắn SLAM | `loamInterface.cpp`, launch outdoor | Toàn bộ lớp điều hướng |
| Khử méo, lọc thân xe | `outdoorSensorInterface.cpp` | Terrain → planner |
| Vật cản giả trên dốc | `terrainAnalysis.cpp` + tham số `terrain_*` | Planner |
| Xe đi quá sát vật | `preferred_clearance`, `clearance_weight`. **Không** tăng `footprint_safety_margin` (AD-09) | An toàn |
| Tốc độ | `max_speed`, `max_angular_speed` ở đầu launch | Planner, follower, bridge. Bridge là giới hạn thật duy nhất (KI-09) |
| Logic nhiệm vụ | `mission_core.h` + unit test | Bridge |
