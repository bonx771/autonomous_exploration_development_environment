# `velicle_outdoor`: campus 3D trên Warthog thật

Package giữ nguyên các package thuật toán cũ và tạo lớp giao tiếp riêng cho
robot thật. Tên `velicle_outdoor` được giữ đúng theo tên package đã yêu cầu.

## Luồng dữ liệu

```text
/warthog_velocity_controller/odom + /imu/data_new
  -> EKF -> /outdoor_waypoint_nav/odometry/filtered + TF odom -> base_link

/rslidar_points + EKF odom + IMU roll/pitch + TF base_link -> rslidar
  -> outdoorSensorInterface
  -> /state_estimation (map -> sensor)
  -> /registered_scan (PointCloud2 trong frame map)
  -> terrainAnalysis -> /terrain_map
  -> terrainAnalysisExt -> /terrain_map_ext
  -> localPlanner/pathFollower
  -> /velicle_outdoor/cmd_vel_stamped (TwistStamped)
  -> cmdVelSafetyBridge
  -> /cmd_vel (Twist cho twist_mux của Warthog)
```

`outdoorSensorInterface` lấy yaw và vị trí từ EKF, lấy roll/pitch từ IMU,
đồng bộ chúng theo timestamp của LiDAR rồi biến đổi cloud Helios sang `map`.
Nó có thể bám cao độ địa hình từ `/terrain_map`, tương tự phần điều chỉnh Z
của simulator nhưng nằm hoàn toàn trong package mới.

Các tia LiDAR bị thân xe che được bỏ theo bảng góc trong
`config/self_occlusion.yaml`: chúng dội hai lần và báo điểm ma dưới mặt đất, làm
mặt đường phía trước bị coi là vật cản. Phải đo lại bảng này khi đổi vị trí
LiDAR hoặc lắp thêm thiết bị trên nắp xe.

Camera chưa được đưa vào launch vì pipeline campus không dùng ảnh để tạo
`/terrain_map` hoặc `/path`; camera có thể tiếp tục chạy bằng driver riêng để
quan sát/ghi dữ liệu mà không ảnh hưởng luồng điều khiển này.

## Điều kiện trước khi chạy

- Controller phần cứng Warthog và `twist_mux` đã chạy.
- `/warthog_velocity_controller/odom` có dữ liệu.
- Đo đúng `lidar_x`, `lidar_y`, `lidar_z`; mặc định hiện tại là
  `0, 0, 0.93 m` tính từ `base_link`.
- Hai workspace đều được source để tìm thấy `outdoor_waypoint_nav` và các
  package exploration.
- Bản đồ A-LOAM đã lưu tại
  `velicle_outdoor/maps/pointcloud.ply` để publish `/overall_map`.
- Không có node khác đồng thời publish `map -> odom` khi dùng identity TF của
  launch này.

## Build

```bash
cd /home/cuong/autonomous_exploration_development_environment
source /opt/ros/noetic/setup.bash
source /home/cuong/warthog/devel/setup.bash
source /home/cuong/warthog_full/devel/setup.bash
catkin_make --pkg velicle_outdoor
source devel/setup.bash
```

## Chạy hệ thống outdoor

```bash
roslaunch velicle_outdoor system_campus_outdoor.launch
```

Launch đã đặt sẵn `lidar_x=0.0`, `lidar_y=0.0`, `lidar_z=0.93` và
`command_output_enabled=true`, nên không cần nhập lại khi chạy bình thường.

Xe **không tự chạy** sau khi launch. Trong RViz: bấm `W`, chấm lần lượt các
waypoint bằng chuột trái, bấm `R` để chạy, `P` để tạm dừng, `S` để hủy. Chi tiết và
cách gửi nhiệm vụ từ chương trình khác: xem `waypoint_mission/README.md`.

Launch mặc định chạy:

1. IMU và EKF từ `amcl_odom_tf.launch`;
2. Helios từ `rslidar_sdk/start.launch`;
3. interface dữ liệu robot thật;
4. terrain analysis 3D và local planner;
5. Mission Manager và bridge lệnh tốc độ; bridge **ENABLED** nhưng vẫn khóa cho tới
   khi có nhiệm vụ RUNNING;
6. bản đồ `maps/pointcloud.ply` lên `/overall_map`;
7. RViz cấu hình campus.

Nếu IMU, EKF, TF cảm biến và LiDAR đã được bringup bên ngoài, tránh chạy trùng:

```bash
roslaunch velicle_outdoor system_campus_outdoor.launch \
  run_local_odom_imu:=false \
  run_lidar:=false \
  odom_topic:=/TEN_ODOM_EKF_CUA_BAN \
  imu_topic:=/imu/data_new \
  cloud_topic:=/rslidar_points
```

Trong trường hợp này bringup ngoài phải có đủ TF `odom -> base_link` và
`base_link -> rslidar`.

## Kiểm tra dữ liệu và lệnh tốc độ

```bash
rostopic hz /outdoor_waypoint_nav/odometry/filtered
rostopic hz /imu/data_new
rostopic hz /rslidar_points
rostopic hz /state_estimation
rostopic hz /registered_scan
rostopic hz /terrain_map

rosrun tf tf_echo map sensor
rosrun tf tf_echo odom base_link
rosrun tf tf_echo base_link rslidar

rostopic type /velicle_outdoor/cmd_vel_stamped
rostopic type /cmd_vel
```

Kiểu đúng là:

- `/velicle_outdoor/cmd_vel_stamped`: `geometry_msgs/TwistStamped`;
- `/cmd_vel`: `geometry_msgs/Twist`.

Trong RViz, Fixed Frame là `map`. Khi xe đứng yên, `/registered_scan` không
được rung hoặc xoay sai chiều. Nâng đầu xe lên/xuống để xác nhận IMU làm cloud
nghiêng đúng chiều trước khi thử bánh.

## Điều khiển bridge và dừng khẩn cấp

Bridge chuyển lệnh autonomy sang `/cmd_vel` chỉ khi Mission Manager đang phát quyền
chạy (`/mission/run_permission`); mất quyền này quá `0.50 s` thì dừng xe. Lý do đang
khóa: `rostopic echo -n1 /velicle_outdoor/motion_gate`. Sau khi khóa bằng service hoặc
emergency stop, nhiệm vụ chuyển sang PAUSED và phải bấm `R` để chạy tiếp. Nếu trước đó
đã khóa bridge bằng service, mở lại bằng:

```bash
rosservice call /velicle_outdoor/cmd_vel_safety_bridge/set_enabled "data: true"
```

Khóa lại ngay:

```bash
rosservice call /velicle_outdoor/cmd_vel_safety_bridge/set_enabled "data: false"
```

Hoặc phát emergency stop phần mềm:

```bash
rostopic pub -1 /velicle_outdoor/emergency_stop std_msgs/Bool "data: true"
```

Launch mặc định bật autonomy, cho phép chạy lùi và giới hạn vận tốc tịnh tiến
ở `0.50 m/s`, vận tốc quay ở `0.50 rad/s`. Bridge phát zero ngay khi command
quá `0.30 s`. Joystick của `twist_mux` vẫn nên có priority cao hơn `/cmd_vel`.

## Bản đồ PLY ngoài thực

PLY `/overall_map` chỉ để hiển thị/metric như trong `system_campus.launch`;
nó không được local planner dùng để định vị hoặc tránh vật cản. Launch ngoài
thực mặc định đọc file sau:

```bash
$(rospack find velicle_outdoor)/maps/pointcloud.ply
```

Chỉ cần chép bản đồ đã tạo vào đúng tên `pointcloud.ply`, sau đó chạy launch
như bình thường. Có thể dùng file khác bằng
`overall_map_file:=/DUONG_DAN/map_khac.ply`, hoặc tắt publisher bằng
`run_saved_map_visualization:=false`.

Bản đồ 2D đi được `maps/map_2D/map_2D.yaml` (tạo từ PLY trên, ô 0,2 m) được phát
lên `/map_2D` và hiện trong RViz ở mục `GlobalMap2D`. `routePlanner` dùng nó để thêm
waypoint trung gian ở các góc tường, xem `waypoint_mission/README.md`. Tắt bằng `run_map_2D:=false`,
dùng file khác bằng `map_2D_file:=/DUONG_DAN/map_khac.yaml`.

File A-LOAM nằm trong frame `camera_init`, còn phiên chạy thật này lấy `map`
bằng `odom` tại thời điểm khởi động. Hai frame chỉ trùng nếu robot bắt đầu đúng
pose gốc của phiên quét. Muốn tự định vị lại ở vị trí bất kỳ trên PLY cần thêm
một bộ 3D map-localization tạo `map -> odom`; launch campus gốc không có bước
đó và package này chưa giả định một thuật toán localization cụ thể.

## Mô phỏng campus bằng base Warthog

Launch dưới đây giữ nguyên `system_campus.launch` cũ và tạo một luồng riêng:

```bash
roslaunch velicle_outdoor system_campus_warthog_sim.launch
```

Trong luồng này, Warthog Gazebo và `warthog_velocity_controller` sở hữu chuyển
động skid-steer, tiếp xúc bánh xe và odometry. LiDAR VLP-16, camera, campus
world, `/registered_scan`, terrain analysis và local planner vẫn dùng cấu hình
campus cũ. Các topic chính:

```text
/cmd_vel (Twist)
  -> twist_mux
  -> /warthog_velocity_controller/cmd_vel
  -> Warthog Gazebo
  -> /warthog_velocity_controller/odom

/velodyne_points + /imu/data + wheel odom
  -> outdoorSensorInterface
  -> /state_estimation + /registered_scan
```

Mở giao diện Gazebo khi cần:

```bash
roslaunch velicle_outdoor system_campus_warthog_sim.launch gazebo_gui:=true
```

File mesh `campus.dae` gần 400 MB nên lần khởi động có thể mất vài phút.
`controller_spawner` trong launch này sẽ chờ đến khi Warthog và
`gazebo_ros_control` nạp xong; chỉ bắt đầu gửi lệnh khi
`warthog_velocity_controller` đã ở trạng thái `running`.

