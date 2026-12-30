# 08. Build, triển khai và vận hành

> **Trạng thái:** workspace này đã build và đang dùng để chạy xe trên Jetson (VERIFIED). Lệnh nào chưa chạy lại được ghi rõ.

## 1. Chuẩn bị

Đủ dependency, không cần cài thêm gì ([02](02_SOFTWARE_ENV.md)). Trước khi build hoặc test nặng, kiểm tra xe có đang chạy tự hành không:

```bash
rosnode list | grep -E "localPlanner|waypointMissionManager" && echo "DANG CHAY, khong build"
```

## 2. Build

```bash
cd /home/cuong/autonomous_exploration_development_environment
source /opt/ros/noetic/setup.bash
source /home/cuong/warthog/devel/setup.bash   # EKF, IMU, driver LiDAR, map_server
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

Luôn truyền `Release`: hai package của dự án không tự đặt, và bản build hiện tại của chúng không có tối ưu (KI-10). `build/`, `devel/` đã nằm trong `.gitignore`.

Chỉ build phần vừa sửa: `catkin_make --pkg <tên package>`. Đổi message hoặc service thì build lại cả workspace.

## 3. Kiểm thử

**Không cần ROS master (VERIFIED trên Jetson 30/12: 19/19, 9/9, 19/19 đạt):**

```bash
cd /home/cuong/autonomous_exploration_development_environment
catkin_make tests
devel/lib/waypoint_mission/mission_core_test
devel/lib/waypoint_mission/route_core_test
devel/lib/local_planner/footprint_test
```

**Test hệ thống:** chạy launch thật với xe giả lập trên ROS master riêng, không chạm tới xe. Chạy lần lượt từng kịch bản.

```bash
for s in flow safety obstacle slope route route_blocked; do
  rostest --text velicle_outdoor mission_system.test scenario:=$s
done
```

VERIFIED trên Jetson 30/12: cả 6 kịch bản đạt, mỗi kịch bản 21–79 giây.

## 4. Chạy xe thật

**Danh mục trước khi chạy**

- [ ] Người vận hành cầm E-stop phần cứng và tay cầm gốc (ưu tiên cao nhất trong `twist_mux`); khu vực trống.
- [ ] Xe ở **đúng vị trí gốc** đã dùng để đo `map → odom`.
- [ ] Controller Warthog và `twist_mux` đang chạy: `rostopic hz /warthog_velocity_controller/odom` ≈ 20 Hz.
- [ ] Trong RViz, tường LiDAR trùng tường của bản đồ. Lệch thì đường vòng qua tường cũng sai.
- [ ] Bánh kê hoặc đầu ra tắt cho lần thử đầu sau mỗi thay đổi.

```bash
# Chỉ quan sát, không xuất lệnh
roslaunch velicle_outdoor system_campus_outdoor.launch \
  command_output_enabled:=false adjust_z_from_terrain:=false

# Chạy tự hành
roslaunch velicle_outdoor system_campus_outdoor.launch adjust_z_from_terrain:=false
```

Launch để mặc định `adjust_z_from_terrain=true`, nên phải truyền `false` trên dòng lệnh cho tới khi sửa KI-01.

Xe không tự chạy sau khi launch. Trong RViz: `W` chấm điểm, `R` chạy, `P` dừng tạm, `S` hủy. Điểm khuất sau tường được thêm waypoint trung gian tự động.

**Dừng khẩn cấp bằng phần mềm** (không thay E-stop phần cứng):

```bash
rostopic pub -1 /velicle_outdoor/emergency_stop std_msgs/Bool "data: true"
rosservice call /velicle_outdoor/cmd_vel_safety_bridge/set_enabled "data: false"
```

## 5. Kiểm tra khi chạy

```bash
rostopic hz /state_estimation
rostopic hz /registered_scan
rosrun tf tf_echo map sensor
rostopic echo -n1 /velicle_outdoor/motion_gate    # vì sao đang khóa
rostopic echo -n1 /mission/status
rostopic echo -n1 /local_planner/status
```

## 6. Ghi rosbag

```bash
rosbag record --lz4 -O ~/warthog_$(date +%F_%H%M).bag \
  /rslidar_points /imu/data_new /warthog_velocity_controller/odom \
  /outdoor_waypoint_nav/odometry/filtered /cmd_vel /tf /tf_static
```

Thêm topic GNSS khi có. Lưu bag ngoài repo, không ghi đè bag cũ.

## 7. Quét bản đồ

```bash
roslaunch velicle_outdoor aloam_lidar_only_mapping.launch
```

`aloam_velodyne` nằm trong `warthog_full`, ngoài chuỗi workspace mặc định. Mở terminal riêng và source theo thứ tự này (VERIFIED là tìm thấy đủ package):

```bash
source /home/cuong/warthog_full/devel/setup.bash
source /home/cuong/autonomous_exploration_development_environment/devel/setup.bash --extend
```

Trong terminal đó `rslidar_sdk` và `warthog_*` lấy từ `warthog_full`, nên **không** dùng nó để chạy tự hành.

Quy trình đầy đủ: [HUONG_DAN_TAO_OVERALL_MAP_ALOAM_HELIOS.md](../src/vehicle_simulator/HUONG_DAN_TAO_OVERALL_MAP_ALOAM_HELIOS.md). Kết quả đặt tại `src/velicle_outdoor/maps/pointcloud.ply` (không vào Git). Bản hiện có: quét ngày 28/12, 58,1 triệu điểm, 930 MB.

Bản đồ 2D `maps/map_2D/` tạo từ PLY này: 389 × 424 ô, 0,2 m, phủ x từ −22,2 đến 55,6 m và y từ −37,0 đến 47,8 m. Quét lại PLY thì phải tạo lại bản đồ 2D.

## 8. Mô phỏng

Cần `warthog_gazebo` (workspace `warthog`) và mesh campus; mesh đã có trên máy này. Lần khởi động đầu có thể mất vài phút. Trỏ sang master riêng **trước** khi launch, vì terminal mặc định trỏ tới xe thật (chưa chạy lại ngày 30/12):

```bash
export ROS_MASTER_URI=http://localhost:11399   # roslaunch tự mở master ở đây
roslaunch velicle_outdoor system_campus_warthog_sim.launch
```

## 9. Lỗi thường gặp

| Hiện tượng | Nguyên nhân thường gặp | Kiểm tra |
|---|---|---|
| `Dropping LiDAR cloud: no odometry / no IMU` | EKF/IMU chưa chạy hoặc lệch đồng hồ | `rostopic delay` |
| `LiDAR deskew fallback` | Đám mây thiếu trường `timestamp` | `rostopic echo -n1 /rslidar_points/fields` |
| `STOP_STALE_TERRAIN` | `/terrain_map` cũ quá 0,5 s | tần số `/registered_scan`, tải CPU |
| Xe không chạy dù đã bấm `R` | Bridge khóa hoặc chưa có đường | `motion_gate`, `/mission/status` |
| Waypoint màu đỏ, `R` bị từ chối | Đích ngoài bản đồ 2D, trên vùng chưa quét, cách tường < 0,75 m, hoặc lối hẹp hơn 2 m | lý do trong panel RViz |
| `aloam_velodyne` not found | Chưa source `warthog_full` | mục 7 |
| Lệnh ROS treo hoặc danh sách topic gần rỗng | Đang trỏ sai master (`localhost`) | `echo $ROS_MASTER_URI` |
| `localization jumped` → FAULT | Pose nhảy quá 1 m | KI-04 |
| z tụt ~0,93 m | KI-01 | tắt `adjust_z_from_terrain` |
| `pointcloud.ply` không đọc được | Thiếu file bản đồ (không vào Git) | `src/velicle_outdoor/maps/` |

## 10. ROS 2 Jazzy

Repo hiện tại **không** build bằng `colcon`. Kế hoạch: [12_DEVELOPMENT_ROADMAP.md](12_DEVELOPMENT_ROADMAP.md).
