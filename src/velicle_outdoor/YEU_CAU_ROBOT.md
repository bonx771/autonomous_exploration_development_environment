# Robot cần cung cấp gì để RViz trên vali có dữ liệu

Dành cho người quản lý robot (Jetson `cuong`). Nút trên HMI và RViz trên vali đã sẵn sàng, nhưng RViz chỉ hiện dữ liệu
khi robot có đủ các mục dưới đây. Danh sách lấy từ các display đang bật trong `mapping.rviz` và `vehicle_outdoor.rviz`.
Chưa đối chiếu với robot thật.

| Nút trên HMI | `launch` gửi xuống | File RViz trên vali |
| --- | --- | --- |
| Quét địa hình | `helios_slam_mapping` | `mapping.rviz` |
| Chạy dẫn đường SLAM | `map_localization_observe` | `vehicle_outdoor.rviz` |

## 1. Khai báo hai launch (bắt buộc)

Thêm vào `LAUNCH_MAP` trong `/home/cuong/warthog/src/outdoor_waypoint_nav/scripts/launch_manager.py`, rồi khởi động lại
manager. Chưa thêm thì HMI báo `launch_not_whitelisted` và không mở RViz.

```python
"helios_slam_mapping": [
    "bash", "-lc",
    "source /home/cuong/loc_ws/moi_truong.sh && roslaunch helios_slam mapping.launch rviz:=false",
],
"map_localization_observe": [
    "bash", "-lc",
    "source /home/cuong/loc_ws/moi_truong.sh && roslaunch map_localization map_localization_observe.launch run_rviz:=false",
],
```

## 2. Mạng ROS (bắt buộc)

RViz trên vali nhận dữ liệu thẳng từ từng node trên robot. Sai IP thì vẫn thấy tên topic nhưng không có dữ liệu.

- Mạng thu phát: mọi launch trên robot chạy với `ROS_MASTER_URI=http://192.168.166.1:11311` và
  `ROS_IP=192.168.166.207`. Kiểm tra `moi_truong.sh` không ghi đè hai biến này bằng `localhost` hoặc IP khác.
- Từ Jetson phải ping được vali `192.168.166.102`.
- Mạng tạm: master chạy trên vali, robot phải trỏ `ROS_MASTER_URI` về IP của vali.
- Đồng hồ vali và Jetson lệch dưới 1 giây, nếu không TF bị coi là quá cũ hoặc ở tương lai.

## 3. Quét địa hình (`mapping.rviz`)

| Loại | Tên | Bắt buộc |
| --- | --- | --- |
| Topic | `/aft_mapped_path` (`nav_msgs/Path`) | Có |
| Topic | `/laser_cloud_map` (`sensor_msgs/PointCloud2`) | Có |
| Topic | `/helios_cloud_registered` (`sensor_msgs/PointCloud2`) | Có |
| Topic | `/helios_slam/loops` (`visualization_msgs/Marker`) | Không, có thể trống khi chưa khép vòng |
| TF | `camera_init` → `aft_mapped` | Có |
| TF | `camera_init` → `body` | Không, thiếu thì khung nhìn không bám theo xe |
| Service | `/helios_slam/save_map` (`std_srvs/Trigger`) | Có, HMI gọi trước khi dừng |
| Node | `/helios_slam`, `/rslidar_sdk_node` | Có, HMI ping để biết launch đang chạy |

`save_map` cần trả `success` và `message` chứa đường dẫn map. HMI chờ tối đa 120 giây.

## 4. Chạy dẫn đường SLAM (`vehicle_outdoor.rviz`)

| Loại | Tên | Bắt buộc |
| --- | --- | --- |
| Topic `PointCloud2` | `/terrain_map`, `/free_paths`, `/overall_map`, `/trajectory` | Có |
| Topic `nav_msgs/Path` | `/path` | Có |
| Topic `nav_msgs/OccupancyGrid` | `/map_2D` | Có, nên latch |
| Topic `Marker` | `/local_planner/robot_footprint` | Có |
| Topic `Marker` | `/local_planner/selected_swept_footprint` | Không |
| Topic `MarkerArray` | `/mission/markers` | Không, có thể trống khi chưa chọn điểm |
| Topic `PolygonStamped` | `/navigation_boundary` | Không |
| Topic `PointCloud2` | `/added_obstacles` | Không |
| TF | `map` → `vehicle` | Có |
| TF | `map` → `base_link` và các link bánh xe | Có, để hiện mô hình xe |
| Param | `/robot_description` | Có, để hiện mô hình xe |
| Node | `/waypointMissionManager`, `/rslidar_sdk_node` | Có, HMI ping để biết launch đang chạy |

- Topic chỉ gửi một lần (`/overall_map`, `/map_2D`) phải dùng `latch=True`. RViz mở sau launch nên không latch sẽ
  không bao giờ nhận được.
- TF bánh xe cần `robot_state_publisher` và `/joint_states`.
- `/overall_map` là đám mây lớn. Mạng yếu làm RViz giật thì giảm mật độ hoặc tắt display này.

## 5. Plugin chọn điểm: chép file đã build từ robot (chưa có trên vali)

`vehicle_outdoor.rviz` dùng `waypoint_rviz_plugin/MissionPanel` và `rviz/WaypointTool`. Thiếu plugin thì RViz vẫn mở
nhưng **không có panel nhiệm vụ và không chọn được điểm**.

**Hướng đề xuất:** robot gửi file đã build sẵn, vali chỉ đặt đúng chỗ một lần. Từ đó bấm RUN là RViz có plugin, vali
không cần build hay `source` gì. HMI đã tự tìm `~/vali_ws` mỗi lần mở RViz nên không phải sửa code.

### File cần lấy

Trên robot, gốc là `/home/cuong/autonomous_exploration_development_environment/`.

| Lấy từ robot | Đặt trên vali | Để làm gì |
| --- | --- | --- |
| `devel/lib/libwaypoint_rviz_plugin.so` | `~/vali_ws/devel/lib/` | Code của panel và công cụ chọn điểm |
| `src/waypoint_rviz_plugin/package.xml` | `~/vali_ws/src/waypoint_rviz_plugin/` | Để RViz tìm thấy package |
| `src/waypoint_rviz_plugin/plugin_description.xml` | `~/vali_ws/src/waypoint_rviz_plugin/` | Khai báo tên hai plugin |
| `src/waypoint_rviz_plugin/icons/` (nếu có) | `~/vali_ws/src/waypoint_rviz_plugin/` | Biểu tượng, thiếu vẫn chạy |

Tên `.so` và file `.xml` ở trên là tên thường dùng, chưa xem được trên robot. Tên đúng nằm ở dòng `<rviz plugin="...">`
trong `package.xml` và `<library path="...">` trong file `.xml` đó. Nếu `.so` là symlink thì lấy file thật.

Không cần chép `waypoint_mission` và `local_planner`: định nghĩa message đã được biên dịch vào `.so`. Hai package này chỉ
cần khi build lại từ source.

### Robot cần xác nhận trước khi gửi

1. **Cùng nền tảng với vali:** vali là `aarch64`, Ubuntu 20.04, ROS Noetic, RViz 1.14.26. Robot khác kiến trúc CPU hoặc
   phiên bản Ubuntu/ROS thì `.so` không dùng được. RViz khác bản nhỏ thì cần mở thử.
2. **Không phụ thuộc thư viện riêng:** chạy trên robot
   `ldd devel/lib/libwaypoint_rviz_plugin.so | grep -E "autonomous_exploration|not found"`. Nếu có dòng nào hiện ra thì gửi
   kèm các `.so` đó, đặt cùng vào `~/vali_ws/devel/lib/`.
3. **Đúng bản đang chạy:** `.so` được build từ source hiện tại trên robot, không phải bản cũ hay bản GitHub.

### Đã thử và chưa thử

- Đã thử trên vali với plugin giả cùng tên: chỉ với `.so`, `package.xml` và file `.xml` đặt như bảng trên, bộ nạp plugin
  của RViz nạp được cả `MissionPanel` và `WaypointTool` qua môi trường của HMI.
- Chưa thử với file thật của robot, và chưa mở cửa sổ RViz với plugin này.

### Khi nào phải làm lại

Robot sửa plugin hoặc đổi message mà nó dùng thì gửi lại `.so` mới. Dùng `.so` cũ, RViz vẫn hiện panel nhưng ROS từ chối
kết nối vì message khác md5, nên panel không nhận trạng thái hoặc bấm không có tác dụng.

### Phương án khác

- **Build trên vali từ source:** chỉ dùng khi robot không cùng nền tảng hoặc `.so` không nạp được. Chép ba package
  `waypoint_rviz_plugin`, `waypoint_mission`, `local_planner` vào `~/vali_ws/src`, chạy `catkin_make` một lần. Sau đó mở
  RViz cũng không cần lệnh gì.
- **Để file trong project HMI** (ví dụ `config/rviz/plugins/`): tiện khi cài vali mới vì plugin đi theo project, nhưng phải
  sửa đường dẫn mặc định trong `tools/rviz_environment.mjs`. Chưa làm.
- **Nên bổ sung sau:** mục "vali chưa cài plugin RViz" trên HMI hiện chỉ kiểm tra `package.xml`, chưa kiểm tra `.so`. Có
  `package.xml` mà thiếu `.so` thì HMI vẫn báo đủ.

## 6. Cách kiểm tra

Sau khi mở RViz, HMI tự chờ tối đa 60 giây rồi hiện "Dữ liệu RViz: x/y mục đã có" kèm từng mục thiếu.

| HMI báo | Cần xem |
| --- | --- |
| robot chưa publish | Node chưa chạy, đã chết hoặc dùng tên topic khác |
| có publisher nhưng chưa có dữ liệu | `ROS_IP` trên robot, đường mạng về vali, topic chưa latch |
| chưa có TF | Node phát TF, tên frame, đồng hồ hai máy |
| robot chưa nạp param | Launch chưa nạp `robot_description` |
| vali chưa cài plugin RViz | Mục 5 |

## 7. Cần robot xác nhận

- `/path` và `/free_paths` có được publish khi chưa chọn điểm không? Nếu không, báo lại để HMI chuyển sang "không bắt buộc".
- Tên node đúng là `/helios_slam` và `/waypointMissionManager` không? HMI dùng hai tên này để chặn chạy đồng thời.
- **Robot hiện không tự dừng khi mất liên lạc với vali** (theo tài liệu bàn giao). Nên có watchdog trên robot để dừng xe.
- `launch_manager` tắt cưỡng bức nếu launch chưa thoát sau vài giây. Lưu map lúc thoát lâu hơn sẽ bị cắt ngang,
  nên HMI luôn gọi `save_map` trước khi gửi stop.
