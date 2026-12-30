# 01. Cấu hình phần cứng

Chỉ ghi thông số có căn cứ trong mã, cấu hình, log hoặc đo trên xe. Thông số khác để NEED VERIFICATION, không điền theo trí nhớ.

## 1. Trạng thái thiết bị

| Thiết bị | Vai trò | Trạng thái | Căn cứ |
|---|---|---|---|
| Clearpath Warthog (`cpr-w200-0072`) | UGV | **Xác nhận** | ROS master của xe, log chạy thật 28–30/12/2026 |
| Jetson AGX Orin Developer Kit | Tính toán | **Xác nhận** | `/proc/device-tree/model` |
| RoboSense Helios 32 (`H32F70`) | LiDAR 3D | **Xác nhận** | Driver `RSHELIOS`, `self_occlusion.yaml` đo trên xe |
| IMU-500 | IMU/INS | **Xác nhận** có IMU serial; tên model NEED VERIFICATION | `imu_pkg` ở workspace `warthog` |
| IMU gắn sẵn của Warthog | IMU | **Xác nhận** có `/imu/data`; hệ này **không dùng** | Đo trên xe 30/12 |
| Encoder bánh xe | Odometry | **Xác nhận** | `/warthog_velocity_controller/odom` |
| u-blox ZED-F9P | GNSS | **Dự kiến** với repo này | `gps_pkg` ở workspace `warthog`, launch outdoor không gọi |
| RealSense D455 | RGB-D | **Dự kiến** | README nói rõ camera chưa đưa vào launch |

## 2. Máy tính và mạng (VERIFIED 2026-12-30)

| Thông số | Giá trị |
|---|---|
| CPU / RAM | 12 nhân / 61 GiB |
| Chế độ nguồn | MAXN |
| Ổ đĩa | 233 GB, còn trống 146 GB |
| IP phía xe | `192.168.166.207` (eth0) |
| ROS master của xe | `http://192.168.166.1:11311`, chạy trên máy tính trong xe |
| IP LiDAR | `192.168.1.200` (eth0 có thêm địa chỉ `192.168.1.1`) |

Jetson còn một ROS master khác ở `localhost:11311` do dịch vụ `warthog-start-on-boot` mở. Nó **không** phải hệ của xe.

## 3. Warthog

| Thông số | Giá trị | Nguồn |
|---|---|---|
| Footprint dùng cho va chạm | 1,52 × 1,38 m, đối xứng quanh `base_link` | launch `vehicle_length/width` |
| `base_link` cao hơn mặt đất | 0,30 m | launch `base_height_above_ground` |
| Kiểu lái | Skid-steer, `diff_drive_controller` | tham số trên xe |
| Tần số odometry | **20 Hz đo được** (tham số `publish_rate` ghi 50) | `rostopic hz` 30/12 |
| Giới hạn của controller **đang chạy trên xe** | **5,0 m/s; 50 m/s²; 4,0 rad/s; 40 rad/s²** | `rosparam get /warthog_velocity_controller` 30/12 |
| Giới hạn của launch autonomy | 0,80 m/s; 0,50 m/s²; 0,60 rad/s; 1,50 rad/s² | [system_campus_outdoor.launch](../src/velicle_outdoor/launch/system_campus_outdoor.launch) |

**Controller gần như không giới hạn tốc độ. Giới hạn thật duy nhất là safety bridge** (KI-09, [11](11_KNOWN_ISSUES.md)). File `warthog_control/config/control.yaml` trong hai workspace `warthog*` ghi 1,0 m/s và 0,35 rad/s nhưng không phải cấu hình xe đang dùng.

Ưu tiên của `twist_mux` trên xe: `rc_teleop` 10, `joy_teleop` 8, `twist_marker_server` 6, `/cmd_vel` 1. Tay cầm gốc luôn thắng lệnh tự hành.

## 4. LiDAR

| Thông số | Giá trị | Nguồn |
|---|---|---|
| Vị trí so với `base_link` | (0; 0; 0,93) m, góc giả định 0 | launch |
| Góc đứng | −55° … +15° | `SensorView` trong [obstacle_memory.h](../src/local_planner/include/local_planner/obstacle_memory.h) |
| Tầm gần tối thiểu | 1,2 m, khớp giữa driver và launch | `min_distance`, `lidar_min_range` |
| Tần số quét đo được | ~20 Hz (chu kỳ trung vị 0,050–0,051 s) | log `metrics_*` ngày 28–30/12 |
| Trường thời gian mỗi điểm | `timestamp`, FLOAT64 | launch, `registerCloud` |

Quan hệ hình học cần nhớ: LiDAR cao 1,23 m, tia thấp nhất −55° chạm đất phẳng ở **0,86 m**. Trong bán kính đó không bao giờ có điểm mặt đất.

## 5. IMU đang dùng

| Thông số | Giá trị | Nguồn (`/home/cuong/warthog/src/imu_pkg`) |
|---|---|---|
| Kết nối | FTDI USB–UART, 115200 baud | `config/imu_ins_template.yaml` |
| Tần số luồng state | **25 Hz** | chú thích trong file trên |
| Dữ liệu | yaw, roll, pitch, gyro 3 trục, accel 3 trục | `scripts/imu_node.py` |
| Vị trí so với `base_link` | (0,5; 0; 0,2) m, góc giả định 0 | `launch/imu_ins.launch` |
| Đổi dấu | chỉ yaw và gyro z (`yaw_sign = -1`) | `imu_node.py` |
| Nhiễu, bias, dải đo | NEED VERIFICATION | cần datasheet |

IMU gắn sẵn của xe phát `/imu/data` ở 41,7 Hz (đo 30/12). Vị trí lắp và chất lượng: NEED VERIFICATION. Đừng nhầm với `/imu/data_new`.

## 6. Khả năng tích hợp

| Thiết bị | Phân loại |
|---|---|
| Helios 32 | Đã hỗ trợ |
| Encoder | Đã hỗ trợ (qua EKF ngoài repo) |
| IMU | Đã hỗ trợ cho góc nghiêng; **cần sửa driver** mới dùng được cho LiDAR-Inertial SLAM (KI-02) |
| ZED-F9P | Cần adapter và cấu hình |
| D455 | Cần viết thêm module |
| Jetson AGX Orin | Đang dùng; chưa có số đo CPU/RAM/độ trễ khi chạy đủ hệ |
| ROS 2 Jazzy | Cần port; upstream đã có nhánh `jazzy` cho phần CMU |
