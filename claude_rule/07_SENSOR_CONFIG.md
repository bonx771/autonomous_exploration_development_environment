# 07. Cấu hình cảm biến, thời gian và hiệu chuẩn

## 1. Bảng tổng hợp

| Cảm biến | Topic | `frame_id` | Tần số | Nguồn timestamp |
|---|---|---|---|---|
| LiDAR | `/rslidar_points` | `rslidar` | ~20 Hz (VERIFIED từ log) | Điểm đầu scan, theo **đồng hồ Jetson** (`ts_first_point: true`, `use_lidar_clock: false`; VERIFIED cấu hình) |
| IMU | `/imu/data_new` | `imu_link` | 25 Hz (VERIFIED cấu hình) | `rospy.Time.now()` lúc giải mã (VERIFIED) |
| Encoder | `/warthog_velocity_controller/odom` | `odom → base_link` | **20 Hz** (đo trên xe 30/12; tham số ghi 50) | Controller, đồng hồ máy tính trong xe |
| EKF | `/outdoor_waypoint_nav/odometry/filtered` | `odom → base_link` | 50 Hz (cấu hình) | EKF |
| IMU gắn sẵn của xe | `/imu/data` | – | 41,7 Hz (đo 30/12) | Hệ này không dùng |
| GNSS, camera | – | – | – | Chưa tích hợp |

## 2. Yêu cầu với đám mây điểm

`registerCloud` đòi hỏi:

- `x`, `y`, `z`: FLOAT32, little-endian. Sai thì **bỏ cả scan**.
- `intensity`: FLOAT32, thiếu thì gán 0.
- `timestamp`: FLOAT64. Thiếu thì chạy tiếp nhưng **không khử méo**, có cảnh báo.
- Giá trị thời gian: tuyệt đối (giây) hoặc tương đối (< 1e8). Phải nằm trong −5 ms … +200 ms so với header.

Vì vậy driver phải dùng kiểu điểm có thời gian (XYZIRT) và đóng dấu theo **điểm đầu**. Cấu hình đang dùng (VERIFIED), file `/home/cuong/warthog/src/lidar_pkg/config/config.yaml`: `lidar_type: RSHELIOS`, `ts_first_point: true`, `use_lidar_clock: false`, `min_distance: 1.2`, `dense_points: false`. Đổi `min_distance` thì đổi cả `lidar_min_range` trong launch.

## 3. Đồng bộ thời gian

| Ngưỡng | Giá trị | Tác dụng |
|---|---|---|
| `max_odom_age`, `max_imu_age` | 0,15 s | Quá ngưỡng thì bỏ scan |
| `history_duration` | 2,0 s | Bộ đệm nội suy |
| `deskew_time_step` | 0,002 s | Bin thời gian |

Toàn bộ là đồng bộ mềm. Hai máy tính dùng hai đồng hồ: ngày 30/12 `rostopic delay` của odometry là 1–4 ms, tức đồng hồ Jetson và xe đang khớp. Kiểm tra lại sau mỗi lần xe tắt nguồn lâu. Vấn đề đã biết: KI-02 (IMU đóng dấu trễ), KI-03 (cuối scan dùng góc cũ).

**Quy trình kiểm tra trên xe**

```bash
rostopic hz /imu/data_new
rostopic hz /rslidar_points
rostopic delay /imu/data_new       # độ trễ so với đồng hồ máy
rostopic delay /rslidar_points     # âm hoặc rất lớn = khác đồng hồ
rostopic echo -n1 /rslidar_points/fields
```

Đánh giá lệch LiDAR–IMU: quay tại chỗ trước một bức tường phẳng. Tường dày lên hoặc cong trong `/registered_scan` là dấu hiệu lệch thời gian hoặc sai ngoại tham số.

## 4. Ngoại tham số hiện dùng

| Từ → tới | Tịnh tiến (m) | Góc | Trạng thái |
|---|---|---|---|
| `base_link → rslidar` | 0; 0; 0,93 | giả định 0 | Đo tay, góc NEED VERIFICATION |
| `base_link → imu_link` | 0,5; 0; 0,2 | giả định 0 | NEED VERIFICATION |
| `base_link → GNSS`, `→ camera` | – | – | Chưa có |

`outdoorSensorInterface` **không** dùng TF `imu_link`; nó đọc thẳng roll/pitch từ IMU và sửa bằng `imu_roll_offset`, `imu_pitch_offset` (đang bằng 0).

Ảnh hưởng: sai góc 1° gây lệch khoảng 17 cm ở 10 m.

### Hiệu chuẩn cần làm (PLANNED)

1. **Roll/pitch/z LiDAR:** đỗ xe trên sàn phẳng đã kiểm bằng thước thủy, khớp mặt phẳng đất, suy ra góc và chiều cao.
2. **Yaw LiDAR:** chạy thẳng 20 m dọc tường, so hướng tường với hướng chạy.
3. **Offset IMU:** đo roll/pitch trung bình, quay xe 180° tại chỗ, đo lại; nửa tổng là offset lắp đặt.
4. **LiDAR–IMU đầy đủ:** chỉ làm sau khi sửa KI-02.

Kết quả phải ghi vào bảng trên kèm ngày đo.

## 5. Bias IMU

Pipeline này không ước lượng bias. Workspace `warthog` có `imu_bias_compensator` với bias gyro tĩnh, nhưng `amcl_odom_tf.launch` không gọi nó. Yaw tuyệt đối lấy từ thiết bị; độ trôi: NEED VERIFICATION.

## 6. Hệ trục IMU

Driver chỉ đổi dấu yaw và gyro z. Trước khi dùng gyro/accel thô cho LIO phải xác nhận theo REP 103:

- Đứng yên trên mặt phẳng: `linear_acceleration.z ≈ +9,81`.
- Nâng đầu xe: pitch **âm**. Nghiêng sang phải: roll **dương**.
- Quay trái: `angular_velocity.z` **dương**.
- Dấu của gyro x, y phải khớp đạo hàm của roll, pitch.

## 7. Bảng tự che khuất

[self_occlusion.yaml](../src/velicle_outdoor/config/self_occlusion.yaml), đo 2026-12-30. **Phải đo lại** khi đổi vị trí LiDAR hoặc lắp thêm thiết bị trên nắp xe.
