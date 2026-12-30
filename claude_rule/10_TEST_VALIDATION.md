# 10. Kiểm chứng

## 1. Kết quả đã có

| Hạng mục | Kết quả trên Jetson này | Trạng thái |
|---|---|---|
| `mission_core_test` | 19/19 đạt, 2026-12-30 | VERIFIED |
| `route_core_test` | 9/9 đạt, 2026-12-30 | VERIFIED |
| `footprint_test` | 19/19 đạt, 2026-12-30 | VERIFIED |
| `mission_system.test`: flow, safety, obstacle, slope, route, route_blocked | 6/6 đạt, 2026-12-30, lúc CPU đang bận việc khác | VERIFIED, chỉ mô phỏng |
| Khoảng hở nhỏ nhất thân xe–vật trong mô phỏng | `route` 1,20 m; `route_blocked` **0,05 m** | VERIFIED; hệ quả của AD-09 |
| Build toàn workspace, chạy trên xe | Đã build và chạy 28–30/12 | VERIFIED từ log |
| Tìm đường quanh tường trên xe thật | Chưa có log xác nhận | NEED VERIFICATION |
| Gazebo với bản mã hiện tại | Chưa chạy lại | NEED VERIFICATION |
| Độ chính xác định vị (ATE/RPE) | Chưa có ground truth, chưa có rosbag | NEED VERIFICATION |

**Dữ liệu từ log chạy thật** trong [src/velicle_outdoor/log](../src/velicle_outdoor/log) (VERIFIED):

| Phiên | Quãng đường | Thời gian | Pitch lớn nhất | Ghi chú |
|---|---|---|---|---|
| 28/12 16:44 | 117 m | 322 s | −5,0° | z ổn định (±1 cm) |
| 29/12 15:52 | 749 m | 1290 s | 10,9° | nhảy 4,44 m theo x-y; z tụt 0,93 m cùng lúc |
| 29/12 17:30 | 238 m | 485 s | −8,4° | nhảy 2,22 m; z tụt 0,93 m ngay sau đó |
| 30/12 09:38 | 204 m | 576 s | −9,4° | z ổn định (±1 cm) |
| 30/12 11:05 | 194 m | 434 s | 7,9° | nhảy 4,04 m; z tụt 0,77 m ngay sau đó; file metrics hỏng phần cuối (KI-17) |

Quãng đường và pose lấy từ chính odometry, **không phải** ground truth. Không được dùng làm bằng chứng về độ chính xác. Thời gian tính theo file `trajectory_*`. Đây là dữ liệu thực nghiệm: không xóa, không ghi đè.

## 2. Cảm biến

| Kiểm tra | Cách làm | Mốc đạt (PLANNED) |
|---|---|---|
| Tần số | `rostopic hz` trong 5 phút | LiDAR 20 ±1 Hz; IMU ≥ 100 Hz sau KI-02 |
| Jitter IMU | Độ lệch chuẩn khoảng cách stamp | < 5 ms |
| Lệch đồng hồ | `rostopic delay` | Ổn định, không âm |
| Hệ trục IMU | [07, mục 6](07_SENSOR_CONFIG.md) | Đúng mọi dấu |
| Ngoại tham số | Độ phẳng mặt đất, tường | Góc sai < 0,3° |

## 3. Odometry và SLAM

Với quỹ đạo ước lượng $P_i$, ground truth $Q_i$ và phép căn chỉnh $S$:

$$ATE_{RMSE} = \sqrt{\tfrac1n\sum\|trans(Q_i^{-1} S P_i)\|^2},\qquad
E_i = (Q_i^{-1}Q_{i+\Delta})^{-1}(P_i^{-1}P_{i+\Delta}),\quad RPE_{RMSE} = \sqrt{\tfrac1m\sum\|trans(E_i)\|^2}$$

$$Drift(\%) = 100\cdot\frac{\|sai\ số\ khép\ vòng\|}{quãng\ đường}$$

| Chỉ tiêu | Ground truth | Mốc ban đầu (PLANNED) |
|---|---|---|
| ATE trên 500 m | RTK trạng thái fixed | < 0,3 m |
| RPE đoạn 10/50/100 m | RTK | < 1% |
| Khép vòng ngang / z | Mốc sơn trên đất | < 0,2 m / < 0,1 m |

Công cụ: `evo` (chưa cài):

```bash
evo_ape bag <file.bag> <topic_ground_truth> <topic_uoc_luong> -a
evo_rpe bag <file.bag> <topic_ground_truth> <topic_uoc_luong> -a --delta 50 --delta_unit m
```

Nhớ trừ tay đòn ăng-ten GNSS trước khi so. Đánh giá z riêng, vì EKF hiện ép z = 0.

## 4. Bản đồ và loop closure

- Độ dày tường: RMS khoảng cách điểm tới mặt phẳng khớp cục bộ.
- Tách lớp: quét cùng khu vực hai lần, đo khoảng cách hai lớp mặt đất/tường.
- Khoảng cách kiểm tra: đo bằng thước laser ít nhất 5 cạnh rồi so với bản đồ.
- Loop closure (khi có): precision phải là 100% trên tập thử, vì một vòng sai làm hỏng cả bản đồ; sau đó mới xét recall.

## 5. Hiệu năng

| Chỉ tiêu | Cách đo | Mốc (PLANNED) |
|---|---|---|
| CPU, RAM, GPU, nhiệt | `tegrastats` ≥ 30 phút | Không giảm xung, RAM không tăng mãi |
| Độ trễ | `rostopic delay /state_estimation`, `/terrain_map` | p95 < 100 ms |
| Bỏ scan | So số message vào/ra trên cùng bag | 0 |
| Thời gian tìm đường | Log `Route from … (… ms)` của `routePlanner` | < 1 s |
| Thời gian planner | Log `localPlanner ... compute mean/max` mỗi 5 s | max < 50 ms |

Luôn ghi: chế độ nguồn, build type, và tiến trình khác đang chiếm CPU (`top`). Jetson này cũng dùng để phát triển nên kết quả đo dễ bị nhiễu.

## 6. Kịch bản thực địa

| ID | Kịch bản | Mục đích |
|---|---|---|
| F1 | Vòng kín 200–500 m trên đường nhựa | Đối chứng |
| F2 | Cỏ, sỏi, đất mềm | Trượt bánh |
| F3 | Lên xuống dốc đã đo độ cao | z, pitch |
| F4 | Bãi trống | Suy biến LiDAR |
| F5 | Quay tại chỗ, tăng tốc gấp, gờ giảm tốc | Khử méo, rung |
| F6 | Nhiều người qua lại | Vật động |
| F7 | Che/mất GNSS 30/60/120 s | Chuyển nguồn |

Mỗi kịch bản chạy ≥ 3 lần; giữ bag thô để mọi phương pháp chạy trên **cùng dữ liệu**.

## 7. Lỗ hổng test hiện tại

- Mọi kịch bản dùng thế giới giả lập: không cây, không méo scan, không trễ IMU, odometry không trôi.
- `fake_warthog.py` không phát trường `timestamp`: khử méo chưa được test.
- Chưa có test cho việc bám cao độ với `map → odom` có z khác 0 (KI-01).
- Chưa có test cho IMU tần số thấp hoặc trễ.
- Chưa có test cho odometry nhảy (KI-04), dù đã xảy ra ba lần trên xe.

## 8. Mẫu ghi kết quả

```text
ID | Ngày | Commit/bản mã | Phần cứng, chế độ nguồn | Bag | Cấu hình khác mặc định
Kết quả: ATE / RPE / khép vòng / CPU / độ trễ p95
Kết luận: đạt / không đạt, lý do
```
