# 12. Lộ trình phát triển

Toàn bộ là PLANNED trừ khi ghi khác. Mốc số ở [10](10_TEST_VALIDATION.md).

## 1. Giai đoạn

| GĐ | Nội dung | Điều kiện hoàn thành | Phụ thuộc |
|---|---|---|---|
| **G0** Nền | Đã có: build, driver, A-LOAM, bản đồ, Git, 6 kịch bản hệ thống. Còn: commit phần tìm đường 2D (KI-07) | Cây Git sạch, mọi test đạt | – |
| **G1** Sửa nền | KI-01, KI-04, KI-02, KI-03, KI-08, KI-10; hiệu chuẩn | z không trôi; odometry không nhảy; IMU ≥ 100 Hz, jitter < 5 ms | G0 |
| **G2** Dữ liệu | Bag thô cho F1–F7 (KI-06), có RTK | Phát lại được, đủ topic | G1 (F1 thu trước được) |
| **G3** Đối chứng | EKF, A-LOAM, Kinematic-ICP, GLIM trên cùng bag | Bảng ATE/RPE/tải | G2 |
| **G4** Tích hợp | Đã có: tìm đường trên bản đồ 2D. Còn: đưa `lidar_localization` từ `slam_3d` sang, xử lý KI-15, thử trên xe, GNSS cho vị trí đầu | Chạy waypoint từ điểm xuất phát bất kỳ | G3 |
| **G5** Cải tiến | Hướng nghiên cứu ở mục 4 | Hơn đối chứng, có thử nghiệm bỏ thành phần | G4 |
| **G6** Port Jazzy | Lớp điều hướng sang ROS 2 | Qua lại toàn bộ test | song song được từ G3 |

## 2. Ứng viên SLAM

| Phương án | Phù hợp | Rủi ro với hệ này | Vai trò |
|---|---|---|---|
| A-LOAM | Đã dùng trên xe, bản sửa ở `warthog_full` | Không IMU, không loop closure | Đối chứng |
| Kinematic-ICP | Dùng TF odometry bánh xe, không cần IMU, hỗ trợ Jazzy | README yêu cầu chuyển động chủ yếu trên mặt phẳng: yếu trên dốc | Baseline đầu tiên |
| GLIM | Tối ưu toàn cục, gói Jazzy, đã thử trên Jetson Orin | Chế độ ghép IMU cần KI-02; module GNSS nằm trong `glim_ext`, tác giả ghi rõ không bảo trì | Lõi lập bản đồ |
| FAST-LIO2 | LIO nhẹ, có nhánh `ROS2` | Không có loop closure; cần đồng bộ LiDAR–IMU; chưa có cấu hình RoboSense | LIO so sánh |
| LIO-SAM | Factor graph, GNSS, loop closure; có nhánh `ros2` | Cần IMU 9 trục | Không ưu tiên |

Quyết định cuối chỉ đưa ra sau G3, dựa trên số đo.

## 3. Chiến lược ROS 2

1. Giữ Noetic trên Jetson của xe để thu dữ liệu và làm đối chứng. Không nâng JetPack trên máy này khi chưa có máy dự phòng.
2. Thử SLAM trên Jazzy ngoại tuyến bằng bag chuyển đổi (công cụ `rosbags`).
3. Phần CMU: lấy từ nhánh `jazzy` chính thức của upstream (VERIFIED: có 9 package, dùng `ament_cmake` + `rclcpp`), **không tự port lại**.
4. Chỉ port phần dự án: `velicle_outdoor`, `waypoint_mission`, và các bản sửa trong `local_planner`, `terrain_analysis`, `waypoint_rviz_plugin`. `mission_core.h`, `route_core.h`, `footprint_*.h`, `obstacle_memory.h` không phụ thuộc ROS nên chuyển gần như nguyên trạng.

## 4. Hướng nghiên cứu

| Hướng | Hạn chế đã xác định | Phương pháp | Khả thi |
|---|---|---|---|
| **R1** Encoder thích nghi trượt | EKF tin `vx, vy` với hiệp phương sai cố định | Factor bánh xe, trọng số theo chênh lệch bánh xe–gyro–LiDAR | Cao |
| **R2** Ràng buộc mặt đất | z phẳng; bám z lỗi | Đưa mặt đất/gradient của `terrain_analysis` thành factor | Cao |
| **R3** Nhận biết suy biến | Không có cờ mất định vị | Trị riêng ma trận thông tin; hướng không quan sát được lấy từ encoder | Trung bình |
| **R4** GNSS theo chất lượng | Phải xuất phát đúng gốc | Factor robust theo trạng thái RTK | Cao |
| **R5** Chống rung | IMU 25 Hz | Khử méo liên tục theo thời gian | Phụ thuộc KI-02 |
| **R6** Bản đồ ngữ nghĩa | Vật động làm bẩn bản đồ | Camera + LiDAR | Trung bình |

Trục đề xuất: **R1 + R2 + R3** — LiDAR–encoder–địa hình có nhận biết trượt và suy biến cho UGV skid-steer. Phải khảo sát tài liệu trước khi tuyên bố tính mới.

Yêu cầu chung: nêu giả thuyết trước khi chạy; so trên cùng bag; có thử nghiệm bỏ từng thành phần; báo cáo cả trường hợp thất bại.

## 5. Việc kế tiếp

1. Người phụ trách: commit phần tìm đường 2D (KI-07).
2. Từ lần chạy tới: truyền `adjust_z_from_terrain:=false` và ghi rosbag (KI-01, KI-06).
3. Dùng bag đó tìm nguyên nhân odometry nhảy (KI-04).
4. Sửa KI-01 kèm test.
5. Build lại với `Release` khi xe không chạy (KI-10).
6. Sửa driver IMU (KI-02).
7. Kiểm chứng `lidar_localization` bằng bag thật theo [PROMPT_JETSON_DINH_VI_LIDAR.md](../PROMPT_JETSON_DINH_VI_LIDAR.md), rồi mới tích hợp.
