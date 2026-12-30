# 13. Nhật ký thay đổi

Mục mới đặt lên đầu. Mẫu:

```text
## YYYY-MM-DD — tiêu đề
- Loại: code | cấu hình | tài liệu | thử nghiệm
- Thay đổi / lý do:
- File:
- Kiểm tra đã chạy:
- Ảnh hưởng, cách quay lại:
```

## 2026-12-30 — Tùy biến `claude_rule/` cho workspace trên Jetson

- **Loại:** tài liệu. Không sửa mã, launch, cấu hình hay dữ liệu.
- **Thay đổi / lý do:** bộ tài liệu gốc viết cho repo `slam_3d` trên máy PC. Đã đổi đường dẫn, môi trường, danh sách package, node, topic, số dòng và trạng thái lỗi theo thực tế ở đây; bỏ phần `lidar_localization` và `route_planner` vì repo này không có; thêm phần tìm đường trên bản đồ 2D.
- **Phát hiện chính:** controller trên xe cho tới 5 m/s và 4 rad/s, trái với `control.yaml` (KI-09); odometry nhảy lần thứ ba ngày 30/12 và kéo theo z tụt (KI-01, KI-04); hai package dự án đang build không tối ưu (KI-10); trùng tên node khi ghép định vị (KI-15); bản đồ 2D hẹp hơn vùng xe từng chạy (KI-16).
- **Kiểm tra đã chạy trên Jetson:** `mission_core_test` 19/19, `route_core_test` 9/9, `footprint_test` 19/19; `mission_system.test` 6/6 kịch bản; đọc tham số và tần số topic trên ROS master của xe, không gửi lệnh nào.
- **Chưa kiểm tra:** chạy tự hành, Gazebo, build lại, quét bản đồ.
- **Quay lại:** bản gốc còn ở `/home/cuong/slam_3d/claude_rule`.

## Lịch sử từ repo `slam_3d`

Hai mục dưới xảy ra ở repo `slam_3d` trên máy PC, trước khi tài liệu được chép sang đây. Giữ lại để biết nguồn gốc; kết quả test trong đó **không** áp dụng cho bản mã ở đây.

## 2026-12-30 — Định vị LiDAR trên bản đồ và global planner

- **Loại:** code (hai package mới), tài liệu. Không sửa file mã cũ nào.
- **Thay đổi / lý do:** `lidar_localization` chỉnh `map → odom` bằng ICP với bản đồ A-LOAM; `route_planner` tìm tuyến A* trên đồ thị lối đi rồi giao cho Mission Manager. Định vị làm trước vì tuyến đúng vẫn sai chỗ khi pose lệch.
- **Giao diện:** thêm topic/service ở mục 3–4 của [06](06_ROS_INTERFACE.md); `map → odom` đổi chủ khi dùng `campus_navigation.launch`.
- **Kiểm tra đã chạy:** unit test 17 + 16 + 3; `navigation_system.test` 3/3; `mission_system.test` 4/4 (mã gốc); phát lại rosbag mô phỏng; launch dừng khi thiếu bản đồ hoặc sai `map_id`.
- **Chưa kiểm tra:** xe thật, bản đồ campus thật, Jetson, RViz.
- **Quay lại:** dùng `system_campus_outdoor.launch`; gỡ hai thư mục package nếu cần.

## 2026-12-30 — Khởi tạo Project Knowledge Base

- **Loại:** tài liệu. Không thay đổi mã nguồn, cấu hình hay dữ liệu gốc.
- **Thay đổi:** tạo `CLAUDE.md` và `claude_rule/` (14 tài liệu + 3 tài liệu tham khảo).
- **Phát hiện chính:** repo không chứa SLAM; ghi nhận KI-01 … KI-13; xác định nguồn gốc mã bằng diff với upstream `noetic@bf0cba7`.
- **Kiểm tra đã chạy:** `mission_core_test` 17/17, `footprint_test` 19/19; kiểm tra liên kết nội bộ; đối chiếu checksum mã nguồn trước và sau.
- **Chưa kiểm tra:** build toàn workspace, `mission_system.test`, Gazebo, phần cứng.
- **Quay lại:** xóa `CLAUDE.md` và `claude_rule/`.
