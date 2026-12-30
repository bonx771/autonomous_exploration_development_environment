# 09. Quy tắc phát triển

"PHẢI" là bắt buộc. Muốn làm khác cần người phụ trách đồng ý và ghi vào CHANGELOG.

## 1. Kiến trúc

1. PHẢI giữ hợp đồng `/state_estimation` + `/registered_scan` ([03, mục 3](03_SYSTEM_ARCHITECTURE.md)).
2. Mỗi cạnh TF và mỗi topic điều khiển có đúng **một** node phát. `/cmd_vel` chỉ do safety bridge phát; `/mission/run_permission` chỉ do Mission Manager phát.
3. KHÔNG tạo node trùng chức năng. Tìm trong [05](05_SOURCE_CODE_MAP.md) và [06](06_ROS_INTERFACE.md) trước khi viết mới.
4. Tách thuật toán khỏi ROS để test được, theo mẫu `mission_core.h`, `route_core.h`, `footprint_planner.h`.
5. SLAM/định vị KHÔNG được phát lệnh vận tốc.

## 2. An toàn (ưu tiên cao nhất)

1. KHÔNG tắt `use_footprint_collision`, `use_mission_manager`, timeout hoặc cơ chế khóa để "cho chạy được".
2. KHÔNG tăng giới hạn tốc độ/gia tốc nếu không được yêu cầu rõ.
3. Safety bridge là giới hạn tốc độ thật duy nhất: controller trên xe cho tới 5 m/s và 4 rad/s (KI-09). Không phát lệnh nào vào `/cmd_vel` hay `/warthog_velocity_controller/cmd_vel` mà không qua bridge.
4. Lỗi dữ liệu thì dừng xe, không đoán.
5. AI KHÔNG tự chạy launch xe thật, gọi `/mission/command` START hay phát `/cmd_vel` khi chưa được yêu cầu trực tiếp. Terminal mặc định trỏ tới ROS master của xe thật: chỉ dùng lệnh đọc (`rostopic hz`, `echo`, `rosparam get`).
6. KHÔNG thêm vùng cấm cứng quanh thân xe hay bộ nhớ vật cản kéo dài (AD-09). Cần đi xa vật hơn thì chỉnh chi phí mềm.
7. Thay đổi trong chuỗi `outdoorSensorInterface → terrain → planner → follower → bridge` PHẢI qua test tự động, rồi thử với `command_output_enabled:=false`, rồi mới chạy thật.

## 3. Sửa code

1. Đọc luồng gọi và liệt kê module bị ảnh hưởng trước khi sửa.
2. Thay đổi tối thiểu. Không kèm định dạng lại, đổi tên hay dọn dẹp ngoài phạm vi.
3. Tính năng mới trong mã CMU PHẢI có tham số, mặc định giữ hành vi gốc (mẫu: `slopeCompensation = false`).
4. **Giữ kiểu xuống dòng của file.** File `.cpp` của CMU dùng CRLF, kể cả `localPlanner.cpp`, `pathFollower.cpp`, `terrainAnalysis.cpp`, `waypoint_tool.cpp`; file của dự án dùng LF. Đổi hàng loạt làm mất khả năng diff với upstream.
5. Không sửa tay dữ liệu trong `src/local_planner/paths/`.
6. Không xóa code khi chưa nêu lý do.
7. Mã ở đây được chép sang `/home/cuong/warthog/src/warthog_campus_navigation` (dùng cho `final_3D.launch`), có sửa thêm. Sửa lỗi trong phần dùng chung thì báo để quyết định có sửa cả bản kia không; không tự sửa workspace khác.

## 4. Đặt tên

| Đối tượng | Quy ước đang dùng |
|---|---|
| Package | `snake_case`; giữ `velicle_outdoor` |
| Node, file C++ của node | `camelCase` (`outdoorSensorInterface`) |
| Header thư viện | `snake_case.h` |
| Class / hàm / biến thành viên (mã dự án) | `PascalCase` / `camelCase` / `snake_case_` |
| Tham số trong package dự án | `snake_case`; node CMU giữ `camelCase` |
| Topic | `snake_case`, có namespace của package |
| Mã trong file CMU | Theo phong cách của file đó |

## 5. C++

- C++14 khi còn Noetic. Build sạch với `-Wall -Wextra`.
- Kiểm tra NaN/Inf, quaternion bằng 0, kiểu trường PointCloud2 ở biên vào.
- Bảo vệ dữ liệu dùng chung bằng mutex khi dùng `AsyncSpinner`; không giữ khóa khi tính nặng.
- Trong vòng lặp theo điểm: `reserve`, tránh cấp phát và tra TF từng điểm.
- Góc trong mã là radian. Tên tham số hoặc chú thích PHẢI ghi đơn vị; `maxYawRate` của pathFollower dùng **độ/s**.

## 6. Python

- Python 3.8 (Noetic). Dùng cho driver, công cụ, test; không xử lý từng điểm LiDAR ở luồng thời gian thực.
- Script có shebang `#!/usr/bin/env python3` và xuống dòng LF.
- Đọc serial không được chặn tới mức làm trễ timestamp (xem KI-02).

## 7. ROS

1. Message PHẢI có `header.stamp` là **thời điểm đo**, không phải thời điểm xử lý.
2. Frame theo REP 103/105; `map → odom → base_link → cảm biến`.
3. Đổi tên/kiểu Topic, TF, Service là thay đổi giao diện: phải xin xác nhận và cập nhật [06](06_ROS_INTERFACE.md).
4. Ưu tiên remap trong launch hơn sửa tên trong mã.
5. Mọi đầu vào quan trọng phải có timeout.

## 8. Tham số

- Đặt ở **đầu launch** một lần, truyền xuống bằng `$(arg ...)`; không lặp giá trị.
- Tham số xuất hiện ở nhiều node phải lấy cùng một nguồn (`max_angular_speed` → planner, follower, bridge).
- Giá trị đo trên xe phải ghi ngày và cách đo.
- Kiểm tra miền giá trị khi khởi động; sai thì báo lỗi và không chạy.

## 9. Log và xử lý lỗi

- `ROS_*_THROTTLE` cho cảnh báo lặp; không in từng scan ở mức INFO.
- Thông điệp nêu: chuyện gì, giá trị nào, hậu quả gì.
- Dùng phương án dự phòng thì PHẢI cảnh báo. Không nuốt lỗi.

## 10. Dependency

Trước khi thêm/nâng cấp, trả lời: cần để làm gì; có trên Noetic và Jazzy, arm64 không; giấy phép; ảnh hưởng package nào; cách quay lại. Khai báo trong `package.xml` và `CMakeLists.txt`, cập nhật [02](02_SOFTWARE_ENV.md).

## 11. Git

Repo có Git, nhánh `main`, remote `origin` (VERIFIED). Phần tìm đường trên bản đồ 2D còn **chưa commit**: xem KI-07. Trước khi sửa một file, chạy `git status` để biết nó có thay đổi chưa lưu của người khác không.

- Nhánh: `main` luôn build được; `feature/<tên>`, `fix/KI-xx-<tên>`, `exp/<tên>`.
- Commit: `<package>: <việc làm>`; mỗi commit một mục đích; nêu mã KI nếu có.
- Không commit bag, bản đồ PLY lớn, `build/`, `devel/`.
- Không đổi lịch sử nhánh chung. AI chỉ commit/push khi được yêu cầu.

## 12. Build và kiểm thử

1. Sau mỗi thay đổi C++: build package liên quan và chạy unit test tương ứng.
2. Sửa lỗi PHẢI kèm test tái hiện khi khả thi.
3. Không báo "đã kiểm tra" nếu chưa chạy. Ghi rõ phần chưa chạy và lý do.

## 13. Phân loại thay đổi

| Mức | Ví dụ | Yêu cầu |
|---|---|---|
| Nhỏ | Sửa lỗi cục bộ, tài liệu | Làm và báo cáo |
| Vừa | Tham số, hành vi một node | Nêu ảnh hưởng, test |
| Lớn | Giao diện, TF, dependency, cấu trúc thư mục, xóa file | **Xin xác nhận trước** |
| An toàn | Bridge, footprint, mission, giới hạn tốc độ | Xin xác nhận + test đầy đủ + chạy thử có kiểm soát |

## 14. Rollback

1. Dừng xe, khóa bridge.
2. Đã commit: `git revert <commit>`, build lại, chạy lại test.
3. File chưa commit thì Git không cứu được: sao lưu hoặc nhờ người phụ trách commit **trước** khi sửa.
4. Lỗi do tham số: ghi đè trên dòng lệnh `roslaunch`, chưa sửa file.
5. Ghi sự cố vào [11](11_KNOWN_ISSUES.md) và [13](13_CHANGELOG.md).

## 15. Cập nhật tri thức

| Thay đổi về | Cập nhật |
|---|---|
| Module, luồng dữ liệu | 03, 05 |
| Topic/TF/Service/launch | 06 |
| Cảm biến, hiệu chuẩn | 01, 07 |
| Dependency, build | 02, 08 |
| Lỗi mới hoặc đã sửa | 11 |
| Kết quả thử nghiệm | 10 |
| Mọi thay đổi đáng kể | 13 |
