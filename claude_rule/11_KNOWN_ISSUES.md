# 11. Lỗi và hạn chế đã biết

Trạng thái: OPEN, MITIGATED (có cách tránh), FIXED. Mức: P0 (chặn) → P3.

| ID | Vấn đề | Mức | Căn cứ | Trạng thái |
|---|---|---|---|---|
| KI-01 | Bám cao độ lẫn frame `map`/`odom`, z tụt và trôi | P0 | VERIFIED mã và log, gần nhất 30/12 11:05 | OPEN, có cách tránh |
| KI-02 | IMU 25 Hz và timestamp trễ | P0 | VERIFIED mã/cấu hình | OPEN |
| KI-03 | Cuối scan khử méo bằng góc cũ, không cảnh báo | P1 | VERIFIED mã; mức ảnh hưởng INFERRED | OPEN |
| KI-04 | Odometry nhảy tới 4,44 m | P0 | VERIFIED 3 log; nguyên nhân chưa rõ | OPEN |
| KI-05 | Không có định vị toàn cục | P1 | VERIFIED | OPEN; mã thử nghiệm ở `slam_3d` |
| KI-06 | Chưa có rosbag thật | P1 | VERIFIED: không tìm thấy bag nào của xe | OPEN |
| KI-07 | Phần tìm đường 2D chưa commit | P1 | VERIFIED `git status` | OPEN |
| KI-08 | README ghi giới hạn tốc độ sai | P2 | VERIFIED | OPEN |
| KI-09 | Controller trên xe gần như không giới hạn tốc độ | P1 | VERIFIED tham số trên xe | OPEN |
| KI-10 | Package dự án đang build không tối ưu | P2 | VERIFIED cờ biên dịch | OPEN, có cách tránh |
| KI-11 | `visualizationTools` chậm dần theo bản đồ | P2 | Log VERIFIED; nguyên nhân INFERRED | OPEN |
| KI-12 | Script Python CRLF | P3 | VERIFIED | OPEN |
| KI-13 | `footprint_safety_margin = 0` | – | VERIFIED | **Đã chốt**, không phải lỗi |
| KI-14 | Mất định vị không chặn xe tại bridge | P2 | VERIFIED mã | OPEN |
| KI-15 | Trùng tên node khi ghép `campus_navigation.launch` | P1 | VERIFIED mã | OPEN, chỉ khi tích hợp |
| KI-16 | Bản đồ 2D không phủ hết vùng xe từng chạy | P2 | VERIFIED log và bản đồ | OPEN |
| KI-17 | Log hỏng phần cuối khi máy tắt đột ngột | P3 | Log VERIFIED; nguyên nhân INFERRED | OPEN |

## KI-01. Bám cao độ địa hình lẫn hệ tọa độ

**Vị trí:** [outdoorSensorInterface.cpp](../src/velicle_outdoor/src/outdoorSensorInterface.cpp), `terrainCallback` dòng 806; dùng lại ở dòng 342 và 880.

**Nguyên nhân:** `desired_base_z` tính từ điểm đất trong `map`, nhưng được dùng làm z trong `odom` rồi nhân tiếp `T(map←odom)` có z = −0,926 m. Độ lệch bị cộng hai lần và tạo vòng phản hồi: mỗi cập nhật z tụt thêm 0,04 m.

**Bằng chứng:** tính theo mã cho z của sensor 0,004 → −0,922, rồi −0,04 m mỗi bước. Log ghi:
- 28/12 15:37: 0,004 → −0,896, trôi tới −1,84
- 29/12 15:52: 0,004 → −0,926, dừng quanh −1,006
- 29/12 17:30: 0,004 → −0,924
- 30/12 11:05: 0,004 → −0,77, xuống tới −0,89

Log không lưu cấu hình launch lúc chạy, nên đây là độ khớp số học, chưa phải chạy tái hiện.

**Vì sao thường ẩn:** `terrain_radius` 0,8 m nhỏ hơn 0,86 m là điểm chạm đất gần nhất. Bình thường không có điểm nào nên chức năng không hoạt động và z đứng yên.

**Khi nào nó bật lên:** ba phiên 29–30/12 z đều tụt ngay lúc hoặc ngay sau khi odometry nhảy (KI-04), trong vòng 0,3 s. Hợp lý vì cú nhảy đặt xe lên chỗ có sẵn điểm đất cũ trong terrain map (INFERRED). Phiên 28/12 z tụt lúc xe đứng yên, không có cú nhảy. Sửa KI-01 không làm hết KI-04, và ngược lại.

**Tránh:** `adjust_z_from_terrain:=false` trên dòng lệnh; mặc định trong launch vẫn là `true`. **Không tăng `terrain_radius` trước khi sửa.**

**Sửa (PLANNED):** đổi cao độ đất về `odom` trước khi lưu (trừ z của `T(map←odom)`, hợp lệ khi phép quay chỉ có yaw); sau đó tăng bán kính khoảng 1,5 m; thêm test với `map → odom` có z ≠ 0.

## KI-02. IMU chưa đủ chất lượng thời gian

**Vị trí:** ngoài repo, `/home/cuong/warthog/src/imu_pkg`.

- Luồng state cấu hình 25 Hz.
- `serial.read(256)` với timeout 50 ms: ở 25 Hz không đủ 256 byte nên thường chờ hết timeout; các khung bị gom rồi đóng dấu lúc giải mã. Sai lệch có thể tới ~50 ms.
- Ở 0,6 rad/s, 50 ms ≈ 1,7° ≈ 0,3 m tại 10 m.

**Ảnh hưởng:** chưa dùng được LiDAR-Inertial SLAM ghép chặt; khử méo kém.

**Sửa (PLANNED):** đọc `max(1, in_waiting)`; dùng bộ đếm thời gian của thiết bị nếu có; nâng tần số theo tài liệu hãng. Với khung tối thiểu 73 byte, 115200 baud cho khoảng 100 Hz, 200 Hz cần baud cao hơn. Kiểm tra hệ trục ([07, mục 6](07_SENSOR_CONFIG.md)). Xe có sẵn một IMU khác phát `/imu/data` 41,7 Hz; có thay được không: NEED VERIFICATION.

## KI-03. Khử méo ở cuối scan

`interpolationBounds` (dòng 251) trả về mẫu cuối nếu chưa quá 0,15 s, và điểm vẫn được đếm là đã khử méo. Với IMU 25 Hz và scan 50 ms, phần đáng kể của scan có thể rơi vào đây. **Sửa (PLANNED):** chờ mẫu IMU phủ hết scan với giới hạn trễ, hoặc ngoại suy bằng gyro; đếm riêng số điểm bị giữ mẫu.

## KI-04. Odometry nhảy

| Phiên | Giây thứ | Nhảy | Hướng xe đổi |
|---|---|---|---|
| 29/12 15:52 | 389 | 4,44 m trong 0,26 s | ~0° |
| 29/12 17:30 | 484 | 2,22 m trong 0,05 s | ~0° |
| 30/12 11:05 | 180 | 4,04 m trong 0,06 s, rồi 0,98 m ở giây 183 | 0,5° |

Vượt khả năng của xe. Hướng gần như không đổi trong cả ba lần, nên nghi ngờ phần vận tốc bánh xe hoặc bước tích phân của EKF hơn là yaw của IMU (INFERRED). Giả thuyết khác: mất gói mạng giữa xe và Jetson làm EKF tích phân một khoảng thời gian dài, controller hoặc EKF khởi động lại. Cần bag có `/warthog_velocity_controller/odom` và EKF để tách nguyên nhân. Hiện mission chuyển FAULT khi pose nhảy hơn 1 m, cộng 2 m cho mỗi giây giữa hai mẫu.

## KI-05. Không có định vị toàn cục

`map → odom` là hằng số trong launch. Xuất phát sai vị trí hoặc hướng thì mọi waypoint và cả đường vòng qua tường lệch theo. Trôi odometry không được sửa. Hướng xử lý: đưa `lidar_localization` từ `/home/cuong/slam_3d` sang, theo [PROMPT_JETSON_DINH_VI_LIDAR.md](../PROMPT_JETSON_DINH_VI_LIDAR.md).

## KI-06. Chưa có rosbag thật

Không có bag nào của xe trên máy này, nên chưa phát lại được các cú nhảy odometry, chưa đo được khử méo và chưa kiểm chứng được định vị. Lệnh ghi: [08, mục 6](08_BUILD_DEPLOY.md). Ghi thêm bag của mọi lần chạy cho tới khi bắt được KI-04.

(Bản tài liệu gốc ghi KI-06 là thiếu `rslidar_sdk`, `aloam_velodyne`, bản đồ. Trên Jetson này cả ba đều có.)

## KI-07. Phần tìm đường 2D chưa commit

Chỉ có trên ổ đĩa máy này: `routePlanner.cpp`, `route_core.h`, `route_core_test.cpp`, `PlanRoute.srv`, `maps/map_2D/`, và 20 file sửa dở trong `velicle_outdoor`, `waypoint_mission`, `waypoint_rviz_plugin`. Hỏng ổ đĩa hoặc `git checkout` nhầm là mất. Cần người phụ trách commit hoặc cho phép commit.

## KI-08. README lệch launch

[README của velicle_outdoor](../src/velicle_outdoor/README.md) ghi 0,50 m/s và 0,50 rad/s; launch đặt 0,80 m/s và 0,60 rad/s.

## KI-09. Controller trên xe không giới hạn tốc độ

`rosparam get /warthog_velocity_controller` trên xe (30/12): 5,0 m/s, 50 m/s², 4,0 rad/s, 40 rad/s². Vì vậy:

- Giới hạn thật duy nhất là `cmd_vel_safety_bridge` và các `arg` đầu launch. Lệnh phát thẳng vào `/cmd_vel` có thể làm xe chạy rất nhanh.
- `control.yaml` trong `warthog` và `warthog_full` (0,35 rad/s) **không** phải cấu hình xe đang dùng. Đừng lấy nó làm căn cứ.
- Dự đoán va chạm (`rollout`) dùng 0,60 rad/s và 1,50 rad/s², khớp bridge. Lo ngại trong bản tài liệu gốc, rằng xe quay chậm hơn dự đoán vì controller chặn ở 0,35 rad/s, không đúng với xe này.

**Sửa (PLANNED):** đặt giới hạn hợp lý trên máy tính trong xe làm lớp bảo vệ thứ hai. Đây là thay đổi an toàn trên xe, cần người phụ trách quyết định.

## KI-10. Build type

`velicle_outdoor` và `waypoint_mission` không đặt `CMAKE_BUILD_TYPE`. Bản build hiện tại của hai package này không có cờ `-O` nào, trong khi các package CMU có `-O3`. Ảnh hưởng nhất là vòng lặp từng điểm của `registerCloud` và tìm đường trong `routePlanner` (test `route_core_test` mất 580 ms bản hiện tại, 108 ms với `-O2`). **Tránh:** `catkin_make -DCMAKE_BUILD_TYPE=Release`.

## KI-11. Node hiển thị quá tải

[visualizationTools.cpp](../src/visualization_tools/src/visualizationTools.cpp) lọc lại toàn bộ đám mây tích lũy mỗi scan (dòng 164). Phiên 749 m, log chỉ còn 11,5 Hz trung bình so với 20 Hz. Có thể tắt bằng `run_saved_map_visualization:=false` khi đo hiệu năng; khi đó không có log quỹ đạo.

## KI-12. Python CRLF

Script trong `joystick_drivers` dùng CRLF; shebang `python3\r` có thể làm chạy trực tiếp thất bại. Không ảnh hưởng cấu hình outdoor mặc định (`run_ps3joy=false`).

## KI-13. Không có vùng đệm cứng (đã chốt)

Planner chỉ cấm chạm thân xe và ưu tiên đi xa vật trong 0,4 m. Người phụ trách chọn như vậy ngày 29/12: với biên 0,25 m trước đó, vài điểm LiDAR sót lại gần xe làm xe đứng yên sau khi nhận waypoint. **Không** đề xuất tăng lại `footprint_safety_margin`; muốn đi xa vật hơn thì chỉnh `preferred_clearance`, `clearance_weight`.

## KI-14. Mất định vị không chặn xe tại bridge

Ở đây chỉ có Mission Manager phát hiện pose nhảy hơn 1 m, và chỉ khi nhiệm vụ đang READY/RUNNING. Pose trôi từ từ thì không ai phát hiện. **Sửa (PLANNED):** khi có bộ định vị, cho safety bridge nhận thẳng trạng thái của nó; phải được đồng ý vì sửa mã an toàn.

## KI-15. Trùng tên node khi ghép định vị

`campus_navigation.launch` trong `slam_3d` đặt tên node của nó là `routePlanner` và gọi lại `system_campus_outdoor.launch`. Bản launch ở đây cũng có node `routePlanner` khi `run_map_2D=true`, nên roslaunch sẽ báo `multiple nodes named` và không chạy. **Sửa khi tích hợp:** thêm `<arg name="run_map_2D" value="false"/>` vào chỗ gọi, hoặc chọn một trong hai planner.

## KI-16. Bản đồ 2D hẹp hơn vùng hoạt động

`map_2D` phủ x −22,2…55,6 m, y −37,0…47,8 m. Các phiên trước có xe ra tới x = 122 m (29/12) và 76 m (30/12), tính theo odometry chưa sửa. Waypoint ngoài bản đồ bị từ chối. Cần đi xa hơn thì tạo lại bản đồ 2D rộng hơn từ PLY, hoặc chạy với `run_map_2D:=false` và tự chấm điểm qua góc tường.

## KI-17. Log hỏng khi tắt máy đột ngột

`metrics_2026-12-30-11-5-33.txt` kết thúc bằng 15.407 byte 0. Khả năng cao do mất điện hoặc tắt máy khi chưa dừng launch (INFERRED). Dừng launch bằng Ctrl+C trước khi tắt nguồn. Script đọc log phải bỏ byte 0 và dòng cuối.
