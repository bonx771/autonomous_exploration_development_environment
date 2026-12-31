# `waypoint_mission`: nhiệm vụ nhiều waypoint cho Warthog

```text
RViz (chấm điểm, phím R/P/S)      Vali điều khiển (sau này)
      |      \                      /
      |       v                    v
      |    service /mission/command
      |               |
      |    waypointMissionManager ---- /mission/run_permission ----+
      |               | /way_point (một điểm mỗi lúc)              |
      |               v                                            v
      |         localPlanner -> /path -> pathFollower -> cmdVelSafetyBridge -> /cmd_vel
      |
      +--> service /mission/plan_route: routePlanner tìm đường vòng qua tường trên /map_2D
```

Mission Manager không biết lệnh đến từ RViz hay từ nơi khác. Local planner vẫn
chỉ nhận một waypoint và vẫn là phần duy nhất tránh vật cản.

## Dùng với RViz

```bash
roslaunch velicle_outdoor system_campus_outdoor.launch
```

| Phím / chuột | Tác dụng |
|---|---|
| `W` | Bật công cụ chấm điểm khi con trỏ đang ở khung 3D; bấm lần nữa hoặc `Esc` để tắt |
| Chuột trái | Thêm waypoint vào danh sách nháp, xe không chạy |
| `Backspace` / `C` | Xóa điểm nháp cuối / xóa toàn bộ danh sách nháp |
| `R` | Bắt đầu nhiệm vụ; nếu đang PAUSED thì chạy tiếp waypoint hiện tại |
| `P` | Tạm dừng, giữ nhiệm vụ |
| `S` | Dừng và hủy nhiệm vụ |

`R`, `P`, `S`, `C`, `Backspace` có tác dụng trong toàn cửa sổ RViz với mọi công cụ,
trừ khi đang gõ trong ô nhập liệu. Khi đang chấm điểm, chuột giữa, chuột phải,
con lăn và `Shift` + chuột vẫn di chuyển góc nhìn.

Panel **Waypoint Mission** hiển thị danh sách, tiến độ và lý do xe chưa chạy. Nút
**Reuse** chép tuyến của nhiệm vụ trước vào danh sách nháp. Điểm chấm trong lúc xe
đang chạy được giữ làm nháp cho nhiệm vụ sau.

Màu waypoint: xám = chưa tới, xanh dương = đang tới, xanh lá = đã tới, đỏ = lỗi.
Đường màu cam nối vị trí xe và các waypoint theo thứ tự. Nó chỉ tránh tường có trong
bản đồ 2D, **không phải** đường đã kiểm tra an toàn; đường an toàn là `/path` (xanh lá,
do local planner tính từ LiDAR).

## Waypoint khuất sau tường

Local planner chỉ nhìn khoảng 7 m và đi thẳng về phía waypoint, nên sẽ kẹt trước tường
nếu đích nằm bên kia. Mỗi khi danh sách nháp thay đổi, RViz hỏi `routePlanner`; node này
tìm đường trên bản đồ 2D và thêm waypoint trung gian ở các góc cua. Đường và các điểm đó
hiện ra ngay để xem trước, xe chỉ chạy khi bấm `R`. Lúc bấm `R`, đường được tính lại từ
vị trí hiện tại của xe.

- Điểm trung gian là chấm nhỏ, tên `WP2.1`, `WP2.2`: điểm thứ nhất, thứ hai trên đường
  tới `WP2`. Trong panel, cột Status của chúng ghi *Around wall*.
- Điểm trung gian được tính là đã qua khi xe cách nó không quá 1 m, hoặc khi xe đã vượt
  qua góc cua đó trong phạm vi 3 m. Nhờ vậy có vật đứng đúng chỗ đó xe vẫn đi tiếp.
- Waypoint không tới được có màu đỏ, panel ghi lý do và `R` bị từ chối: nằm ngoài bản đồ,
  trên vùng chưa quét, cách tường dưới 0.75 m, hoặc mọi lối đi hẹp hơn 1.6 m. Bộ tìm
  đường không tự dời waypoint.
- Tường và vật cản lấy từ bản đồ 2D. Vật mới xuất hiện do local planner tránh; nếu nó
  chặn hẳn lối đi thì xe đứng chờ, chưa tự tìm đường khác.
- Đường chỉ đúng khi xe định vị đúng trên bản đồ. Trước khi bấm `R`, kiểm tra tường
  LiDAR trùng với tường của bản đồ.
- Không có `routePlanner` (`run_map_2D:=false`, mô phỏng): xe đi thẳng tới từng waypoint,
  panel ghi *No route planner*.

Chỉnh `route_min_clearance`, `route_preferred_clearance` trong launch.

## Trạng thái

```text
IDLE --START--> READY --có path cho đúng waypoint--> RUNNING --tới điểm cuối--> STOPPING --đứng yên--> COMPLETED
                  |                                    |
                  | quá 10 s, PAUSE, E-stop            | PAUSE, E-stop, khóa bridge, tay cầm
                  v                                    v
                PAUSED <-------------------------------+
                  |
                  +--RESUME--> READY

READY/RUNNING/PAUSED/STOPPING --CANCEL--> CANCELLED
RUNNING/STOPPING --mất dữ liệu quá 3 s; READY/RUNNING --định vị nhảy--> FAULT
COMPLETED/CANCELLED/FAULT --START với mission_id mới--> READY
```

- Xe chỉ được chạy ở `RUNNING`. Mất odometry, terrain map hoặc planner thì xe dừng
  ngay; dữ liệu trở lại trong 3 s thì chạy tiếp, quá 3 s thì `FAULT`.
- Không có đường an toàn thì xe đứng chờ ở `RUNNING`, không bỏ qua waypoint.
- Nhả E-stop không làm xe chạy lại, phải gửi `RESUME`.
- Mission Manager khởi động lại luôn ở `IDLE`, không chạy tiếp nhiệm vụ cũ.

Đến waypoint khi khoảng cách từ `base_link` (không phải LiDAR) tới điểm đó không quá
1.0 m, cho cả điểm trung gian và điểm cuối; không xét hướng của xe. Chỉnh bằng
`intermediate_waypoint_radius` và `final_waypoint_radius` trong launch.

## Giao diện cho chương trình bên ngoài

### Service `/mission/command` (`waypoint_mission/MissionCommand`)

| Trường | START | PAUSE, RESUME, CANCEL |
|---|---|---|
| `command` | 1 | 2, 3, 4 |
| `mission_id` | Mã mới, 1..64 ký tự `A-Z a-z 0-9 _ . : -` | Mã của nhiệm vụ đang có |
| `sequence` | Số bất kỳ, thường là 1 | Lớn hơn số đã gửi trước đó |
| `header.stamp` | Lúc ra lệnh; 0 = không biết | Như START |
| `header.frame_id` | `map` | Bỏ trống |
| `map_id` | Đúng `mission_map_id` của launch, mặc định `campus_warthog` | Bỏ trống |
| `waypoints` | 1..100 điểm theo thứ tự chạy, tính cả điểm trung gian | Bỏ trống |
| `via` | Bỏ trống, hoặc dài bằng `waypoints`: `true` = điểm trung gian ở góc cua | Bỏ trống |

Tọa độ tính bằng mét trong frame `map`. `z` chỉ dùng để hiển thị, có thể để 0.

Trả về `accepted` và `message` (lý do, tiếng Anh). `accepted=true` nghĩa là đã nhận
lệnh, **không** có nghĩa là xe đang chạy: theo dõi `/mission/status`.

Lệnh lặp và lệnh trễ:

- START cùng `mission_id`, cùng danh sách khi nhiệm vụ chưa kết thúc: `accepted=true`,
  không chạy lại từ đầu. Vì vậy khi mất phản hồi, cứ gửi lại y nguyên.
- START dùng lại `mission_id` với danh sách khác hoặc của nhiệm vụ đã kết thúc: từ chối.
- START khi còn nhiệm vụ khác chưa kết thúc: từ chối, phải CANCEL trước.
- RESUME có `sequence` không lớn hơn số mới nhất: từ chối, để bản sao đến trễ không
  hủy tác dụng của PAUSE mới hơn. Số mới nhất nằm ở `last_sequence` trong status.
- PAUSE và CANCEL đúng `mission_id` luôn được nhận bất kể `sequence`, vì chỉ làm xe dừng.
- START và RESUME có `header.stamp` lệch quá 5 s so với đồng hồ của robot: từ chối.
- START và RESUME khi E-stop hoặc khóa bridge đang bật: từ chối. Service này không
  mở được bất kỳ khóa nào.

Ví dụ bằng terminal (**lệnh START làm xe chạy**):

```bash
rosservice call /mission/command "{command: 1, mission_id: 'mission_001', sequence: 1,
  header: {frame_id: 'map'}, map_id: 'campus_warthog',
  waypoints: [{x: 2.5, y: 1.0}, {x: 5.0, y: 3.2}, {x: 8.0, y: 4.5}]}"
rosservice call /mission/command "{command: 2, mission_id: 'mission_001', sequence: 2}"   # PAUSE
rosservice call /mission/command "{command: 3, mission_id: 'mission_001', sequence: 3}"   # RESUME
rosservice call /mission/command "{command: 4, mission_id: 'mission_001', sequence: 4}"   # CANCEL
```

Service này **không** tự tìm đường: xe đi thẳng tới từng điểm nhận được. Muốn vòng qua
tường thì gọi `/mission/plan_route` trước, rồi chép `waypoints` và `via` của câu trả lời
vào START.

Hoặc từ file JSON: `rosrun waypoint_mission mission_command.py mission.json`, thêm
`--route` để tìm đường như RViz:

```json
{"version": 1, "command": "START", "mission_id": "mission_001", "sequence": 1,
 "map_id": "campus_warthog", "frame_id": "map", "waypoint_count": 3,
 "waypoints": [[2.5, 1.0], [5.0, 3.2], [8.0, 4.5]]}
```

`waypoint_count` phải khớp số điểm nhận được, để phát hiện bản tin bị cắt.

### Service `/mission/plan_route` (`waypoint_mission/PlanRoute`)

Chỉ tính, không làm xe chạy. Gửi `header.frame_id` = `map`, `start` (thường là
`robot_position` trong status) và `goals`. Nhận `success`, `message`, `failed_goal` (số thứ
tự từ 0 của đích không tới được), `waypoints` và `via`.

### Topic

| Topic | Kiểu | Nội dung |
|---|---|---|
| `/mission/status` | `waypoint_mission/MissionStatus` | Trạng thái, tiến độ, vị trí xe, lý do; 10 Hz |
| `/mission/waypoints` | `nav_msgs/Path` | Tuyến của nhiệm vụ, latched |
| `/mission/markers` | `visualization_msgs/MarkerArray` | Hiển thị RViz, latched |
| `/mission/run_permission` | `waypoint_mission/MissionRunPermission` | Quyền chạy, 10 Hz. Chỉ Mission Manager được phát |
| `/velicle_outdoor/motion_gate` | `waypoint_mission/MotionGateState` | Vì sao bridge đang mở hoặc khóa |
| `/velicle_outdoor/motion_hold` | `std_msgs/Bool` | Báo pathFollower giữ vận tốc 0 khi bridge khóa |
| `/local_planner/plan_report` | `local_planner/PlanReport` | `/path` vừa phát thuộc về waypoint nào |

Tiến độ: `current_waypoint` là số điểm đã tới, tổng số là độ dài `waypoints`.

## Tích hợp vali điều khiển

Chưa chọn giao thức truyền thông. Khi có, viết một node `remoteMissionBridge` chạy trên
robot, chỉ làm ba việc; không cần sửa Mission Manager:

1. Nhận bản tin từ vali, kiểm tra nguồn gửi, đổi thành `/mission/command`. Hàm
   `to_request()` trong `scripts/mission_command.py` đã đổi được JSON ở trên,
   `add_route()` thêm các điểm vòng qua tường.
2. Gửi `accepted`, `message` và nội dung `/mission/status` về vali.
3. Theo dõi kết nối và dừng xe khi mất liên lạc.

Đề xuất cho giao thức:

- **Heartbeat**: vali gửi 5 Hz, kèm số đếm tăng dần. Mất quá 1 s thì node gửi `PAUSE`.
  Có kết nối lại cũng không tự chạy, người vận hành phải gửi `RESUME`.
- **Xác thực**: ký từng bản tin (ví dụ HMAC-SHA256 với khóa riêng cho mỗi vali) gồm cả
  thời gian và số đếm; bỏ bản tin sai chữ ký, cũ hoặc lặp. Không mở cổng ROS master ra
  mạng không dây, vì ROS 1 không có xác thực.
- **Gửi lại**: giữ nguyên `mission_id` và `sequence`, dừng gửi lại sau 5 s.
- **`header.stamp`**: đồng bộ đồng hồ và dùng thời điểm bấm nút trên vali. Nếu chỉ ghi
  giờ nhận tại robot thì mất khả năng chặn lệnh START bị kẹt trên đường truyền.
- **Hai nguồn lệnh** (RViz và vali): dùng `last_sequence + 1` từ status.
- **Nút dừng khẩn cấp** trên vali phải đi theo đường riêng, không qua service này.

## Kiểm thử

Các test tự mở ROS master riêng nên không chạm tới robot:

```bash
catkin_make tests
devel/lib/waypoint_mission/mission_core_test
devel/lib/waypoint_mission/route_core_test
for s in flow safety obstacle slope route route_blocked; do
  rostest --text velicle_outdoor mission_system.test scenario:=$s
done
```
