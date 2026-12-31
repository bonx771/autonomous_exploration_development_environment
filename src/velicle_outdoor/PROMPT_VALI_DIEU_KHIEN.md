# Nhiệm vụ: nút chạy robot từ vali và tự mở RViz trên vali

Bạn là Claude chạy trên máy tính của **vali điều khiển**. Hãy làm cho vali hai nút chạy:

| Nút | Robot chạy | Vali tự mở |
|---|---|---|
| **Quét map** | `helios_slam mapping.launch` | `mapping.rviz` |
| **Tự hành** | `map_localization map_localization_observe.launch` | `vehicle_outdoor.rviz` |

Kèm nút **Dừng**, nút **Mở lại RViz** và một dòng trạng thái. Bấm nút trên vali thì launch chạy trên
robot, RViz hiện trên màn hình vali. Launch không chạy trên vali.

## 1. Giới hạn

- Chỉ sửa trên vali. Không sửa file, không cài đặt, không khởi động lại gì trên robot. Được đọc và
  chép file từ robot về.
- Không publish `/cmd_vel`, `/way_point`, `/mission/run_permission`. Vali chỉ gửi
  `/hmi/launch_command`, gọi `/helios_slam/save_map`, còn việc lái xe do panel trong RViz lo.
- Đây là robot thật. Không tự gửi `start` hoặc `stop` tới robot khi thử; chỉ người dùng bấm nút, khi
  có người đứng cạnh xe và với tới nút dừng khẩn cấp.
- Nút **Dừng** không phải nút dừng khẩn cấp. Ghi rõ điều này trên giao diện.
- Không ghi mật khẩu vào code hay file cấu hình. Cần SSH thì hỏi người dùng.

## 2. Robot

| | |
|---|---|
| ROS | Noetic (ROS 1) |
| ROS master | `http://192.168.166.1:11311`, máy này tên `cpr-w200-0072` |
| Máy chạy các launch (Jetson) | `192.168.166.207`, user `cuong` |
| Địa chỉ đã có thiết bị dùng | `192.168.166.1`, `.200`, `.207` |

Trên Jetson còn một ROS master khác ở `localhost:11311`. Không dùng master đó.

## 3. Giao tiếp với `launch_manager.py`

Robot có sẵn node `/hmi_launch_manager` (file
`/home/cuong/warthog/src/outdoor_waypoint_nav/scripts/launch_manager.py`). Dùng đúng node này, không
tự viết cách chạy launch khác.

- Gửi lệnh: `/hmi/launch_command`, kiểu `std_msgs/String`, nội dung JSON.
- Nhận trả lời: `/hmi/launch_status`, kiểu `std_msgs/String`, nội dung JSON.

```json
{"target_machine": "cuong", "action": "start", "launch": "helios_slam_mapping", "request_id": "<uuid mới mỗi lần bấm>"}
```

`action` là `start` hoặc `stop`. Trùng `request_id` thì robot bỏ qua lệnh, nên mỗi lần bấm phải tạo uuid mới.

Tên dùng cho `launch`, để trong file cấu hình của vali chứ không viết cứng trong code:

| Nút | `launch` |
|---|---|
| Quét map | `helios_slam_mapping` |
| Tự hành | `map_localization_observe` |

Trả lời luôn có `event`, `launch`, `request_id`, `machine_name`, `timestamp`. Lọc theo `request_id`; riêng
`exited` mang `request_id` của lệnh `start` ban đầu.

| `event` | Nghĩa | Vali làm |
|---|---|---|
| `started` | launch đã được gọi, có `pid`, `log_path` | mở RViz, hiện "đang khởi động" |
| `already_running` | đang chạy sẵn | mở RViz |
| `rejected` | có `reason`; `launch_not_whitelisted` là robot chưa khai báo tên này | báo lỗi, không mở RViz |
| `start_failed` | không gọi được, có `message` | báo lỗi, không mở RViz |
| `exited` | launch tự thoát, có `return_code` | báo đỏ, kèm `log_path` đã nhận lúc `started` |
| `stopped` | đã dừng | về trạng thái rảnh |
| `not_running` | manager không giữ launch này | xem mục 5, phần Dừng |

Ba điều cần biết:

1. **Hai tên launch ở trên có thể chưa được khai báo trên robot.** Chủ robot sẽ tự thêm (mục 9). Trước lúc
   đó robot trả `launch_not_whitelisted`; hiện đúng lý do này cho người dùng, không tìm cách đi vòng.
2. **Master có thể vẫn ghi tên `/hmi_launch_manager` dù node đã chết.** Đừng tin `rosnode list`. Dùng
   `rosnode ping -c1 /hmi_launch_manager`, và chờ publisher có kết nối (`get_num_connections() > 0`) rồi mới
   gửi. Quá 5 s không kết nối hoặc không có trả lời thì báo "Robot chưa chạy launch_manager".
3. **Manager chỉ biết launch do chính nó mở.** Launch mở tay trong terminal của robot sẽ không hiện ra ở đây.

## 4. Chuẩn bị vali

Kiểm tra trước, thiếu gì mới làm. Báo người dùng trước khi cài gói bằng `sudo`.

1. **Phần mềm:** Ubuntu 20.04 và ROS Noetic desktop. Nếu vali dùng hệ khác thì dừng lại hỏi người dùng.
2. **App có sẵn:** tìm trên vali xem đã có giao diện nào gửi `/hmi/launch_command` chưa
   (`grep -rn "hmi/launch_command"` trong thư mục dự án). Có thì thêm nút vào đó, không làm app thứ hai.
3. **Mạng:** `ping 192.168.166.1` và `ping 192.168.166.207` đều phải được. ROS 1 cần kết nối hai chiều, nên
   từ Jetson cũng phải tới được IP của vali. Mạng không tới được thì hỏi người dùng, không tự đổi IP.
4. **`/etc/hosts` của vali** cần dòng `192.168.166.1 cpr-w200-0072`.
5. **Biến môi trường**, đặt trong script chạy app:
   ```bash
   export ROS_MASTER_URI=http://192.168.166.1:11311
   export ROS_IP=<IP của vali mà Jetson ping tới được>
   ```
6. **Đồng hồ:** vali và Jetson lệch dưới 1 s. Lệnh chạy cũ hơn 5 s bị robot từ chối.
7. **Hai file RViz:** người dùng đã chép sang vali. Tìm chúng rồi đối chiếu `md5sum`:
   - `mapping.rviz`: `62e0837e1d807c1eee8f82b4f42a9ee7`
   - `vehicle_outdoor.rviz`: `c72eabf230666d3cb8e8545a2d1fb53e`

   Khác md5 thì báo người dùng, không tự sửa file.
8. **Plugin cho `vehicle_outdoor.rviz`.** File này dùng `waypoint_rviz_plugin/MissionPanel` và
   `rviz/WaypointTool`. Thiếu plugin thì RViz vẫn mở nhưng mất panel và công cụ chọn điểm. Chép ba package
   từ robot (bản trên robot chưa commit, đừng lấy từ GitHub) rồi build:
   ```bash
   mkdir -p ~/vali_ws/src
   SRC=cuong@192.168.166.207:/home/cuong/autonomous_exploration_development_environment/src
   rsync -a $SRC/waypoint_rviz_plugin $SRC/waypoint_mission $SRC/local_planner ~/vali_ws/src/
   source /opt/ros/noetic/setup.bash
   cd ~/vali_ws && rosdep install --from-paths src --ignore-src -r -y && catkin_make
   ```
   `local_planner` chỉ cần để có định nghĩa message. Không chạy node nào của ba package này trên vali.
   Sau này robot đổi message thì phải chép và build lại.
9. **Hình robot:** `sudo apt install ros-noetic-warthog-description`.

`mapping.rviz` chỉ dùng display chuẩn, không cần plugin.

## 5. Cách các nút hoạt động

**Chạy (Quét map hoặc Tự hành)**

1. Khóa cả hai nút chạy.
2. Kiểm tra launch kia có đang chạy không. Hai launch đều mở driver LiDAR nên **không bao giờ chạy cùng lúc**.
   Xem cả trạng thái của app lẫn ba node: `/helios_slam` (Quét map), `/waypointMissionManager` (Tự hành),
   `/rslidar_sdk_node` (LiDAR, cả hai đều dùng). Thấy tên thì `rosnode ping` để chắc node còn sống. Đang chạy
   thì yêu cầu bấm Dừng trước, không tự dừng thay. Chỉ có `/rslidar_sdk_node` sống nghĩa là LiDAR đang được
   chương trình khác dùng: báo người dùng, không gửi `start`.
3. Gửi `start`, chờ trả lời tối đa 5 s.
4. `started` hoặc `already_running`: mở RViz ngay, trong môi trường đã source workspace của vali:
   ```bash
   source ~/vali_ws/devel/setup.bash && rosrun rviz rviz -d <đường dẫn file .rviz>
   ```
   Chỉ giữ một cửa sổ RViz do app mở. Đổi chế độ thì đóng cửa sổ cũ.
5. Chuyển sang "đang chạy" khi nhận được bản tin đầu tiên (dùng `rospy.AnyMsg`): Quét map là
   `/helios_cloud_registered`, Tự hành là `/mission/status`. Sau 60 s chưa có thì cảnh báo kèm `log_path`,
   không tự dừng launch.

**Dừng khi đang Quét map**

Manager gửi Ctrl+C, nhưng sau 3 s chưa xong thì chuyển sang tắt cưỡng bức, có thể cắt ngang lúc lưu map. Vì vậy
phải lưu trước rồi mới dừng:

1. Gọi service `/helios_slam/save_map` (`std_srvs/Trigger`) ở luồng riêng, chờ tối đa 120 s, hiện "đang lưu map".
2. `success: true`: hiện nguyên `message` (có đường dẫn map), rồi gửi `stop`.
3. Lưu lỗi hoặc quá giờ: hiện `message` và hỏi "Dừng mà có thể mất map?". Chỉ gửi `stop` khi người dùng đồng ý.

Lúc thoát, robot có thể lưu thêm một bản nữa vào thư mục khác. Đó là bình thường.

**Dừng khi đang Tự hành**

1. Hỏi xác nhận, nhắc người dùng cho xe dừng hẳn trước (phím `P` hoặc `S` trong RViz).
2. Gửi `stop`.

**Sau mọi lệnh `stop`**

- Chờ trả lời tối đa 15 s. `launch_manager` chỉ xử lý từng lệnh một, nên lúc đang dừng nó chưa trả lời lệnh khác.
- Ping lại node ở bước 2 phần Chạy. Còn sống thì báo "Robot chưa dừng hết", không cho chạy launch khác.
- `not_running` mà node vẫn sống nghĩa là launch được mở tay trên robot. Báo người dùng tắt ở đó.
- Dừng xong mới đóng RViz.

**Đóng RViz hoặc đóng app**

- Đóng RViz không dừng robot. Trạng thái giữ "đang chạy", bấm **Mở lại RViz** để xem tiếp.
- Đóng app khi robot đang chạy thì cảnh báo rằng robot vẫn chạy.
- Mở lại app thì tự nhận ra launch đang chạy qua bước 2 phần Chạy.

**Mất kết nối**

Báo đỏ ngay khi không gọi được ROS master hoặc mất `/mission/status` quá 2 s lúc Tự hành. **Robot hiện không tự
dừng khi mất liên lạc với vali**: xe đang đi sẽ đi tiếp. Thông báo phải nói rõ điều này và nhắc dùng nút dừng
khẩn cấp trên xe.

## 6. Lái xe trong RViz (Tự hành)

Bấm nút Tự hành chưa làm xe đi. Người dùng chọn điểm bằng công cụ Waypoint trong RViz, rồi:

| Phím | Tác dụng |
|---|---|
| `R` | chạy hoặc chạy tiếp, **xe bắt đầu di chuyển** |
| `P` | tạm dừng |
| `S` | hủy nhiệm vụ |
| `C` | xóa các điểm đang chọn |
| `Backspace` | xóa điểm cuối |

Để các phím này cho RViz, app không tự gửi thay.

## 7. Cách làm app

- Có app sẵn thì theo công nghệ của nó. Chưa có thì viết một app Python nhỏ (`rospy` và PyQt5), kèm file
  `.desktop` để bấm từ màn hình. Nút to, chữ tiếng Việt.
- Không gọi ROS trong luồng giao diện, để mất mạng không làm treo app.
- File cấu hình gồm: IP master, `ROS_IP`, `target_machine`, hai tên launch, đường dẫn hai file `.rviz`, đường dẫn
  workspace của vali.
- Không để mạng chứa ROS master mở ra Wi-Fi công cộng, vì ROS 1 không có đăng nhập.

## 8. Thử và nghiệm thu

**Thử không có robot.** Mở `roscore` riêng ở `127.0.0.1:11411` và viết một `launch_manager` giả trả lời theo bảng ở
mục 3. Kiểm tra:

- [ ] `started` và `already_running` mở đúng file RViz của từng nút.
- [ ] `rejected`, `start_failed`, không trả lời: báo đúng lý do, không mở RViz.
- [ ] `exited` giữa chừng: báo đỏ kèm `log_path`.
- [ ] Đang chạy một launch thì không chạy được launch kia.
- [ ] Dừng Quét map: gọi `save_map` xong mới gửi `stop`; lưu lỗi thì hỏi lại.
- [ ] Đóng RViz rồi mở lại được; app không gửi `stop`.
- [ ] Bấm nhanh nhiều lần chỉ gửi một lệnh; mất master không treo app.

**Kiểm tra với robot, chỉ đọc:**

- [ ] Ping được `/hmi_launch_manager`.
- [ ] `rostopic echo -n1 /tf` trên vali có dữ liệu.
- [ ] `vehicle_outdoor.rviz` mở không báo lỗi plugin, thấy panel nhiệm vụ.

**Chạy thật, người dùng bấm:** Quét map trước, đi hơn 5 m, Dừng, thấy đường dẫn map đã lưu. Sau đó mới tới
Tự hành, chưa nhấn `R` vội mà xem robot hiện đúng vị trí trên map chưa.

Mạng yếu làm RViz giật thì tắt display `/overall_map` trước, đây là đám mây điểm lớn.

Xong thì báo người dùng: đã làm gì, file nằm đâu, mục nào đã thử, mục nào chưa, cách mở app. Mục chưa thử với
robot thật phải nói rõ là chưa thử.

## 9. Phần của robot (chủ robot tự làm, bạn không làm)

Ghi ở đây để hai bên dùng cùng một tên. Cần thêm vào `LAUNCH_MAP` trong `launch_manager.py`:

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

`rviz:=false` và `run_rviz:=false` để RViz không mở trên robot. `launch_manager.py` phải được chạy với
`ROS_MASTER_URI=http://192.168.166.1:11311` và `ROS_IP=192.168.166.207`. Nếu chủ robot đặt tên khác thì đổi trong file cấu hình
của vali.

## 10. Hỏi người dùng trước khi bắt đầu

Chỉ hỏi những gì không tự tìm được trên vali:

1. IP của vali trong mạng của robot.
2. Hai file `.rviz` đang nằm ở đâu, nếu tìm không thấy.
3. Cách đăng nhập SSH vào Jetson để chép ba package.
