# File robot gửi cho vali

Trả lời `YEU_CAU_ROBOT.md`. Thư mục này thay cho bước 8 và 9, mục 4 của `PROMPT_VALI_DIEU_KHIEN.md`: vali không cần
build ba package và không cần cài `ros-noetic-warthog-description`.

## 1. Có gì trong này

| Đường dẫn trong `GUI_VALI/` | Để làm gì |
| --- | --- |
| `vali_ws/devel/lib/libwaypoint_rviz_plugin.so` | Panel nhiệm vụ và công cụ chọn điểm, build 30/12/2026 |
| `vali_ws/src/waypoint_rviz_plugin/package.xml`, `plugin_description.xml` | Để RViz tìm thấy plugin |
| `vali_ws/src/warthog_description/` | File 3D của xe. Thiếu nó thì mô hình xe không hiện dù có `/robot_description` |
| `SHA256SUMS` | Kiểm tra file sau khi chép |

Plugin không có `icons/`. Hai file `.rviz` vali đã có nên không gửi lại.

## 2. Cách đặt

Chạy trong thư mục `GUI_VALI` trên vali:

```bash
sha256sum -c --quiet SHA256SUMS && echo "File đủ"
mkdir -p ~/vali_ws
cp -r vali_ws/. ~/vali_ws/
```

`~/vali_ws` đã có sẵn thì xem bên trong trước, lệnh trên ghi đè file trùng tên.

Khi mở RViz, môi trường phải có **cả hai** dòng này:

```bash
export ROS_PACKAGE_PATH=$HOME/vali_ws/src:$ROS_PACKAGE_PATH
export CMAKE_PREFIX_PATH=$HOME/vali_ws/devel:$CMAKE_PREFIX_PATH
```

Chỉ thêm `LD_LIBRARY_PATH` là không đủ, RViz sẽ báo không tìm thấy thư viện. Thư mục này không có `setup.bash`, nên
`source ~/vali_ws/devel/setup.bash` không dùng được. HMI đã tự tìm `~/vali_ws` thì chỉ cần kiểm tra nó đặt đủ hai biến trên.

## 3. Trả lời mục 5: xác nhận plugin

- Robot là `aarch64`, Ubuntu 20.04.6, RViz 1.14.26, giống vali.
- `ldd` không có dòng `not found` và không trỏ tới thư mục riêng nào của robot.
- `.so` mới hơn toàn bộ source của plugin và message. md5 của `MissionStatus`, `MissionCommand`, `PlanRoute` trong `.so`
  khớp với bản hiện tại trên robot.
- Đã thử trên robot: trong môi trường chỉ có ROS gốc và `vali_ws` này, nạp được cả `MissionPanel` và `WaypointTool`.
  Chưa thử trên vali và chưa mở cửa sổ RViz.

## 4. Trả lời mục 7

- `/path` và `/free_paths` **có** được publish khi chưa chọn điểm, miễn là LiDAR và định vị đang chạy. `/free_paths` có
  thể rỗng, và không được gửi khi robot mất dữ liệu địa hình hoặc vị trí. Giữ "bắt buộc" là đúng.
- Tên node đúng là `/helios_slam` và `/waypointMissionManager`.
- `save_map` trả `success` và `message` có đường dẫn map.
- Robot chưa có watchdog khi mất liên lạc với vali.

## 5. Chỗ cần sửa trong danh sách của HMI

| Mục | Thực tế trên robot |
| --- | --- |
| `/navigation_boundary`, `/added_obstacles` | Launch này không có node nào publish. Nên bỏ khỏi danh sách kiểm tra |
| TF `camera_init` → `body` | SLAM hiện tại không phát `body`, chỉ có `aft_mapped`. Khung nhìn của `mapping.rviz` sẽ không bám theo xe |
| `/overall_map` | Không latch nhưng được gửi lại mỗi 2 giây, nên mở RViz sau vẫn nhận được |
| `/map_2D` | Đã latch, dùng `map_server` |

`/overall_map` với map hiện tại khoảng 2,3 MB mỗi lần gửi, tức gần 10 Mbit/s. Mạng yếu thì tắt display này trước.
