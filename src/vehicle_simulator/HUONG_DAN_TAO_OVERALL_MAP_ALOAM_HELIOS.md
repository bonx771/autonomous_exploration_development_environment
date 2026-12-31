# Tạo `/overall_map` từ A-LOAM và LiDAR Helios

Tài liệu này hướng dẫn tạo file `pointcloud.ply` từ duy nhất topic
`/helios_cloud_registered`, sau đó dùng package `visualization_tools` để
publish file đó thành `/overall_map`.

Quy trình áp dụng cho hệ thống hiện tại:

- ROS Noetic;
- LiDAR RoboSense Helios 32;
- raw point cloud: `/rslidar_points`;
- A-LOAM package: `aloam_velodyne`;
- launch quét map hiện dùng:
  `velicle_outdoor/launch/aloam_lidar_only_mapping.launch`;
- dữ liệu dùng để dựng PLY: `/helios_cloud_registered`;
- frame toàn cục của registered cloud: `camera_init`.

Launch đã được copy vào package `velicle_outdoor`, vì vậy các lệnh bên dưới
không còn gọi file trong `aloam_gps_localization` trực tiếp. Bản đồ hoàn
chỉnh được lưu tại `velicle_outdoor/maps/pointcloud.ply`, đúng với giá trị
mặc định của `system_campus_outdoor.launch`.

Không dùng GPS, RTK, wheel odometry hoặc IMU trong quy trình này.

> **Quét map mới: nên dùng `helios_slam` thay cho A-LOAM.** A-LOAM trong tài liệu
> này bị lệch độ cao khi lên/xuống dốc và quay nhiều lần. `helios_slam` tự lưu
> `pointcloud.ply` và map 2D khi nhấn `Ctrl+C`, nên không cần các mục 3–5 và 7–9 (vẫn
> lái xe như mục 6). Cách chạy:
> [helios_slam/README.md](../helios_slam/README.md).

> File `pointcloud.ply` chỉ tạo `/overall_map` để hiển thị trong RViz và
> tính metric. Gazebo không dùng file PLY này để ray-cast LiDAR. Muốn tạo môi
> trường mô phỏng hoàn chỉnh còn phải dựng collision mesh `.dae` hoặc
> `.obj` và tạo file `.world`.

## 1. Luồng xử lý

```text
Helios
  -> /rslidar_points
  -> A-LOAM
  -> /helios_cloud_registered (frame camera_init)
  -> rosbag
  -> nhiều file PCD
  -> chuyển sang PLY tương thích CloudCompare
  -> merge + lọc + subsample
  -> pointcloud.ply
  -> visualizationTools
  -> /overall_map (frame map)
```

`/helios_cloud_registered` là từng full-resolution scan đã được A-LOAM biến
đổi vào frame toàn cục `camera_init`. Vì mỗi message chỉ là một scan đã đăng
ký, phải lưu nhiều message trong lúc xe di chuyển rồi merge chúng để tạo map
toàn cục.

## 2. Source workspace trong mỗi terminal

`roslaunch velicle_outdoor ...` không cần source gì: `~/.bashrc` đã tự nạp
(`~/loc_ws/tu_nap.sh`). Chỉ source khi chạy trong script `.sh`:

```bash
source /opt/ros/noetic/setup.bash
source /home/cuong/warthog/devel/setup.bash
source /home/cuong/warthog_full/devel/setup.bash
source /home/cuong/autonomous_exploration_development_environment/devel/setup.bash --extend
```

Workspace `autonomous_exploration_development_environment` phải được source
cuối cùng để ROS tìm thấy package và launch trong `velicle_outdoor`.

## 3. Terminal A — chạy Helios và A-LOAM LiDAR-only

File launch hiện nằm ngay trong thư mục `launch` của `velicle_outdoor`:

```bash
roslaunch velicle_outdoor aloam_lidar_only_mapping.launch
```

Launch này mặc định chạy:

1. `rslidar_sdk/start.launch` để nhận dữ liệu Helios;
2. A-LOAM cấu hình 32 scan lines;
3. laser odometry;
4. laser mapping;
5. dynamic-point filter dùng pose A-LOAM;
6. RViz cấu hình A-LOAM.

Các giá trị mặc định quan trọng:

- `run_lidar:=true`;
- `run_aloam:=true`;
- `rviz:=true`;
- `raw_cloud_topic:=/rslidar_points`;
- `mapping_skip_frame:=1`;
- vùng quét ngang dùng cho mapping: `-160° .. +160°`.

Nếu driver Helios đã chạy từ một bringup khác, không khởi động driver lần hai:

```bash
roslaunch velicle_outdoor aloam_lidar_only_mapping.launch \
  run_lidar:=false
```

Giữ Terminal A chạy trong toàn bộ quá trình quét và ghi map.

## 4. Terminal B — kiểm tra topic trước khi quét

Kiểm tra raw cloud:

```bash
rostopic hz /rslidar_points
rostopic echo -n 1 /rslidar_points/header
```

Kiểm tra registered cloud sẽ dùng để tạo map:

```bash
rostopic hz /helios_cloud_registered
rostopic echo -n 1 /helios_cloud_registered/header
```

Kết quả mong đợi:

- `/rslidar_points` có dữ liệu liên tục;
- frame raw cloud là `rslidar`;
- `/helios_cloud_registered` có dữ liệu;
- frame của `/helios_cloud_registered` là `camera_init`;
- khi xe di chuyển, các scan registered nằm ổn định trong cùng hệ tọa độ;
- tường và mặt đất không bị nhân đôi hoặc nhảy mạnh.

Có thể kiểm tra node:

```bash
rosnode list | grep -E 'rslidar_sdk_node|ascanRegistration|alaserOdometry|alaserMapping'
```

Không bắt đầu record nếu `/helios_cloud_registered` chưa ổn định.

## 5. Terminal C — bắt đầu record trước khi xe di chuyển

Tạo rosbag chỉ chứa registered cloud:

```bash
rosbag record --lz4 \
  -O /tmp/helios_cloud_registered_map.bag \
  /helios_cloud_registered
```

Phải bắt đầu lệnh này trước khi xe chạy để thu được toàn bộ hành trình.

`--lz4` giúp giảm dung lượng rosbag nhưng không thay đổi point cloud.

### Tùy chọn khi rosbag quá lớn

Nếu dung lượng hoặc tốc độ ghi đĩa không đủ, có thể giảm registered cloud
xuống 2 Hz. Nguồn dữ liệu vẫn chỉ là `/helios_cloud_registered`.

Terminal C1:

```bash
rosrun topic_tools throttle messages \
  /helios_cloud_registered \
  2.0 \
  /helios_cloud_registered_for_map
```

Terminal C2:

```bash
rosbag record --lz4 \
  -O /tmp/helios_cloud_registered_map.bag \
  /helios_cloud_registered_for_map
```

Nếu dùng tùy chọn throttle, các bước `bag_to_pcd` phía dưới phải dùng topic
`/helios_cloud_registered_for_map` thay cho
`/helios_cloud_registered`.

## 6. Terminal D — chạy điều khiển Warthog

Launch quét map không thay thế controller hoặc bringup của Warthog. Nếu robot
đã có hệ điều khiển/remote đang chạy thì sử dụng hệ thống đó.

Nếu cần chạy joystick bằng workspace hiện tại:

```bash
roslaunch warthog_control teleop.launch \
  enable_joy:=true \
  joy_dev:=/dev/input/js0
```

Trước khi chạy:

1. để xe đứng yên vài giây cho A-LOAM ổn định;
2. kiểm tra chiều tiến, lùi, quay và nút dừng;
3. xác nhận Terminal C đang record rosbag;
4. theo dõi registered cloud trong RViz.

Khi quét:

- chạy chậm và đều;
- tránh quay tại chỗ quá nhanh;
- giữ vùng nhìn giữa các lượt quét chồng lấn nhau;
- đi qua toàn bộ khu vực cần lập bản đồ;
- hạn chế người hoặc xe khác di chuyển trước LiDAR;
- nếu thấy map tách lớp hoặc nhảy mạnh, dừng xe và kiểm tra A-LOAM.

A-LOAM hiện tại không có loop-closure optimization. Quay lại gần điểm xuất
phát chỉ giúp kiểm tra drift bằng mắt, không tự động sửa drift tích lũy.

## 7. Kết thúc phiên quét đúng thứ tự

Sau khi quét đủ khu vực:

1. dừng Warthog;
2. chờ vài giây để các scan cuối được publish;
3. nhấn `Ctrl+C` ở terminal `rosbag record`;
4. chờ rosbag đóng file hoàn toàn;
5. kiểm tra file bag;
6. chỉ sau đó mới dừng A-LOAM ở Terminal A.

Kiểm tra:

```bash
ls -lh /tmp/helios_cloud_registered_map.bag
rosbag info /tmp/helios_cloud_registered_map.bag
```

Trong `rosbag info`, xác nhận topic registered cloud có message và type là:

```text
sensor_msgs/PointCloud2
```

## 8. Chuyển rosbag thành nhiều file PCD

Nếu record trực tiếp `/helios_cloud_registered`:

```bash
mkdir -p /tmp/helios_registered_pcd

rosrun pcl_ros bag_to_pcd \
  /tmp/helios_cloud_registered_map.bag \
  /helios_cloud_registered \
  /tmp/helios_registered_pcd
```

Nếu đã record topic throttle:

```bash
mkdir -p /tmp/helios_registered_pcd

rosrun pcl_ros bag_to_pcd \
  /tmp/helios_cloud_registered_map.bag \
  /helios_cloud_registered_for_map \
  /tmp/helios_registered_pcd
```

Kiểm tra:

```bash
find /tmp/helios_registered_pcd -maxdepth 1 -type f -name '*.pcd' | wc -l
du -sh /tmp/helios_registered_pcd
```

Mỗi PCD là một registered scan trong frame toàn cục A-LOAM. Không cần áp dụng
lại pose cho các PCD trước khi merge.

## 9. Chuyển PCD, merge và xuất `pointcloud.ply`

### 9.1. Cài công cụ nếu máy chưa có

```bash
sudo apt install pcl-tools
sudo apt install cloudcompare
```

CloudCompare 2.10.3 trên máy hiện tại không đọc trực tiếp các file PCD này.
Không mở `/tmp/helios_registered_pcd/*.pcd` bằng CloudCompare.

`pcl_pcd2ply` cũng không phù hợp trong trường hợp này vì file tạo ra vẫn có
camera metadata và các trường padding `_`; trình đọc PLY cũ của CloudCompare
có thể báo `nothing to load`.

### 9.2. Chuyển toàn bộ PCD sang PLY sạch

Dùng `pcl_converter` để chỉ giữ tọa độ `x, y, z`:

```bash
mkdir -p /tmp/helios_registered_ply_cc

for f in /tmp/helios_registered_pcd/*.pcd; do
  pcl_converter -f binary -c "$f" \
    "/tmp/helios_registered_ply_cc/$(basename "${f%.pcd}").ply"
done
```

Thư mục kết quả là:

```text
/tmp/helios_registered_ply_cc
```

Nên thử mở một file PLY trước. File đúng sẽ được CloudCompare mở trực tiếp,
không hiện cửa sổ yêu cầu tự gán `Point X`, `Point Y`, `Point Z` và không báo
`nothing to load`.

### 9.3. Mở và merge trong CloudCompare

1. chọn `File -> Open`;
2. nhấn `Ctrl+L` trong cửa sổ chọn file;
3. nhập `/tmp/helios_registered_ply_cc`;
4. thử mở một file `.ply` để xác nhận dữ liệu hiển thị được;
5. mở các file PLY còn lại;
6. trong DB Tree, chọn các mục point cloud có biểu tượng đám mây và tên dạng
   `... - Cloud`, không chỉ chọn các thư mục PLY màu vàng;
7. chọn `Edit -> Merge` để ghép thành một cloud;
8. loại isolated points/outlier;
9. dùng Spatial subsampling khoảng `0.05–0.10 m`;
10. crop vùng không cần thiết;
11. kiểm tra mặt đất, trục Z và đơn vị mét.

Nếu số PLY quá nhiều làm CloudCompare hết RAM:

1. quay lại Bước 5 và record qua throttle 2 Hz; hoặc
2. chỉ import đều mỗi 2–5 file một lần; hoặc
3. merge theo từng nhóm nhỏ, subsample từng nhóm rồi merge các kết quả.

### 9.4. Hiển thị map theo dải màu độ cao Z

Sau khi merge, thực hiện:

1. chọn cloud đã merge trong DB Tree;
2. chọn `Edit -> Scalar fields -> Export coordinate(s) to SF(s)`;
3. chỉ chọn tọa độ `Z`, rồi bấm `OK`;
4. trong bảng `Properties`, chọn scalar field `Coord. Z`;
5. bật nút `SF` có biểu tượng dải màu trên thanh công cụ;
6. chọn color scale xanh-tím -> xanh lá -> vàng -> đỏ;
7. điều chỉnh `Displayed range` trong `Properties` nếu muốn tăng tương phản.

Khi đó điểm thấp sẽ có màu xanh/tím và điểm cao sẽ có màu vàng/đỏ. Cách này
tương đương với `Color Transformer: AxisColor` và `Axis: Z` trong RViz.
Dải màu chỉ phục vụ quan sát, không làm thay đổi tọa độ hình học của map.

### 9.5. Lưu map cuối cùng

1. chọn cloud đã merge;
2. chọn `File -> Save` hoặc `Save As`;
3. chọn định dạng `PLY`;
4. ưu tiên lưu Binary;
5. đặt tên file là `pointcloud.ply`.

Không cần giữ RGB hoặc intensity. `visualizationTools` chỉ cần tọa độ
`x, y, z`; RViz sẽ tự tô màu theo trục Z bằng `AxisColor`.

## 10. Lưu PLY đúng vị trí

Thư mục map của robot thật nằm trong package `velicle_outdoor`. Nếu thư mục
chưa tồn tại thì tạo bằng:

```bash
mkdir -p /home/cuong/autonomous_exploration_development_environment/src/velicle_outdoor/maps
```

Trong CloudCompare, lưu file thành:

```text
/home/cuong/autonomous_exploration_development_environment/src/velicle_outdoor/maps/pointcloud.ply
```

Kiểm tra:

```bash
ls -lh "$(rospack find velicle_outdoor)/maps/pointcloud.ply"
file "$(rospack find velicle_outdoor)/maps/pointcloud.ply"
```

Không dùng `cat` để đọc toàn bộ file PLY binary.

## 11. Kiểm tra `/overall_map` mà không sửa code hoặc launch

### Terminal E — chỉ chạy `visualizationTools`

```bash
source /opt/ros/noetic/setup.bash
source /home/cuong/autonomous_exploration_development_environment/devel/setup.bash --extend

rosrun visualization_tools visualizationTools \
  __name:=visualizationToolsOverallMap \
  _metricFile:="$(rospack find velicle_outdoor)/log/metrics" \
  _trajFile:="$(rospack find velicle_outdoor)/log/trajectory" \
  _mapFile:="$(rospack find velicle_outdoor)/maps/pointcloud.ply" \
  _overallMapVoxelSize:=0.3 \
  _exploredAreaVoxelSize:=0.3 \
  _exploredVolumeVoxelSize:=0.5 \
  _transInterval:=0.2 \
  _yawInterval:=10.0 \
  _overallMapDisplayInterval:=2 \
  _exploredAreaDisplayInterval:=1
```

Node sẽ đọc:

```text
velicle_outdoor/maps/pointcloud.ply
```

và publish:

```text
/overall_map
```

### Terminal F — mở RViz

```bash
source /opt/ros/noetic/setup.bash
source /home/cuong/autonomous_exploration_development_environment/devel/setup.bash --extend

rviz -d "$(rospack find vehicle_simulator)/rviz/vehicle_simulator.rviz"
```

Trong RViz:

- `Fixed Frame`: `map`;
- bật display `OverallMap`;
- topic: `/overall_map`;
- `Color Transformer`: `AxisColor`;
- `Axis`: `Z`.

Kiểm tra topic:

```bash
rostopic hz /overall_map
rostopic echo -n 1 /overall_map/header
```

`/overall_map` thường được publish khoảng `0.5 Hz` vì
`overallMapDisplayInterval=2`.

File PLY chứa tọa độ trong frame `camera_init`, nhưng `visualizationTools`
gán output thành frame `map` mà không thực hiện phép biến đổi. Trong quy
trình này, quy ước tọa độ `camera_init` của phiên quét chính là tọa độ
`map` của file PLY.

## 12. Dùng map với `system_campus_outdoor.launch`

Khi chạy hệ ngoài thực đầy đủ, launch tự đọc đúng file vừa tạo:

```bash
roslaunch velicle_outdoor system_campus_outdoor.launch
```

Không chạy launch đầy đủ này chỉ để xem PLY: mặc định nó còn khởi động LiDAR,
IMU/EKF, planner và cho phép xuất lệnh điều khiển. Khi chỉ kiểm tra map, dùng
lệnh `rosrun visualization_tools visualizationTools` ở Bước 11.

`pointcloud.ply` và `/overall_map` hiện chỉ phục vụ hiển thị và metric. Chúng
không được `localPlanner` dùng để tránh vật cản và cũng không tự tạo phép biến
đổi localization `map -> odom`. Muốn robot tự định vị lại trên map A-LOAM cần
thêm một thuật toán 3D map-localization riêng.

Không đưa map mới vào `vehicle_simulator/system_campus.launch`. Nếu sau này
muốn biến map này thành môi trường Gazebo hoàn chỉnh thì vẫn cần:

1. dựng surface mesh từ point cloud;
2. giảm số polygon cho collision mesh;
3. export `.dae` hoặc `.obj`, đơn vị mét và Z hướng lên;
4. tạo `model.config` và `model.sdf`;
5. tạo `world/helios_aloam.world`;
6. đảm bảo PLY và mesh có cùng origin, scale và orientation.

## 13. Lỗi thường gặp

### Không có `/helios_cloud_registered`

Kiểm tra:

```bash
rostopic hz /rslidar_points
rosnode list | grep -E 'ascanRegistration|alaserOdometry|alaserMapping'
rostopic list | grep helios_cloud_registered
```

Đảm bảo đang source và chạy executable từ
`/home/cuong/warthog_full/devel`, sau đó source
`/home/cuong/autonomous_exploration_development_environment/devel`. Lệnh chạy
đúng là `roslaunch velicle_outdoor aloam_lidar_only_mapping.launch`.

### Registered cloud bị tách lớp hoặc tường nhân đôi

Nguyên nhân thường gặp:

- xe chạy hoặc quay quá nhanh;
- timestamp LiDAR không ổn định;
- cảnh có nhiều vật chuyển động;
- A-LOAM mất tracking hoặc bị drift;
- ngoại chuẩn/hướng lắp LiDAR không đúng.

Nên xử lý lỗi A-LOAM trước khi merge PCD. Subsampling không sửa được sai lệch
pose.

Nếu map lệch sau khi lên/xuống dốc hoặc quay nhiều lần, quét bằng
[helios_slam](../helios_slam/README.md).

### PLY có map nhưng không thấy trong RViz

Kiểm tra:

```bash
rosparam get /visualizationTools/mapFile
rostopic echo -n 1 /overall_map/header
```

Sau đó kiểm tra RViz:

- Fixed Frame là `map`;
- display `OverallMap` đang bật;
- Alpha lớn hơn 0;
- Size Pixels đủ lớn;
- camera RViz đang nhìn đúng vùng tọa độ của cloud.

### CloudCompare không mở được PCD hoặc báo `nothing to load`

Không mở trực tiếp file trong `/tmp/helios_registered_pcd` và không dùng file
PLY cũ đã tạo bằng `pcl_pcd2ply`. Chuyển lại từ PCD gốc bằng:

```bash
mkdir -p /tmp/helios_registered_ply_cc

for f in /tmp/helios_registered_pcd/*.pcd; do
  pcl_converter -f binary -c "$f" \
    "/tmp/helios_registered_ply_cc/$(basename "${f%.pcd}").ply"
done
```

Sau đó mở các file trong `/tmp/helios_registered_ply_cc`. File đúng phải mở
trực tiếp mà không cần gán thủ công các cột X, Y, Z.

## 14. Thứ tự chạy rút gọn

1. Source workspace trong tất cả terminal.
2. Terminal A chạy:

   ```bash
   roslaunch velicle_outdoor aloam_lidar_only_mapping.launch
   ```

3. Terminal B kiểm tra `/rslidar_points` và
   `/helios_cloud_registered`.
4. Terminal C record `/helios_cloud_registered`.
5. Terminal D chạy teleop/bringup Warthog.
6. Lái xe chậm quét toàn bộ khu vực.
7. Dừng xe, chờ vài giây rồi dừng rosbag trước.
8. Kiểm tra rosbag rồi mới dừng A-LOAM.
9. Dùng `bag_to_pcd` tách registered scan thành các PCD.
10. Dùng `pcl_converter` chuyển PCD sang PLY sạch trong
    `/tmp/helios_registered_ply_cc`.
11. Mở PLY, merge, lọc và subsample bằng CloudCompare.
12. Nếu cần kiểm tra trực quan, tạo scalar field từ tọa độ Z và bật dải màu
    `SF`.
13. Export:

    ```text
    velicle_outdoor/maps/pointcloud.ply
    ```

14. Chạy riêng publisher kiểm tra map:

    ```bash
    rosrun visualization_tools visualizationTools \
      __name:=visualizationToolsOverallMap \
      _metricFile:="$(rospack find velicle_outdoor)/log/metrics" \
      _trajFile:="$(rospack find velicle_outdoor)/log/trajectory" \
      _mapFile:="$(rospack find velicle_outdoor)/maps/pointcloud.ply" \
      _overallMapVoxelSize:=0.3 \
      _exploredAreaVoxelSize:=0.3 \
      _exploredVolumeVoxelSize:=0.5 \
      _transInterval:=0.2 \
      _yawInterval:=10.0 \
      _overallMapDisplayInterval:=2 \
      _exploredAreaDisplayInterval:=1
    ```

15. Mở RViz và kiểm tra `/overall_map`.
