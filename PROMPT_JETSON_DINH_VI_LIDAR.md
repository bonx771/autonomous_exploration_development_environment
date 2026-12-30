# NHIỆM VỤ: định vị xe Warthog tại vị trí bất kỳ trên bản đồ SLAM 3D, chính xác nhất có thể

Bạn đang chạy trên máy Jetson gắn trên UGV Clearpath Warthog thật. Trả lời tôi bằng tiếng Việt.

## 1. Mục tiêu

Hiện `map → odom` là hằng số trong launch: xe phải xuất phát đúng vị trí gốc, và sai số odometry tích lũy theo quãng đường. Tôi đã có bản đồ SLAM 3D `pointcloud.ply`. Cần làm một bộ định vị:

1. **Tìm vị trí từ đầu, không cần gợi ý.** Xe bật máy ở chỗ bất kỳ, quay hướng bất kỳ, tự tìm ra pose trên bản đồ. Mất định vị thì tự tìm lại.
2. **Bám vị trí chính xác nhất có thể** khi xe chạy, bằng LiDAR 3D kết hợp IMU và encoder, thêm camera nếu số đo cho thấy có ích.
3. **Biết khi nào mình sai.** Chỗ mơ hồ hoặc ngoài bản đồ thì báo "chưa xác định được", không đoán.

"Vị trí bất kỳ" là mọi chỗ xe đứng được trong vùng bản đồ có đủ cấu trúc; Bước 3 phải chỉ ra vùng đó. Đây là định vị trên bản đồ có sẵn, không phải SLAM trực tuyến: không vẽ lại, không sửa bản đồ.

**Tiêu chí hoàn thành**, đo trên dữ liệu không dùng để chỉnh tham số. Đây là mốc ban đầu; nếu số đo cho thấy không khả thi thì nói rõ vì sao, không tự nới.

| Hạng mục | Mốc |
|---|---|
| Tìm vị trí đầu, trong vùng đủ cấu trúc | Thành công ≥ 95% trên ít nhất 100 lần thử, nhiều vị trí và hướng, không đưa gợi ý |
| Nhận nhầm vị trí (sai > 0,5 m hoặc > 5° mà vẫn báo dùng được) | 0 lần, kể cả các lần thử ngoài bản đồ |
| Thời gian tìm vị trí đầu khi xe đứng yên | ≤ 30 s |
| Sai số ngang khi bám, so với mốc đo | Trung vị ≤ 5 cm, p95 ≤ 10 cm |
| Sai số hướng | p95 ≤ 0,5° |
| Lặp lại: về cùng một mốc từ nhiều hướng | Lệch ≤ 3 cm |
| Thời gian thực trên Jetson, cả hệ đang chạy | p95 xử lý một scan < chu kỳ khớp, không bỏ scan kéo dài |

Độ chính xác có trần: tường trong bản đồ dày RMS khoảng 2,6 cm (trung vị) và 5,2 cm (p90). Lấy trung bình nhiều điểm giảm được phần nhiễu, nhưng không bù được chỗ bản đồ bị méo.

Chạy tự hành **không** thuộc nhiệm vụ này; tôi sẽ tự quyết định sau khi đọc báo cáo.

## 2. Những gì đã có

**Đọc trước:** `claude_rule/` trong workspace này, nhất là `03` (kiến trúc, TF), `07` (cảm biến), `10` (kiểm chứng), `11` (lỗi đã biết, mã KI-xx). Số liệu dưới đây lấy từ khảo sát ngày 30/12/2026; chỉ kiểm lại những gì có thể đã đổi.

| Thứ | Ở đâu, tình trạng |
|---|---|
| Workspace đang chạy (`WS`) | `/home/cuong/autonomous_exploration_development_environment`, chồng lên `/home/cuong/warthog/devel` và `/opt/ros/noetic` |
| Bản đồ | `WS/src/velicle_outdoor/maps/pointcloud.ply`: 58,1 triệu điểm, 930 MB, chỉ có x, y, z và một trường vô hướng trùng z. **Không có intensity, màu, pháp tuyến.** Phạm vi x −117…187, y −152…157 m, nhưng 98% điểm theo từng trục nằm trong x −5…67, y −25…38 |
| Bản đồ 2D | `WS/src/velicle_outdoor/maps/map_2D/`, cùng frame `map`, phủ x −22…56, y −37…48 m. Xe từng chạy tới x = 122 m, ngoài vùng này |
| LiDAR | Helios 32, `/rslidar_points`, 20 Hz, có `timestamp` từng điểm, gắn tại (0; 0; 0,93) so với `base_link`; góc lắp giả định 0, chưa đo |
| IMU chính | `/imu/data_new`, 25 Hz, driver `/home/cuong/warthog/src/imu_pkg`; có gyro và gia tốc thô. Vị trí (0,5; 0; 0,2), góc chưa đo |
| IMU gắn sẵn của xe | `/imu/data`, 41,7 Hz, hệ này chưa dùng |
| Encoder | `/warthog_velocity_controller/odom`, 20 Hz, trễ 1–4 ms |
| EKF | `/outdoor_waypoint_nav/odometry/filtered`, 2D, lấy vận tốc bánh xe và yaw tuyệt đối của IMU |
| Camera | RealSense D455, **chưa cắm**, chưa hiệu chuẩn, chưa tích hợp |
| Định vị đã viết | `/home/cuong/slam_3d/src/lidar_localization` (C++). ICP điểm–mặt phẳng 4 bậc tự do, chỉ khởi tạo được trong 3 m và 20° quanh vị trí đoán trước. Mới thử trong mô phỏng. Dùng làm **mốc so sánh** và nguồn mã tái sử dụng |
| Rosbag thật | Chưa có |
| Jetson | AGX Orin, 12 nhân, 61 GB RAM, Ubuntu 20.04, GCC 9.4, CMake 3.16, Eigen 3.3.7, PCL 1.10, Ceres 1.14, CUDA 11.4. Chưa có GTSAM, small_gicp, evo |

## 3. Quy tắc bắt buộc

- **Không làm xe chuyển động.** Không phát `/cmd_vel`, `/way_point`, `/joy`; không gọi `/mission/command`, `/route/start`; không mở khóa `set_enabled` hay E-stop. Người lái là tôi.
- Mọi launch bạn tự chạy trên hệ thật phải có `command_output_enabled:=false`. Hỏi tôi trước **mỗi lần** khởi động launch có kết nối phần cứng.
- **`~/.bashrc` trỏ `ROS_MASTER_URI` vào xe thật** (`192.168.166.1:11311`). Phát lại bag, mô phỏng và test phải dùng master riêng; đặt biến và kiểm tra trong **từng** terminal. Phát bag vào master của xe là đưa `/clock` và cảm biến giả vào xe thật.
- Không sửa, build đè hay xóa gì trong workspace đang chạy được, trong `/home/cuong/warthog` và `/home/cuong/slam_3d`. Cần sửa package nào (kể cả `imu_pkg`) thì chép sang overlay `~/loc_ws` rồi sửa bản chép.
- Không sửa safety bridge, footprint, Mission Manager, giới hạn tốc độ. Không tắt cơ chế an toàn để vượt lỗi. Không thêm vùng đệm cứng quanh thân xe.
- Không chạy `sudo`, `apt`, đổi chế độ nguồn, commit hay push khi chưa hỏi. Không gửi lệnh cấu hình tới IMU khi chưa hỏi.
- Thư viện ngoài: đưa tôi danh sách kèm phiên bản và giấy phép ở Bước 1. Tôi đồng ý thì tải và build trong `~/loc_ws/deps`, ghi lại commit.
- Không dừng tiến trình bạn không khởi động. Không ghi đè rosbag, log, bản đồ.
- Không chạy hai nguồn phát `map → odom` cùng lúc.
- Không bịa số đo. Chưa chạy thì ghi "chưa chạy". Số lấy từ bài báo phải ghi là của bài báo.
- Lệnh lâu thì chạy nền. Đang có hệ của xe chạy thì không build hay test nặng.

## 4. Lựa chọn thuật toán

Hai bài toán khác nhau nên dùng hai tầng. Dưới đây là lựa chọn ban đầu dựa trên tài liệu; **quyết định cuối dựa trên số đo trên cùng bộ bag của xe này**.

### 4.1 Tầng 1: tìm vị trí trên toàn bản đồ

**Chọn: tìm kiếm nhánh–cận 3D trên voxel nhiều mức (kiểu 3D-BBS), rồi tinh chỉnh bằng GICP 6 bậc tự do và kiểm tra tính duy nhất.** Lý do: phương pháp này quét hết không gian tìm kiếm trong độ phân giải đã đặt, không phụ thuộc đặc trưng cục bộ, và chỉ cần hướng trọng lực từ IMU.

1. Xe đứng yên, gom vài scan để giảm nhiễu, xoay thẳng đứng theo roll/pitch của IMU, bỏ điểm mặt đất. Gom khi đứng yên không làm dày theo chiều dọc vì các vòng quét trùng nhau.
2. Thu hẹp tìm kiếm: x, y trên các ô có mặt đất trong bản đồ, **không** giới hạn trong `map_2D`; z = cao độ đất của ô + 0,30 + 0,93 m, dung sai nhỏ; yaw đủ 360°.
3. Giữ nhiều ứng viên cách nhau rõ rệt, tinh chỉnh từng cái bằng GICP hoặc điểm–mặt phẳng.
4. Chỉ nhận khi đạt cả: tỉ lệ khớp của điểm cao hơn đất 0,5 m; hơn hẳn ứng viên khác chỗ đứng hạng nhì; tia LiDAR không đi xuyên tường của bản đồ; và khớp lại được với các scan sau.
5. Còn mơ hồ thì **không nhận**. Xin tôi lái tay vài mét, ghép scan bằng odometry thành bản đồ con rồi tìm lại.

**Hướng tuyệt đối từ IMU.** Driver có bước gyrocompass (`start_calib.py`, đếm 480 s lúc đứng yên), và `map → odom` có yaw gần như không đổi qua các ngày, nên yaw của IMU có thể là hướng tuyệt đối. Đây mới là suy luận. Kiểm chứng qua ít nhất 3 lần bật nguồn. Đúng thì dùng để loại ứng viên sai hướng và gỡ mơ hồ ở chỗ đối xứng; tầng 1 vẫn phải chạy được khi không có nó.

**Đối chứng:** KISS-Matcher (khớp đặc trưng, không cần vị trí đoán). Hai phương pháp độc lập cùng ra một pose là bằng chứng mạnh hơn.

### 4.2 Tầng 2: bám vị trí

**Chọn: ước lượng 6 bậc tự do ghép chặt trong cửa sổ trượt**, gồm các ràng buộc: scan với bản đồ, scan với scan gần đây, IMU preintegration (ước lượng cả bias), vận tốc bánh xe. Lý do: trong bài arXiv 2402.05540, cách này có ATE 0,054 / 0,041 / 0,282 m trên ba chuỗi, so với 0,068 / 0,150 / 27,3 m của FAST_LIO_LOCALIZATION; ràng buộc scan–scan giữ được vị trí khi xe ra ngoài vùng bản đồ. Đó là dữ liệu trong nhà với cảm biến khác, nên chỉ dùng để chọn hướng.

| Phương án | Vai trò |
|---|---|
| A. `lidar_localization` hiện có (4 bậc, ghép lỏng với EKF) | Mốc so sánh; phải chạy trước |
| **B. Cửa sổ trượt ghép chặt 6 bậc** (GTSAM + small_gicp hoặc gtsam_points, bản CPU) | Ứng viên chính |
| C. Bộ lọc lặp IESKF: IMU dự đoán, scan–bản đồ cập nhật, thêm vận tốc bánh | Làm khi B không build được hoặc không kịp thời gian thực |

Yêu cầu chung cho B và C:
- Đọc **cảm biến thô** (`/rslidar_points`, IMU, encoder), không đọc `/registered_scan` hay EKF làm phép đo, để không tính yaw của IMU hai lần và không nhận lỗi khử méo KI-03.
- Khử méo bằng quỹ đạo do chính bộ ước lượng tính.
- Encoder có trọng số bền vững: odometry từng nhảy 4,44 m, 2,22 m và 4,04 m (KI-04), chưa rõ nguyên nhân.
- Hướng thiếu thông tin thì để scan–scan, IMU và encoder giữ, và báo ra trạng thái.
- Thử voxel bản đồ 0,10 và 0,20 m; mịn hơn có thể chính xác hơn nhưng nặng hơn.

**Cách chọn:** lấy phương án có sai số vị trí p95 nhỏ nhất trên bag kiểm chứng, trong số các phương án đạt thời gian thực và không nhận nhầm vị trí. Chênh lệch nhỏ hơn sai số của mốc đo thì chọn phương án đơn giản hơn.

### 4.3 Camera

Bản đồ không có màu hay intensity nên **không so ảnh trực tiếp với PLY theo độ sáng được**. Camera có hai vai trò thực tế:
- **Gợi ý vị trí cho tầng 1:** kho ảnh kèm pose do LiDAR tính, tìm ảnh giống nhất. LiDAR vẫn là bên xác nhận cuối.
- **Odometry ảnh cho tầng 2** ở chỗ LiDAR thiếu cấu trúc.

Chỉ làm sau khi LiDAR + IMU + encoder đã có số đo, và chỉ giữ lại nếu giảm sai số hoặc tăng tỉ lệ tìm vị trí trên bag kiểm chứng. Camera lệch giờ hoặc hiệu chuẩn kém có thể làm kết quả xấu đi.

## 5. Các bước

Làm lần lượt. Ở chỗ ghi **[DỪNG]**, báo kết quả rồi chờ tôi.

### Bước 1. Khảo sát bổ sung, chỉ đọc

- Kiểm tra số liệu mục 2 còn đúng, có node ROS nào đang chạy, dung lượng trống.
- Đọc `lidar_localization`: phần nào dùng lại được (lưới cao độ đất, kiểm tra suy biến, máy trạng thái, giới hạn tốc độ dịch `map → odom`).
- Đọc yêu cầu của từng thư viện định dùng. Đã biết: 3D-BBS cần Eigen ≥ 3.4 (có kèm submodule) và bản GPU cần CUDA ≥ 12, nên ở đây chỉ dùng bản CPU; script cài của KISS-Matcher gọi `apt-get` và `sudo`, phải build tay; giao diện PCL của small_gicp cần PCL ≥ 1.11, nên dùng API gốc. **Chưa rõ** gtsam_points có build được trên Ubuntu 20.04 không.

**[DỪNG]** Báo danh sách thư viện, rủi ro build, và chỗ bạn thấy lựa chọn ở mục 4 nên đổi.

### Bước 2. Overlay, công cụ đo và mốc so sánh

```bash
ls ~/loc_ws 2>/dev/null     # phải chưa tồn tại; có rồi thì dừng lại hỏi
mkdir -p ~/loc_ws/src ~/loc_ws/deps
cp -r /home/cuong/slam_3d/src/lidar_localization ~/loc_ws/src/
source /home/cuong/autonomous_exploration_development_environment/devel/setup.bash
cd ~/loc_ws && catkin_make -j4 -DCMAKE_BUILD_TYPE=Release && source devel/setup.bash
catkin_make run_tests_lidar_localization_gtest && catkin_test_results
```

- Viết thuật toán tách khỏi ROS, kèm **công cụ chạy offline đọc thẳng rosbag**, để mọi phương án chạy trên cùng dữ liệu và lặp lại được. Xuất quỹ đạo dạng TUM; dùng `evo` trong một venv ở `~/loc_ws`.
- Không trộn hai bản Eigen trong một thư viện: build GTSAM bằng Eigen hệ thống, tắt `march=native`; để 3D-BBS (Eigen 3.4) sau một giao diện không lộ kiểu Eigen.
- Không chép `route_planner` của `slam_3d` sang: workspace này đã có node `routePlanner` tìm đường trên `map_2D`, hai node trùng tên (KI-15).

### Bước 3. Bản đồ: chuẩn bị và vùng định vị được

- Tạo bản đồ khớp (voxel, pháp tuyến hoặc hiệp phương sai) và lưới voxel nhiều mức, lưu cache trong `~/loc_ws/maps`. **Không sửa file gốc, không xoay hay dịch tọa độ**: mọi waypoint và `map_2D` dùng chung frame này.
- Kiểm tra tường có bị nhân đôi và bản đồ có bị nghiêng không. Gần gốc, mặt đất nghiêng khoảng 0,8°; chưa biết là dốc thật hay bản đồ nghiêng. Không chắc thì hỏi tôi chỗ nào phẳng.
- Giả lập scan Helios 32 từ bản đồ tại nhiều ô mặt đất và nhiều hướng, chạy tầng 1, rồi lập **bản đồ vùng định vị được**: chỗ tìm đúng, chỗ mơ hồ, chỗ thiếu cấu trúc. Ghi rõ đây là mô phỏng, vì scan giả lấy từ chính bản đồ nên kết quả sẽ đẹp hơn thật.

### Bước 4. Chất lượng IMU, thời gian và ngoại tham số

Đây là điều kiện để ghép chặt có ích; sai 1° đã lệch khoảng 17 cm ở 10 m. Mọi thao tác cần phần cứng phải hỏi tôi.

- **Timestamp IMU (KI-02):** driver đóng dấu lúc giải mã, có thể trễ tới khoảng 50 ms. Sửa trong bản chép `imu_pkg`: đọc ngay khi có byte, dùng bộ đếm thời gian của thiết bị nếu có.
- **Tần số IMU:** script hiện cho phép tới 50 Hz; cao hơn phải có tài liệu hãng. Hỏi tôi trước khi đổi cấu hình thiết bị. So sánh với `/imu/data`.
- **Hệ trục:** driver chỉ đổi dấu yaw và gyro z. Xác nhận gyro và gia tốc theo REP 103 (cách làm ở `claude_rule/07`, mục 6) **trước khi** dùng dữ liệu thô.
- **Ngoại tham số và lệch thời gian LiDAR–IMU**, góc lắp LiDAR so với `base_link`: đưa tôi quy trình lái tay cần thực hiện. Xe chạy trên mặt phẳng nên một số chiều sẽ không quan sát được; nói rõ chiều nào.

### Bước 5. Rosbag và mốc đo

Đưa tôi hướng dẫn, rồi chờ tôi lái và ghi:

- **Mốc đo:** ít nhất 8 điểm sơn trên đất, rải khắp vùng hoạt động, có tọa độ trong frame `map` suy từ khoảng cách laser tới ít nhất 3 góc tường hoặc cột nhận ra được trên bản đồ. Ước lượng sai số của chính các mốc.
- **Bag 1** để chỉnh tham số; **bag 2** chỉ để kiểm chứng, khác tuyến hoặc ngược chiều. Mỗi bag 200–500 m, dừng khoảng 10 s ở từng mốc, bắt đầu ở chỗ và hướng khác nhau, có quay tại chỗ.
- **Bag 3:** chạy ra ngoài vùng bản đồ rồi quay lại.

```bash
rosbag record --lz4 -O ~/loc_bag1.bag /rslidar_points /imu/data_new /imu/data \
  /warthog_velocity_controller/odom /outdoor_waypoint_nav/odometry/filtered /tf /tf_static
```

Ghi thử 10 s để ước lượng dung lượng và kiểm tra đủ topic. Tên file phải chưa tồn tại. Có camera thì thêm ảnh, `camera_info` và IMU của camera.

**[DỪNG]** Chờ tôi ghi xong.

### Bước 6. Đo tầng 1 trên dữ liệu thật

- Cắt ít nhất 100 đoạn từ các bag, phân bố đều theo vị trí, xoay thêm yaw ngẫu nhiên, **không đưa vị trí đoán**. Thêm các đoạn ngoài bản đồ.
- Báo tỉ lệ thành công, số lần nhận nhầm, số lần từ chối, thời gian (trung vị, p95). So 3D-BBS, KISS-Matcher, có và không có hướng IMU.
- 0 lần nhầm trong N lần thử chỉ cho thấy tỉ lệ nhầm dưới khoảng 3/N (tin cậy 95%). Các đoạn gần nhau không độc lập; ghi cả số vị trí thật sự khác nhau.

### Bước 7. Đo tầng 2 và chọn thuật toán

- Chạy A, B (C nếu cần) trên cùng bag. Chỉnh trên bag 1, mỗi lần một tham số, ghi trước/sau. Chạy bag 2 và 3 **không chỉnh gì thêm**.
- Bảng số: sai số so với mốc (trung vị, p95, lớn nhất), sai số hướng, độ lặp lại, khép vòng, % quãng đường theo trạng thái, thời gian mỗi scan, CPU, RAM.
- Bảng tách từng cảm biến: chỉ LiDAR; + encoder; + IMU; + cả hai. Bảng này trả lời IMU đáng giá bao nhiêu.
- `rms` khớp nhỏ **không** phải bằng chứng vị trí đúng; chỉ mốc đo mới là bằng chứng.

**[DỪNG]** Báo bảng số, thuật toán đề xuất, và kết luận đạt hay không so với mục 1. Đề xuất có làm camera không, dựa trên chỗ còn sai.

### Bước 8. Camera, chỉ khi tôi đồng ý

Tôi cắm và gắn camera. Bạn kiểm tra phiên bản driver khớp thư viện (máy có cả librealsense 2.56.5 và 2.50.0), hiệu chuẩn camera–LiDAR (`direct_visual_lidar_calibration`), đo lệch thời gian, ghi bag mới, rồi đo có và không có camera trên cùng bag.

### Bước 9. Chạy trong ROS và quan sát trên xe

Đóng gói thành node theo Phụ lục A. Trước hết phát lại bag 2 trên master riêng:

```bash
export ROS_MASTER_URI=http://localhost:11319 ROS_IP=127.0.0.1   # trong TỪNG terminal
echo $ROS_MASTER_URI                                            # không được là 192.168.166.1
roscore -p 11319
```

Lọc `map → odom` cũ khỏi bag trước khi phát (chỉ giữ message `/tf` có frame cha `odom`), dùng `use_sim_time:=true`, `run_lidar:=false`, `run_local_odom_imu:=false`, `run_imu_driver:=false`, `command_output_enabled:=false`, và tự phát TF `base_link → rslidar`. Kết quả phải khớp với bản offline.

Chỉ khi bag 2 đạt và tôi đồng ý mới chạy trên xe, với `command_output_enabled:=false`. Xác nhận `/velicle_outdoor/motion_gate` cho thấy đầu ra đang khóa và chỉ có một node phát `map → odom`. Sau đó:
- Bật máy ở ít nhất 5 chỗ và hướng khác nhau, xem có tự tìm được vị trí không.
- Tôi lái tay và dừng ở các mốc; bạn ghi vị trí và so.
- Che LiDAR rồi mở ra, xem có báo mất và tự tìm lại không.
- Đo `tegrastats` và `rostopic hz /state_estimation` (mong đợi khoảng 50 Hz).

### Bước 10. Báo cáo

Viết `~/loc_ws/BAO_CAO_DINH_VI.md`: kết luận trước, rồi bảng số các bước 6, 7, 9, thuật toán đã chọn và lý do, tham số đã đổi, vùng định vị được, vấn đề còn mở, và đã đủ điều kiện để tôi thử tự hành chưa. Dùng nhãn VERIFIED / INFERRED / NEED VERIFICATION. Ghi cách quay lại: không source `~/loc_ws`, chạy `system_campus_outdoor.launch` như cũ. Đề xuất phần cần cập nhật trong `claude_rule/`, chờ tôi đồng ý mới sửa.

## 6. Điều cần biết để khỏi mất thời gian

- **`map → odom` chỉ được có x, y, z, yaw.** `outdoorSensorInterface` tự gắn roll/pitch của IMU vào pose, nên phát thêm roll/pitch trong `map → odom` là tính hai lần. Bộ ước lượng vẫn chạy 6 bậc và phát pose đầy đủ ở topic riêng.
- **Bù z theo địa hình đang lỗi (KI-01):** luôn đặt `adjust_z_from_terrain:=false`; mặc định trong launch vẫn là `true`.
- **Mặt đất không chứng minh được vị trí:** đất phẳng khớp ở mọi nơi. Tỉ lệ khớp chỉ tính điểm cao hơn đất 0,5 m.
- **Tính suy biến** trên ma trận chưa nhân trọng số bền vững; nếu không, hướng còn lệch nhiều sẽ bị kết luận nhầm là suy biến.
- **EKF nhảy thì `map → odom` phải bù theo.** Trong lúc chưa bù xong, báo không dùng được.
- **Node treo thì xe dừng là chủ ý:** TF ghi trước 0,2 s, hết hạn thì `/state_estimation` ngừng. Đừng tăng `tf_lead` để chữa máy chậm.
- **IMU cần đứng yên khi khởi động** để căn hướng bắc. Đừng thử định vị trước khi nó xong.
- FAST-LIO dùng giấy phép GPL-2.0. Tham khảo thuật toán thì được; chép mã thì hỏi tôi trước.

## Phụ lục A. Giao tiếp của node mới

- **Vào:** `/rslidar_points`, IMU, `/warthog_velocity_controller/odom`; TF `odom → base_link` để tính `map → odom`; `/initialpose` là gợi ý tùy chọn, không có vẫn phải chạy.
- **Ra:** TF `map → odom` 50 Hz, ghi trước 0,2 s, trên luồng riêng; pose 6 bậc kèm hiệp phương sai; trạng thái theo `LocalizationStatus.msg` đã có; service gọi tìm lại vị trí.
- `map → odom` = pose ước lượng tại đúng timestamp của scan × nghịch đảo `odom → base_link` cùng thời điểm.
- **Trạng thái:** INITIALIZING, TRACKING, DEGRADED, LOST. Chỉ TRACKING và DEGRADED là dùng được. LOST thì tự chạy lại tầng 1; vị trí mới phải qua đủ các kiểm tra ở mục 4.1.
- Khi đang bám, `map → odom` dịch dần, tối đa 0,3 m/s và 5°/s. Nhảy sang vị trí mới chỉ khi đang báo không dùng được.
- **Launch** trong overlay, bao `system_campus_outdoor.launch` với `publish_map_to_odom_static:=false`, `adjust_z_from_terrain:=false`, và `command_output_enabled` mặc định `false`.
- **Trước khi tự hành** (ngoài nhiệm vụ này) cần một node gửi PAUSE khi mất định vị hoặc im lặng quá 1 s và **không bao giờ tự RESUME**. Có sẵn `LocalizationGuard` trong `/home/cuong/slam_3d/src/route_planner/src/route_planner/supervisor.py`.
- **Test:** tìm vị trí ở nhiều chỗ và hướng; từ chối chỗ đối xứng và chỗ ngoài bản đồ; vật lạ che 1/4 scan; hành lang; bãi trống; encoder nhảy 4 m; IMU mất hoặc trễ; LOST rồi tìm lại.

## Phụ lục B. Nguồn đã tra

| Nguồn | Dùng để |
|---|---|
| [3D-BBS](https://github.com/KOKIAOKI/3d_bbs), [arXiv 2310.10023](https://arxiv.org/abs/2310.10023), MIT | Tầng 1. README ghi 189–878 ms trên PC có RTX 2060; chưa có số cho CPU của Jetson. Ví dụ đi kèm là ROS 2 |
| [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher), [arXiv 2409.15615](https://arxiv.org/abs/2409.15615), MIT | Đối chứng tầng 1 |
| [small_gicp](https://github.com/koide3/small_gicp), MIT | GICP, VGICP, điểm–mặt phẳng |
| [gtsam_points](https://github.com/koide3/gtsam_points) | Ràng buộc khớp scan cho GTSAM |
| [arXiv 2402.05540](https://arxiv.org/abs/2402.05540) | Cơ sở chọn phương án B |
| [FAST_LIO](https://github.com/hku-mars/FAST_LIO), GPL-2.0 | Tham khảo phương án C. README yêu cầu LiDAR và IMU phải đồng bộ thời gian |
| [hdl_localization](https://github.com/koide3/hdl_localization), BSD-2 | Mốc so sánh thứ hai nếu còn thời gian; chạy ROS 1 |
| [LI-Init](https://github.com/hku-mars/LiDAR_IMU_Init) | Ngoại tham số và lệch thời gian LiDAR–IMU |
| [direct_visual_lidar_calibration](https://github.com/koide3/direct_visual_lidar_calibration) | Ngoại tham số camera–LiDAR |
