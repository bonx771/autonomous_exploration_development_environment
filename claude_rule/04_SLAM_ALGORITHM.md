# 04. Thuật toán định vị, lập bản đồ và địa hình

## 0. Phạm vi

| Khâu | Có trong repo? | Ở đâu |
|---|---|---|
| EKF odometry | Không, package ngoài | mục 1 |
| Khử méo + đăng ký scan | **Có** | mục 2 |
| Bám cao độ địa hình | **Có, đang lỗi** (KI-01) | mục 3 |
| Phân tích địa hình | **Có** | mục 4 |
| Planner, bám đường | **Có** | mục 5 |
| Feature extraction, scan matching, LiDAR odometry/mapping | Không; A-LOAM ở `warthog_full` | mục 6 |
| Định vị trên bản đồ | **Không**; mã ở `slam_3d`, chưa tích hợp | mục 8 |
| Tìm đường trên bản đồ 2D | **Có** | mục 9 |
| Tích phân IMU, loop closure, pose graph | **Không tồn tại ở đâu trong hệ này** | mục 7 |

## 1. EKF odometry (ngoài repo, VERIFIED cấu hình)

Nguồn: `/home/cuong/warthog/src/outdoor_waypoint_nav/params/ekf_se_odom.yaml`, `frequency: 50`, `two_d_mode: true`.

Trạng thái của `robot_localization` có 15 phần tử:

$$\mathbf{x} = [x,y,z,\phi,\theta,\psi,v_x,v_y,v_z,\omega_x,\omega_y,\omega_z,a_x,a_y,a_z]^T$$

Phép đo được dùng: $v_x, v_y$ từ bánh xe (20 Hz đo được trên xe) và $\psi$ tuyệt đối từ IMU (25 Hz). Ở chế độ 2D:

$$x_{k+1} = x_k + (v_x\cos\psi - v_y\sin\psi)\Delta t,\quad y_{k+1} = y_k + (v_x\sin\psi + v_y\cos\psi)\Delta t,\quad z=\phi=\theta=0$$

Hệ quả:
- Không phép đo nào quan sát $x, y$. Trượt bánh đi thẳng vào sai số vị trí.
- Trên dốc $\theta$, quãng đường ngang bị ước lượng dư theo $1/\cos\theta$ (1,8% ở 11°).

## 2. Khử méo và đăng ký scan (VERIFIED)

[outdoorSensorInterface.cpp](../src/velicle_outdoor/src/outdoorSensorInterface.cpp), class `OutdoorSensorInterface`.

Với điểm $\mathbf{p}_i$ đo tại $t_i$ (gom bin 2 ms):

$$\mathbf{p}_i^{map} = T^{map}_{odom}\; T^{odom}_{base}(t_i)\; T^{base}_{lidar}\; \mathbf{p}_i$$

| Thành phần của $T^{odom}_{base}(t)$ | Nguồn | Nội suy |
|---|---|---|
| x, y, yaw | EKF | tuyến tính / slerp |
| roll, pitch | IMU | slerp |
| z | EKF (= 0) hoặc cao độ địa hình | – |

| Bước | Hàm (dòng) |
|---|---|
| Nhận scan, ghép odom/IMU gần nhất | `cloudCallback` (683) |
| Bỏ tia bị thân xe che theo bảng góc | `blockedByRobot` (417) |
| Đọc thời gian từng điểm | `pointStamp` (430) |
| Khử méo và biến đổi | `registerCloud` (449) |
| Nội suy pose tại $t$ | `interpolatedSensorPose` (274), `interpolationBounds` (226) |
| Pose thời gian thực | `odomCallback` (646), `sensorPose` (823) |

Đây là biến đổi **một chiều**: không có hàm chi phí, không tối ưu, không phản hồi. Phải gọi là *pose-based registration*, không gọi là scan matching.

Hạn chế: khi $t_i$ mới hơn mẫu IMU cuối, hàm giữ nguyên mẫu cuối mà không cảnh báo (KI-03).

## 3. Bám cao độ địa hình

`terrainCallback` (742): lấy trung vị cao độ các điểm đất trong bán kính `terrain_radius`, cộng 0,30 m, rồi lọc bậc nhất có giới hạn bước:

$$z \leftarrow z + 0.2\cdot\mathrm{clip}(z_{đích} - z,\ \pm 0.2)$$

Lỗi hệ tọa độ: $z_{đích}$ tính trong `map` nhưng dùng như z trong `odom`. Phân tích đầy đủ ở KI-01, [11_KNOWN_ISSUES.md](11_KNOWN_ISSUES.md).

## 4. Phân tích địa hình (VERIFIED)

[terrainAnalysis.cpp](../src/terrain_analysis/src/terrainAnalysis.cpp)

1. Tích lũy điểm vào ô 1 m (21×21), lọc voxel 0,05 m, quên sau `decayTime` (0,15 s ở outdoor).
2. Lưới phẳng 51×51 ô × 0,2 m. Cao độ đất mỗi ô = min (hoặc phân vị) của lân cận 3×3.
3. Gradient đất = **trung vị** độ dốc giữa các cặp ô cách nhau 0,6–1,0 m, cắt ở 15°: `medianSlope` (127), `estimateGroundGradient` (159). Phần này do dự án thêm vào.
4. Độ cao vật cản, ghi vào `intensity`:

$$h = \max\big(0,\ |z - z_{đất} - \nabla z\cdot\Delta\mathbf{p}| - 0.01\,(d-2)\big)$$

   (số hạng dung sai chỉ áp dụng khi $d > 2$ m)
5. Loại vật động theo góc nhìn (`clearDyObs`).

[terrainAnalysisExt.cpp](../src/terrain_analysis_ext/src/terrainAnalysisExt.cpp) làm tương tự ở lưới 101×101 ô × 0,4 m, không bù dốc, tùy chọn kiểm tra liên thông để bỏ trần.

## 5. Planner và bám đường (VERIFIED)

| Bước | Vị trí |
|---|---|
| 343 quỹ đạo × 36 hướng, loại nhanh bằng bảng `correspondences` | [localPlanner.cpp](../src/local_planner/src/localPlanner.cpp) `main` (654) |
| Kiểm tra footprint quét dọc quỹ đạo | `FootprintPlanner::plan` (49), [footprint_planner.h](../src/local_planner/include/local_planner/footprint_planner.h) |
| Kiểm tra lại đường sẽ phát + dự đoán 2 s chuyển động | `FootprintPlanner::confirm` (158) |
| Trường khoảng cách Euclid tới vật cản | `ObstacleField` (112), [footprint_collision.h](../src/local_planner/include/local_planner/footprint_collision.h) |
| Nhớ vật cản bị thân xe che | `ObstacleMemory` (72), [obstacle_memory.h](../src/local_planner/include/local_planner/obstacle_memory.h) |

Điểm số của một quỹ đạo: $s = \big(1 - \sqrt[4]{0.02\,\Delta_{hướng}}\big)\,w_{rot}^4 \cdot s_{cao độ} \cdot s_{khoảng hở}$, cộng theo nhóm rồi chọn nhóm cao nhất.

Bám đường ([pathFollower.cpp](../src/local_planner/src/pathFollower.cpp)): nhìn trước 0,8 m, $\omega = -2.5\,\Delta\psi$; chỉ tiến khi $|\Delta\psi| < 0.25$ rad; dừng khi nghiêng > 30°.

## 6. A-LOAM (ngoài repo, VERIFIED đã đọc mã trên máy này)

Mã: `/home/cuong/warthog_full/src/warthog_slam/A-LOAM`, là bản HKUST **đã sửa**.

| Bước | File gốc | Nội dung |
|---|---|---|
| Trích đặc trưng | `scanRegistration.cpp` | Độ cong cục bộ; mỗi phân đoạn 2 điểm cạnh sắc, tối đa 20 điểm cạnh yếu |
| Odometry | `laserOdometry.cpp` | Ghép scan–scan, Ceres, Huber 0,1, `DENSE_QR`, tối đa 4 vòng lặp |
| Mapping | `laserMapping.cpp` | Ghép scan–map, cùng bộ giải; hướng cạnh/mặt qua trị riêng hiệp phương sai |

Khác bản gốc:
- Đọc chỉ số tia từ trường `ring` của đám mây khi có. Nhờ vậy dùng được với Helios; công thức góc cách đều `(angle + 92/3) * 3/4` của bản gốc chỉ còn là phương án dự phòng và **sai** với Helios.
- Lọc theo góc ngang (`horizontal_angle_*`); launch của repo này giữ −160° … +160° để bỏ phần thân xe.
- Đám mây gốc đi thẳng vào A-LOAM; `moving_dynamic_filter_node` của `rslidar_sdk` dùng pose A-LOAM để tách vật động và tạo bản đồ tĩnh `/laser_cloud_map_filtered`.

Hàm chi phí (`lidarFactor.hpp`: `LidarEdgeFactor`, `LidarPlaneFactor`):

$$d_e = \frac{\|(\tilde p - a)\times(\tilde p - b)\|}{\|a-b\|},\qquad
d_p = (\tilde p - j)\cdot\frac{(j-l)\times(j-m)}{\|(j-l)\times(j-m)\|},\qquad
\min_{q,t}\sum\rho(d_e^2)+\sum\rho(d_p^2)$$

Giới hạn còn nguyên:
- `DISTORTION 0`: odometry không khử méo.
- Không IMU, không loop closure.

## 7. Thành phần chưa tồn tại (PLANNED)

| Thành phần | Dạng toán học dự kiến | Điều kiện trước |
|---|---|---|
| LiDAR odometry có encoder | $\min\|r_{ICP}\|^2 + \|r_{wheel}\|^2_{\Sigma(trượt)}$ | Bag dữ liệu chuẩn |
| Tích phân trước IMU | $\Delta R,\Delta v,\Delta p$ và bias $b_g, b_a$ | Sửa KI-02 |
| Pose graph + loop closure | $\min\sum\|\log(Z_{ij}^{-1}T_i^{-1}T_j)\|^2_\Sigma$ | LiDAR odometry ổn định |
| Factor GNSS | $\|T_i\,l - p_{GNSS}\|^2_\Sigma$ robust | Đo tay đòn ăng-ten |

## 8. Định vị trên bản đồ (chưa có ở đây)

Thiết kế và mã nằm ở `/home/cuong/slam_3d/src/lidar_localization`; mô tả đầy đủ trong `/home/cuong/slam_3d/claude_rule/04_SLAM_ALGORITHM.md`, mục 8. Tóm tắt: ICP điểm–mặt phẳng giữa `/registered_scan` và `pointcloud.ply`, ẩn $(x,y,z,\psi)$ của `map → odom`, roll/pitch lấy từ IMU, có trạng thái TRACKING/DEGRADED/LOST.

Kết quả ở đó chỉ là mô phỏng trên máy khác. Khi chưa tích hợp, **không** được nói hệ này có định vị trên bản đồ.

## 9. Tìm đường trên bản đồ 2D (VERIFIED bằng unit test)

[route_core.h](../src/waypoint_mission/include/waypoint_mission/route_core.h), không phụ thuộc ROS; node [routePlanner.cpp](../src/waypoint_mission/src/routePlanner.cpp).

| Bước | Hàm |
|---|---|
| Khoảng cách Euclid chính xác từ mỗi ô tới tường và tới vùng chưa quét | `RouteMap::distances` |
| Từ chối đích: ngoài bản đồ, trên vùng chưa quét, cách tường < 0,75 m | `RoutePlanner::goalProblem` |
| A* 8 hướng trên ô 0,2 m, từng chặng một | `RoutePlanner::search` |
| Rút đường gấp khúc thành ít đoạn thẳng nhất có thể nhìn thấy nhau | `RoutePlanner::appendLeg` |

Chi phí mỗi bước, với $d$ là khoảng hở của ô và $d_{pref} = 3$ m:

$$c = \Delta s\,\Big(1 + 6\,\max\big(0,\,1 - d/d_{pref}\big)^2\Big)$$

- Heuristic là khoảng cách thẳng tới đích; chi phí mỗi mét ≥ 1 nên A* cho đường tối ưu theo $c$.
- Ô cách tường hoặc vùng chưa quét dưới `min_clearance` (1,0 m) bị cấm, trừ trong 3 m quanh xe và quanh waypoint.
- Mỗi điểm trung gian bị tính thêm 2 m, nên planner ưu tiên ít góc cua.
- Điểm trung gian (`via`) coi như đã qua khi xe cách nó ≤ 1 m, hoặc đã vượt đường phân giác của góc cua trong phạm vi 3 m: `MissionCore::passedVia`.
