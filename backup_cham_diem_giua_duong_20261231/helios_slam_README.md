# helios_slam — quét map bằng LiDAR Helios 32

Thay cho `aloam_lidar_only_mapping.launch` khi quét map. Chỉ dùng LiDAR: không GPS,
RTK, IMU hay wheel odometry. So với A-LOAM, gói này:

- xử lý kịp LiDAR quay 20 Hz, không bỏ gần hết các lần quét;
- bù chuyển động của xe trong lúc LiDAR đang quay, nên quay trái/phải không làm méo map;
- nhận ra chỗ đã đi qua và khép vòng, nên lượt đi và lượt về trùng nhau;
- sửa sai số góc của từng tia LiDAR, nên đường dài không bị cong dần lên thành dốc.

## Quét map

1. Tắt launch A-LOAM nếu đang chạy. Hai launch dùng chung driver LiDAR và tên topic.
2. Đặt xe đứng yên trên chỗ **phẳng**. Gốc và trục Z của map lấy theo tư thế LiDAR lúc
   bắt đầu; nếu bắt đầu trên dốc thì cả map sẽ nghiêng theo dốc đó.
3. Chạy:

   ```bash
   roslaunch helios_slam mapping.launch     # terminal nào cũng được, không cần source
   ```

4. Lái xe quét. Thỉnh thoảng chạy lại đoạn đã đi (nhất là sau khi lên/xuống dốc) để map
   được khép vòng. Vòng đã khép hiện thành vạch nối trong RViz.
5. Nhấn `Ctrl+C` **một lần** rồi chờ dòng `helios_slam: saved 3D map ... and 2D map ...`.
   Cuối dòng phải có `latest now points to it`: từ lúc đó `map_localization_observe.launch`
   (chạy tự hành) dùng map vừa quét.

Map nằm trong `velicle_outdoor/maps/helios_<ngày>_<giờ>/`:

| File | Nội dung |
|---|---|
| `pointcloud.ply` | map 3D hoàn chỉnh, ô 10 cm, đã bỏ phần lớn vật chuyển động |
| `map_2D.pgm`, `map_2D.yaml` | map 2D cho `map_server`, ô 20 cm: trắng = đi được, đen = vật cản, xám = chưa quét |
| `map_2D_road.pgm` | mặt đường giữa hai mép, cùng cỡ với `map_2D.pgm`: trắng = mặt đường, đen = phần còn lại |
| `trajectory.csv` | đường xe đã chạy |
| `loops.csv` | các cặp vị trí đã khép vòng |

Mỗi lần lưu tạo một thư mục mới, không ghi đè map cũ. Không cần ghi
`/helios_cloud_registered`, chuyển PCD hay merge bằng CloudCompare nữa.

## Map 2D

Map 2D được tạo từ chính map 3D vừa lưu, nên hai map trùng gốc và trùng trục. Mặt đất được
lần theo từ đường xe đã chạy, vì vậy đoạn dốc vẫn là vùng đi được; chỉ vật cao từ 0,25 m đến
1,8 m so với mặt đất **tại chỗ đó** mới thành vật cản. Cành cây cao hơn 1,8 m được bỏ qua.

### Mặt đường

Map 2D không có mép bó vỉa vì chúng thấp hơn 0,25 m. `map_2D_road.pgm` ghi riêng phần này: mặt
đường được lan ra từ đường xe đã chạy và dừng ở chỗ mặt đất nhảy bậc trên 8 cm; dốc đều không
bị coi là bậc. `routePlanner` dùng file này để chấm waypoint giữa hai mép đường. Sửa bằng GIMP
được (tô đen chỗ không muốn xe đi, tô trắng chỗ là đường), không đổi kích thước ảnh.

Tạo cho map đã lưu từ trước, không đụng tới các file khác của map:

```bash
rosrun helios_slam helios_slam_road $(rospack find velicle_outdoor)/maps/helios_<ngày>_<giờ>
```

`map_localization_observe.launch` tự lấy cả hai map của lần quét mới nhất qua `maps/latest`.
Liên kết này chỉ đổi khi lưu được cả 3D lẫn 2D; `helios_slam_bag` không đổi nó. Đổi bằng tay:
`ln -sfn helios_<ngày>_<giờ> $(rospack find velicle_outdoor)/maps/latest`.

Dùng cả hai map với `system_campus_outdoor.launch`:

```bash
MAP=$(rospack find velicle_outdoor)/maps/helios_<ngày>_<giờ>
roslaunch velicle_outdoor system_campus_outdoor.launch \
  overall_map_file:=$MAP/pointcloud.ply map_2D_file:=$MAP/map_2D.yaml \
  map_2D_road_file:=$MAP/map_2D_road.pgm
```

Gốc tọa độ là chỗ bắt đầu quét, nên waypoint đã lưu theo map cũ không dùng được với map mới.

## Lưu giữa chừng

Không cần dừng quét:

```bash
rosservice call /helios_slam/save_map
```

## Theo dõi khi đang quét

```bash
rostopic echo /helios_slam/status
```

- `skipped`: số lần quét bị bỏ vì máy không kịp. Tăng liên tục thì tắt bớt chương trình nặng.
- `lost`: số lần không khớp được với map. Bình thường là 0; nếu tăng, dừng xe rồi chạy
  chậm lại qua đoạn vừa đi.
- `loops`: số vòng đã khép. Đi lại chỗ cũ mà số này không tăng thì chạy sát đường cũ hơn.

## Tùy chọn của launch

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `run_lidar` | `true` | đặt `false` nếu driver Helios đã chạy ở nơi khác |
| `rviz` | `true` | mở RViz |
| `save_dir` | `velicle_outdoor/maps` | nơi lưu map |
| `record_raw` | `false` | ghi thêm LiDAR thô và IMU, khoảng 0,4 GB mỗi phút |
| `record_dir` | thư mục home | nơi lưu file ghi thô |
| `threads` | `4` | số luồng CPU cho phần khớp map |
| `map_2d_resolution` | `0.2` | cỡ ô của map 2D (m) |
| `map_2d_min_height`, `map_2d_max_height` | `0.25`, `1.8` | khoảng cao so với mặt đất được coi là vật cản (m) |
| `horizontal_angle_min_deg`, `horizontal_angle_max_deg` | `-160`, `160` | không đưa vào map vùng phía sau xe, nơi người điều khiển đi theo |

Nên bật `record_raw:=true` cho các lần quét quan trọng: có dữ liệu thô thì luôn dựng lại
được map mà không phải chạy xe lại.

## Dựng lại map từ file ghi thô

Không cần roscore:

```bash
rosrun helios_slam helios_slam_bag FILE.bag THU_MUC_LUU \
  "$(rospack find helios_slam)/config/helios32.yaml"
```

## Nếu thay LiDAR khác

`config/helios32.yaml` chứa sai số góc đo riêng cho con LiDAR đang lắp trên xe. Với LiDAR
khác, đặt `ring_elevation_offset_deg: []` cho tới khi đo lại.
