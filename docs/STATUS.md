# TRẠNG THÁI HIỆN TẠI

> Cập nhật: **2026-11-12 23:17 · OpenCode**
> Phase: **3 — đã hiệu chuẩn camera↔LiDAR (sơ bộ) và bật overlay; chờ nghiệm thu trên robot**

## 1. Trạng thái các phase

| Phase | Nội dung | Trạng thái |
|---|---|---|
| 0 | Camera, LiDAR, đồng bộ giờ | 🟢 Camera MJPEG 640×480 qua HTTP (snapshot 68 KB), `/scan_full` 10 Hz, `/imu/data_raw` 25 Hz; giờ Pi đã đồng bộ |
| 1 | Video HTTP trong dashboard, tách khỏi DDS/tunnel | 🟢 `mecanum-media.service` (ustreamer) chạy trên Pi; 8.6 fps / 4.6 Mbps trong 38 s |
| 2 | Tối ưu control plane | ⬜ Chưa (P0 DDS `initialPeers` đang chờ) |
| 3 | Camera + LiDAR geometric overlay | 🟢 Intrinsics/extrinsics thật đã sinh từ LiDAR, `calibration_valid: true`, overlay bật; chờ nghiệm thu bằng mắt trên app |
| 4–5 | AI ngôn ngữ, semantic map/VLM | ⬜ Chưa làm |

## 2. Thay đổi fusion hiện có

- Camera dùng cùng `HttpMjpegCamera`; frame UI và shared latest-frame slot tách riêng nên UI
  không thể lấy mất fusion frame. Snapshot có sequence, giờ laptop nhận frame và monotonic age.
  Không mở HTTP stream thứ hai.
- DashboardRosNode giữ tối đa 5 snapshot `/scan/local`; ROS callback chỉ sao chép metadata/ranges.
- `camera_lidar_fusion.py` lọc ranges sai, chuyển polar→Cartesian, chọn scan midpoint gần
  giờ nhận frame, lấy `laser → camera_optical_frame` qua TF2, áp dụng intrinsics/distortion
  OpenCV rồi vẽ overlay.
- Checkbox overlay mặc định tắt. Khi bật mà thiếu dữ liệu/calibration, camera gốc vẫn hiển thị
  và trạng thái báo `WAITING_CALIBRATION`, `WAITING_LIDAR_OR_TIME` hoặc lỗi tương ứng.
- Nút “Lưu ảnh calibration” lưu frame của worker đang chạy vào `~/mecanum_camera_calibration/`
  (vẫn hữu ích khi muốn kiểm tra ảnh thô); quy trình chính thức hiện là
  `scripts/calibrate_camera_lidar.py`, **không cần** 25 ảnh checkerboard nữa.
- Cấu hình mặc định trong `config/camera_lidar_fusion.yaml`; từ 2026-11-12 hai file calibration
  đã `calibration_valid: true` (số đo thật, xem mục 3b) và overlay được bật. Vẫn không dùng
  intrinsic zero hay extrinsic giả: nếu YAML không hợp lệ, fusion báo `WAITING_CALIBRATION`.
- `camera_link` + `camera_optical_frame` chỉ có trong Xacro khi `camera_tf:=true`; `app.py`
  chỉ truyền pose đo được khi `MECANUM_CAMERA_TF=1` và extrinsic YAML hợp lệ.

## 3. Kiểm chứng

- Python syntax check: PASS.
- `python3 -m unittest discover -s src/mecanum_robot/test -p 'test_camera_lidar_fusion.py' -v`:
  PASS, 8 tests (includes calibration path resolution, distortion handling, and
  non-consuming camera mailbox snapshot).
- Xacro default-off và camera frames khi bật `camera_tf`: PASS.
- `colcon build --symlink-install --packages-select mecanum_robot`: PASS (2026-11-11 00:37).
- Runtime camera, `/scan/local`, TF và phép chiếu trên vật cản: CHƯA KIỂM CHỨNG trong lượt này;
  không khởi chạy/restart app, tunnel hay gateway.
- Không có `pytest` executable; các test mới dùng `unittest` để chạy được trong môi trường hiện tại.

## 3a. Sửa lỗi hiển thị camera fusion và RViz (2026-11-11)

- Ảnh người dùng gửi cho thấy camera HTTP vẫn có hình. Fusion báo `No such file` vì
  Dashboard ghép tên calibration tương đối vào package share root; các file thật được
  cài dưới `share/mecanum_robot/config`. Đã sửa để resolve đường dẫn tương đối cạnh
  `camera_lidar_fusion.yaml`; file intrinsic/extrinsic mẫu vẫn không hợp lệ về calibration,
  nên trạng thái đúng sau sửa là `WAITING_CALIBRATION` cho tới khi hiệu chuẩn thật.
- Log ROS mới nhất ghi launch dừng với `Unable to parse ... robot_description as yaml`.
  Đã bọc kết quả Xacro bằng `ParameterValue(..., value_type=str)` trong desktop/laptop,
  display và core launch. Lỗi đó làm launch thoát trước khi node RViz được tạo, giải thích
  vì sao cửa sổ bản đồ 2D không xuất hiện.
- Source/build/test đã kiểm tra; app và RViz chưa được khởi chạy lại trong lượt này nên
  chưa xác nhận runtime sau sửa.

## 3b. Hiệu chuẩn camera↔LiDAR (2026-11-12)

Không dùng checkerboard, không cần thước dài. Vật hiệu chuẩn là tấm/vật phẳng sáng đặt trước
robot; LiDAR đo trực tiếp hình học của nó, ảnh cho số pixel, mô hình pinhole giải ra tiêu cự và
vị trí camera.

| Đại lượng | Giá trị | Nguồn |
|---|---|---|
| Mặt vật (hệ laser) | `x = 0.816 m`, `y = −0.217 … +0.348 m` (rộng 0.565 m) | `/scan_full`, bước nhảy range `0.881→1.51 m` tại `+23.3°` và `0.866→1.46 m` tại `−14.5°` |
| Vật trong ảnh | `u = 100 … 595 px`, `v ≈ 185 … 282 px` | snapshot 640×480 |
| Tiêu cự | `f = 673.2 px` (HFOV 50.9°, VFOV 37.3°) | khớp 3 ràng buộc, residual 0.00 px |
| Lệch ngang | `y = +0.0950 m` → camera nằm **bên trái** trục LiDAR | cùng phép giải, `yaw = 0.00°` |
| Cao độ | `z = 0.1801 m` (ngang mặt phẳng scan) | chỉ bị chặn trong `z ∈ [0.113, 0.216] m` |
| Extrinsic ghi vào YAML | `xyz = [0.1548, 0.0950, 0.1801]`, `rpy = [0, 0, 0]` | `config/camera_lidar_extrinsics.yaml` |

- Overlay kiểm chứng: đường chiếu của `/scan_full` nằm đúng trên mặt vật (u 100..575, v≈235),
  không lệch dọc — ảnh `calib_overlay2.png` trong phiên làm việc.
- **Bug đã sửa:** `camera_optical_joint` dùng `rpy=(+π/2,0,+π/2)` sinh ma trận lật 180° so với
  quy ước optical chuẩn; đổi sang `(−π/2,0,−π/2)`. Không sửa thì overlay luôn lật ngược.
- Chưa đo: `cx/cy` (giả định tâm ảnh), méo ống kính (đặt 0), `pitch` (đặt 0), cao độ chính xác.



## 4. Việc còn thiếu để nghiệm thu fusion

1. Chạy `app.py` với `MECANUM_CAMERA_TF=1`, bật checkbox overlay và so vật thật ở 0.5 / 1.0 /
   2.0 m. Nếu lệch **dọc**: chỉnh `z` trong `camera_lidar_extrinsics.yaml` theo bước 2–3 cm.
   Nếu lệch **ngang**: chạy lại `scripts/calibrate_camera_lidar.py` với `--u-left/--u-right/
   --u-center` đo lại trên ảnh mới.
2. Đo `cx/cy` và méo ống kính nếu cần độ chính xác >5 px ở rìa ảnh (hiện đặt 0).
3. Đo chênh cao tâm quét LiDAR ↔ tâm thấu kính bằng thước/thước kẹp để thay `z` bằng số đo thật.
4. `colcon build --symlink-install --packages-select mecanum_robot` **đã PASS** (2026-11-12,
   1.11 s) và Xacro sinh đúng `rpy="-1.57079632679 0 -1.57079632679"`; còn lại xác nhận TF
   `laser → camera_optical_frame` trên runtime bằng `ros2 run tf2_ros tf2_echo`.
5. Timestamp HTTP là lúc laptop nhận frame, không phải thời điểm phơi sáng; khi robot chạy, phép
   ghép thời gian chỉ gần đúng.

## 5. Bất biến được giữ

- Không phát ảnh lên DDS, không thay pipeline `/scan/local`, SLAM/Nav2 hay điều khiển.
- Không sửa hoặc deploy gì lên Pi trong lượt hiệu chuẩn này.
- Camera gốc vẫn là nguồn hiển thị khi fusion không khả dụng; tắt bằng
  `camera_lidar_fusion.yaml → enabled: false`.
