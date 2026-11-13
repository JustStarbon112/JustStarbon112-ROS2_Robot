# TRẠNG THÁI HIỆN TẠI

> Cập nhật: **2026-11-14 04:10 · Claude**
> Phase: **3 — đã hiệu chuẩn camera↔LiDAR bằng số đo thật (ADR-014); chờ người dùng nhìn overlay trên app**
>
> Sự kiện 2026-11-13: thẻ nhớ Pi hỏng, đã flash lại (Raspberry Pi OS Bookworm). Đã khôi phục toàn bộ
> phía Pi (IP .67, tunnel, Docker + image ROS Humble, gateway, camera, đồng bộ giờ) — xem
> `tools/TUNNEL.md` mục "Khôi phục Pi sau khi flash lại thẻ nhớ".

## 1. Trạng thái các phase

| Phase | Nội dung | Trạng thái |
|---|---|---|
| 0 | Camera, LiDAR, đồng bộ giờ | 🟢 (đo lại 2026-11-14 sau flash thẻ) camera snapshot 34–42 KB, `/scan_full` 10.04 Hz, `/imu/data_raw` 24.5 Hz, ESP32 921600 + STM32 connected; Pi lấy giờ từ laptop `NTP=10.200.0.1` |
| 1 | Video HTTP trong dashboard, tách khỏi DDS/tunnel | 🟢 `mecanum-media.service` (ustreamer) chạy trên Pi; 8.6 fps / 4.6 Mbps trong 38 s |
| 2 | Tối ưu control plane | 🟡 DDS: **giữ Discovery Server** (ADR-012), migration `initialPeers` đã huỷ; các tối ưu khác chưa làm |
| 3 | Camera + LiDAR geometric overlay | 🟢 Đã hiệu chuẩn (ADR-014): f = 627.3 px (HFOV 54.1°), camera `xyz=[0.1766, 0, 0.1801]`, yaw +8.26°; overlay khớp thùng carton và tấm xốp trên ảnh thật; dashboard không còn nút hiệu chuẩn |
| 4–5 | AI ngôn ngữ, semantic map/VLM | ⬜ Chưa làm |

## 2. Thay đổi fusion hiện có

- Camera dùng cùng `HttpMjpegCamera`; frame UI và shared latest-frame slot tách riêng nên UI
  không thể lấy mất fusion frame. Snapshot có sequence, giờ laptop nhận frame và monotonic age.
  Không mở HTTP stream thứ hai.
- DashboardRosNode giữ tối đa 5 snapshot `/scan/local`; ROS callback chỉ sao chép metadata/ranges.
- `camera_lidar_fusion.py` lọc ranges sai, chuyển polar→Cartesian, chọn scan midpoint gần
  giờ nhận frame, áp dụng intrinsics/distortion OpenCV rồi vẽ overlay. Từ 2026-11-14 ma trận
  `optical←laser` dựng từ YAML extrinsic (+ offset thanh trượt) ∘ TF `base_link←laser`
  (`camera_lidar_autocal.optical_from_laser`), không cần `MECANUM_CAMERA_TF`/restart.
- Checkbox overlay mặc định tắt. Khi bật mà thiếu dữ liệu/calibration, camera gốc vẫn hiển thị
  và trạng thái báo `WAITING_CALIBRATION`, `WAITING_LIDAR_OR_TIME` hoặc lỗi tương ứng.
- Dashboard **không có nút hiệu chuẩn** (ADR-014): checkerboard ≥25 ảnh đã xoá; nhóm chụp 3 tư thế
  của ADR-013 cũng đã gỡ theo yêu cầu người dùng. Hiệu chuẩn nằm ở
  `~/.config/mecanum_robot/camera_{intrinsics,lidar_extrinsics}.yaml` (ưu tiên) và bản sao mặc định
  trong `config/`; hiệu chuẩn lại bằng `scripts/calibrate_camera_lidar.py`.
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



## 3c. Hiệu chuẩn 3 tư thế (2026-11-14, ADR-013)

- Tham số giải: `f`, `yaw`, `ty` (khi các tư thế chênh độ sâu ≥ 25 cm); `cx` = tâm ảnh (trùng tác
  dụng với `yaw`). Hợp lệ khi RMS ≤ 3 px, max ≤ 8 px, HFOV 30–120°.
- Phát hiện: phép giải 1 tư thế của 2026-11-12 không tách được `ty` với `yaw` → giá trị
  `ty = +0.095 m` trong YAML mặc định **chưa đáng tin**; hiệu chuẩn 3 tư thế sẽ thay nó.
- Kiểm chứng: 16 test tổng hợp PASS; GUI offscreen PASS; dữ liệu thật (thùng 0.815 m) nhận đúng
  mép u=114…590 px, overlay nằm trên mặt thùng (1 tư thế, f=645 px — chưa tự kiểm được).

## 3d. Hiệu chuẩn bằng số đo thật (2026-11-14 01:20, ADR-014)

| Đại lượng | Giá trị | Nguồn |
|---|---|---|
| Vị trí dọc ống kính | `tx = 0.0738 m` trước tâm quét | LiDAR đo tấm xốp 0.3538 m − 28 cm (người dùng đo) |
| Lệch ngang | `ty = 0` | người dùng: camera thẳng hàng trước LiDAR |
| Tiêu cự | `f = 627.3 px`, HFOV 54.1° | mẫu thùng carton 0.815 m, mép ảnh u 114…590 |
| Yaw camera | `+8.26°` (xoay sang trái) | cùng mẫu |
| z / pitch | `0.1801 m` (= mặt quét) / `0` | giả định — LiDAR 2D không đo được |

Kiểm chứng: overlay production trên thùng carton và tấm xốp đều nằm trên mặt vật;
`CameraLidarFusionWorker` → `FUSION_OK`, 86 điểm. Chưa có phần dư tự kiểm (1 mẫu ngang).

## 4. Việc còn thiếu để nghiệm thu fusion

1. **Người dùng:** mở lại `python3 app.py`, bật “Hiển thị điểm LiDAR lên ảnh”, đặt vật ở 0.5–2 m:
   chấm LiDAR phải nằm trên mặt vật. Lệch dọc → báo để chỉnh `z`/`pitch` trong YAML.
2. Nghiệm thu bằng mắt ở 0.5 / 1.0 / 2.0 m: lệch < 40 px so với biên vật (ADR-011 ngưỡng cũ vẫn dùng).
3. Méo ống kính chưa mô hình hoá; chỉ làm nếu cần < 2 px ở rìa ảnh.
4. Timestamp HTTP là lúc laptop nhận frame, không phải thời điểm phơi sáng; khi robot chạy, phép
   ghép thời gian chỉ gần đúng — hiệu chuẩn phải làm khi xe đứng yên.

## 4b. Test

- `pytest test/` → **239 passed, 0 failed** (2026-11-14 02:00). 12 test lỗi thời (gamepad,
  kinematics, control_logic, tf_tree) đã cập nhật theo hành vi người dùng kiểm chứng trên robot.

## 4c. Bánh xe — hiệu chuẩn PID 2026-11-14 03:25 (ADR-015)

- FR hoạt động (đấu lại dây A/B). Motor cả 4 bánh ~72 RPM ở PWM 255 vòng hở.
- PID mới Kp 0.5 / Ki 2.0 / trim 0: test 8 hướng 60 RPM 20 s/hướng → 0 bất thường, RPM 59.6–61.6,
  dao động ±1.3–4.3 RPM, quãng đường 4 bánh lệch ≤ 1.6 % (`scripts/8dir_report_2026-11-14_tuned.json`).
  Bất đối xứng chiều của RL được khâu I bù hết.
- Chưa kiểm trên sàn có tải.
- `wheel_trim.json` (trim tự học phía laptop) đặt về 0 — không dùng khi đã có trim hiệu chuẩn.
- Nav2: không thêm PID (ADR-016). Sàn tốc độ bánh cho lệnh Nav2 chậm 28.2 → 16 RPM (`nav_min_wheel_rpm`);
  dưới 16 RPM motor kẹt-trượt (`scripts/lowspeed_tracking_2026-11-14.json`). Chưa thử Nav2 trên sàn.

## 5. Bất biến được giữ

- Không phát ảnh lên DDS, không thay pipeline `/scan/local`, SLAM/Nav2 hay điều khiển.
- Không sửa hoặc deploy gì lên Pi trong lượt hiệu chuẩn này.
- Camera gốc vẫn là nguồn hiển thị khi fusion không khả dụng; tắt bằng
  `camera_lidar_fusion.yaml → enabled: false`.
