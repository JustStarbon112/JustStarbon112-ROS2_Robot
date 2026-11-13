# DECISIONS — các quyết định kiến trúc (ADR)

> Mỗi quyết định đã chốt ghi 1 mục. **Không tự ý đảo ngược** quyết định đang `ACCEPTED`.
> Muốn đổi: tạo ADR mới, đánh dấu ADR cũ là `SUPERSEDED by ADR-xxx`, ghi lý do.

---

## ADR-001 — Pi 4 là gateway thuần, toàn bộ AI chạy trên laptop
**Trạng thái:** ACCEPTED · 2026-11-10
**Bối cảnh:** Pi 4 không có NPU, 4×A72 1.5 GHz; laptop có i7-13650HX + RTX 4050 6 GB.
**Quyết định:** Pi chỉ cầu ROS↔serial, đọc IMU/LiDAR/camera, phát video. Không chạy
YOLO/LLM/VLM/ASR. Mọi model chạy trên laptop.
**Hệ quả:** Pi CPU giữ ~25 %, ổn định dài hạn; AI có thể nâng cấp mà không đụng robot.
Đánh đổi: robot phụ thuộc laptop (chấp nhận — laptop vốn đã là bộ não cho Nav2).

---

## ADR-002 — Ảnh không đi qua DDS
**Trạng thái:** ACCEPTED · 2026-11-10
**Bối cảnh:** `camera_node` publish `CompressedImage` với QoS **RELIABLE, depth 1** qua
DDS → tunnel TCP. Một fragment mất gây retransmit + head-of-line blocking, làm encoder
telemetry chậm → an toàn STOP robot ("đơ" khi mở camera).
**Quyết định:** Video đi HTTP từ ustreamer Pi qua Windows portproxy tới dashboard.
Không topic ảnh nào được publish qua DDS/tunnel; chi tiết route trong ADR-009.
**Hệ quả:** Video không chiếm DDS/tunnel. Dashboard hiển thị MJPEG bằng HTTP trong
worker riêng, giữ tối đa một frame mới nhất và tự kết nối lại; stream Pi giới hạn
640×480, tối đa 10 fps.

---

## ADR-003 — Ba mặt phẳng truyền thông tách biệt
**Trạng thái:** SUPERSEDED by ADR-009 · 2026-11-10
**Quyết định:**
1. Điều khiển: DDS qua `tun0`, mục tiêu < 300 kbps.
2. Media: HTTP thẳng qua Wi-Fi, không tunnel.
3. AI: local trên laptop, chỉ trao đổi JSON nhỏ qua DDS.
**Hệ quả cũ:** Bỏ route Pi `/32` khỏi `tun0`; cách này khiến WSL NAT không SSH được
tới Pi và làm `app.py` không khởi động lại được gateway.

---

## ADR-009 — Tách video khỏi tunnel nhưng giữ đường SSH quản trị
**Trạng thái:** ACCEPTED · 2026-11-10
**Bối cảnh:** WSL2 NAT không truy cập trực tiếp ổn định mạng hotspot `192.168.137.0/24`.
Khi bỏ route Pi `/32` khỏi tunnel, WSL chọn `eth0` và SSH tới Pi timeout; chuyển route
đó qua tunnel thì video cũng sẽ đi vào tunnel nếu dashboard gọi thẳng Pi.
**Quyết định:** Route `192.168.137.67/32` qua `tun0` chỉ cho SSH/quản trị và DDS. Video
đi HTTP qua Windows portproxy tại WSL gateway `:8080`, được chuyển từ Windows Wi‑Fi
đến Pi `:8080`. Dashboard tự mở endpoint portproxy; tuyệt đối không stream ảnh qua DDS
hay SSH tunnel. Installer xác nhận route và lấy được snapshot trước khi báo thành công.
**Hệ quả:** Một lần cấu hình portproxy/firewall trên Windows; sau đó video và robot
management đi các đường riêng. Nếu snapshot preflight lỗi, cài đặt phải báo lỗi thay vì
để người dùng tưởng camera đã sẵn sàng.

---

## ADR-010 — Geometric overlay dùng HTTP frame hiện tại và `/scan/local`, mặc định tắt
**Trạng thái:** ACCEPTED · 2026-11-11
**Bối cảnh:** Dashboard đã nhận camera qua HTTP riêng; `/scan/local` đã được laptop controller
đưa về frame `laser`, kiểm tra TF và timestamp. Ảnh không có ROS header/capture timestamp,
CameraInfo ROS hiện có K=0, và pose camera vật lý chưa được xác nhận.
**Quyết định:** Fusion laptop-side dùng snapshot đọc chung từ worker MJPEG hiện tại và buffer
5 scan; không tạo HTTP client hoặc ROS image publisher mới. Checkbox overlay mặc định tắt.
Không chiếu nếu intrinsic/extrinsic YAML chưa có `calibration_valid: true`; scan pairing dùng
midpoint gần đúng và báo delta lúc nhận frame. Intrinsic được hiệu chuẩn bằng ảnh đã lưu từ
dashboard; extrinsic phải được đo/kiểm chứng, không lấy pose lịch sử làm sự thật. Xacro chỉ
tạo camera frames khi `camera_tf:=true`; `app.py` giữ mặc định tắt và chỉ truyền pose YAML
đã xác nhận khi `MECANUM_CAMERA_TF=1`. Phép chiếu lấy ma trận từ TF2.
**Hệ quả:** Camera và LiDAR có thể được hiển thị cùng nhau mà không đổi DDS/video/control path.
Overlay khi robot chạy chưa được xem là chính xác theo thời điểm phơi sáng; cần static test
và đánh giá motion error trước khi nghiệm thu hoặc phát `/scene`.

---

## ADR-004 — Code AI nằm trong package sidecar `mecanum_ai`, mặc định tắt
**Trạng thái:** ACCEPTED · 2026-11-10
**Quyết định:** Code mới nằm ở `src/mecanum_ai/`. Repo cũ chỉ chạm 4 chỗ, tất cả
`default=false`: thêm section `ai:`/`perception:` trong `robot.yaml`, mode `NL` +
subscriber `/cmd_vel_nl` trong `laptop_controller.py`, thêm QoS profile trong `qos.py`,
entry point trong `setup.py`. Pi **0 file sửa**.
**Hệ quả:** AI/camera crash không làm robot đơ; bỏ package là về nguyên trạng.
Đánh đổi: cấu hình camera tồn tại ở 2 nơi (chấp nhận).

---

## ADR-005 — Lệnh ngôn ngữ tự nhiên đi qua mode `NL`, không bypass arbiter
**Trạng thái:** ACCEPTED · 2026-11-10
**Quyết định:** LLM chỉ sinh JSON thuộc schema cố định (`goto | move | query | stop`).
Lệnh đi vào `/cmd_vel_nl` và chỉ có hiệu lực khi arbiter ở mode `NL` (mô phỏng cơ chế
`MIT` đã có). Từ khoá "dừng/stop" có **fast-path < 100 ms**, không qua LLM.
**Hệ quả:** Không có đường tắt xuống serial; giới hạn tốc độ và thời lượng được clamp
tại controller; lỗi AI không thể vượt qua lớp an toàn.

---

## ADR-006 — Ngưỡng nghiệm thu cố định
**Trạng thái:** ACCEPTED · 2026-11-10
**Quyết định:** Một thay đổi chỉ được coi là ĐẠT khi đạt các ngưỡng:
Pi TX < 3 Mbps · DDS < 100 KB/s · telemetry age p99 < 300 ms · video ≥ 8 fps 30 phút
không stall · lệnh tay < 150 ms · NL "dừng" < 1 s (100 %) · 8 giờ soak không treo,
không restart container, `get_throttled=0x0`, nhiệt < 75 °C.
**Hệ quả:** Mọi entry CHANGELOG phải ghi rõ ĐẠT/CHƯA ĐẠT theo ngưỡng này.

---

## ADR-007 — Tài liệu cập nhật theo tầng, CHANGELOG là kênh bàn giao
**Trạng thái:** ACCEPTED · 2026-11-10
**Bối cảnh:** Hai agent cùng làm; `PROJECT_STATE_AND_RECOVERY.md` đã 92 KB, `README.md`
42 KB. Bắt cập nhật toàn bộ md mỗi lần sửa là tốn kém và dễ sinh nội dung sai.
**Quyết định:** Áp dụng phân tầng ở `AGENTS.md` mục 4. Mỗi lần sửa code bắt buộc cập nhật
`CHANGELOG.md` + `STATUS.md` + `CLAIMS.md`; các file lớn chỉ cập nhật khi đúng loại
thay đổi. `tools/docs_check.sh` kiểm tra tự động.
**Hệ quả:** Chi phí ghi chép ~30 dòng/lần; agent sau đọc 5 file là đủ ngữ cảnh.

---

## ADR-008 — Quản lý phiên bản bằng git (baseline cục bộ)
**Trạng thái:** ACCEPTED · 2026-11-10
**Bối cảnh:** Repo không có `.git`; hai agent cùng sửa thì không thể diff/revert.
**Quyết định:** `git init` tại `DoAn_XeTuHanh_ROS2`, commit baseline. `build/`, `install/`,
`log/`, `__pycache__`, log runtime và build firmware được ignore.
**Hệ quả:** Mỗi thay đổi có thể hoàn tác; commit message theo mẫu
`<phase>: <việc> (<agent>)`.

---

## ADR-011 — Hiệu chuẩn camera↔LiDAR bằng vật phẳng do chính LiDAR đo
**Trạng thái:** ACCEPTED · 2026-11-12
**Bối cảnh:** Quy trình cũ yêu cầu ≥25 ảnh checkerboard ở nhiều góc và một thước dài để đo
khoảng cách/kích thước ô. Người dùng không có thước dài, không muốn chụp 25 ảnh, và tấm
checkerboard in trên giấy cũng không phẳng. Trong khi đó LiDAR 2D đã cho vị trí tuyệt đối
(±1 cm) của mọi mặt phẳng đứng trong tầm quét.
**Quyết định:**
1. Dùng **một** vật phẳng, sáng, đặt trước robot; cả LiDAR và camera cùng thấy.
2. LiDAR (`/scan_full`, góc thô đã quy về hệ robot) đo mặt vật: `x_face`, `y_left`, `y_right`
   từ các bước nhảy range — không cần thước.
3. Ảnh 640×480 đo `u_left`, `u_right`, `u_center` của cùng vật.
4. Giải đồng thời 3 phương trình pinhole cho `(ty, yaw, f)`; `x` lấy từ CAD
   (`camera 0.155`, `laser 0.1028`); `z` lấy bằng độ cao mặt phẳng scan.
5. Script `scripts/calibrate_camera_lidar.py` sinh hai YAML + ảnh overlay để nghiệm thu,
   thay cho `calibrate_camera_intrinsics.py` (chưa từng được viết).
**Hệ quả:**
- Ưu: nhanh (một ảnh), không cần thước, không cần checkerboard, sai số biên ~2 px.
- Nhược: chỉ ràng buộc **ngang**; `cx/cy`, méo ống kính, `pitch` và cao độ chỉ được chặn
  trong cửa sổ ±5 cm (do mặt phẳng scan phải cắt mặt vật). Ghi rõ giới hạn này trong YAML và
  `STATUS.md`; coi là **provisional** cho tới khi nghiệm thu bằng mắt ở 3 khoảng cách.
- Bắt buộc sửa `camera_optical_joint` về `rpy=(−π/2, 0, −π/2)`; ma trận cũ lật 180° mặt phẳng ảnh.
- Ngưỡng nghiệm thu: vật ở 0.5/1.0/2.0 m, điểm chiếu lệch < 40 px so với biên vật; nếu lệch dọc
  thì chỉnh `z` 2–3 cm mỗi lần, nếu lệch ngang thì đo lại `u_*` và chạy lại script.
**Test:** Script khớp 3 ràng buộc với residual 0.00 px; overlay đặt đúng trên mặt vật
(u 100..575, v≈235); `pytest test_camera_lidar_fusion.py` + test camera_tf PASS (9 tests).
