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
**Quyết định:** Video đi **HTTP thẳng** `http://192.168.137.67:8080/stream` (ustreamer,
MJPEG passthrough). Không topic ảnh nào được publish qua DDS/tunnel.
**Hệ quả:** Không thể làm nghẽn telemetry; CPU Pi giảm (~3–8 % thay vì ~30 %).
Dashboard cần cửa sổ xem riêng (không sửa `dashboard.py` ở giai đoạn đầu).

---

## ADR-003 — Ba mặt phẳng truyền thông tách biệt
**Trạng thái:** ACCEPTED · 2026-11-10
**Quyết định:**
1. Điều khiển: DDS qua `tun0`, mục tiêu < 300 kbps.
2. Media: HTTP thẳng qua Wi-Fi, không tunnel.
3. AI: local trên laptop, chỉ trao đổi JSON nhỏ qua DDS.
**Hệ quả:** Bỏ route `192.168.137.67/32 via tun0` để media đi đường thẳng; hạ MTU
`tun0` xuống 1400; khuyến nghị hotspot 5 GHz.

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
