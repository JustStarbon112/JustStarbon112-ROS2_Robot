# TRẠNG THÁI HIỆN TẠI

> File này **rewrite mỗi lần sửa code**. Giữ dưới ~120 dòng. Lịch sử chi tiết ở `CHANGELOG.md`.
>
> Cập nhật: **2026-11-10 15:08 · OpenCode**
> Phase: **0 — chưa bắt đầu** (mới xong audit + tài liệu)

---

## 1. Đang ở đâu

| Phase | Nội dung | Trạng thái |
|---|---|---|
| **0** | Camera ra frame · LiDAR publish · đồng bộ giờ · dọn Docker/log | 🔴 **đang chờ** |
| 1 | Tách media plane (ustreamer HTTP, bỏ route `/32`, 5 GHz) | ⬜ chưa |
| 2 | Khoá control plane (scan 5 Hz, QoS, log rotate) | ⬜ chưa |
| 3 | Camera + LiDAR fusion → `/scene` | ⬜ chưa |
| 4 | AI ngôn ngữ tự nhiên | ⬜ chưa |
| 5 | Ngữ nghĩa / VLM | ⬜ chưa |

**Chưa có thay đổi code nào được thực hiện.** Toàn bộ kết luận dưới đây là từ audit
read-only ngày 2026-11-10.

---

## 2. Đang làm (claim)

| Agent | Khu vực | Từ | Hết hạn |
|---|---|---|---|
| OpenCode | `AGENTS.md`, `docs/*`, `tools/docs_check.sh` | 2026-11-10 14:55 | 2026-11-10 16:00 |

---

## 3. Số đo mới nhất (baseline 2026-11-10)

| Chỉ số | Giá trị đo | Ngưỡng cần đạt |
|---|---|---|
| RTT laptop→Pi qua `tun0` | 25 ms TB, **mdev 14 ms** | < 60 ms p95 |
| RTT tới hotspot (không tunnel) | 1.3 ms | — |
| Burst UDP Pi→laptop | 50 Mbit/s nhưng **chỉ nhận 6 %** | 0 % mất khi ≤ 3 Mbps |
| Băng thông DDS hiện tại | **không đo được** (DDS chết) | < 100 KB/s |
| Telemetry ESP32 tới laptop | **0 message / 12 s** | age p99 < 300 ms |
| Video | **không có frame** | ≥ 8 fps, 0 stall > 1 s |
| `/scan_full` | **không publish** | 5–7 Hz |
| Lệch đồng hồ Pi | **−6 ngày** | < 10 ms |
| Pi CPU (chỉ gateway) | ~19 % container | < 60 % khi thêm video |
| Pi temp / throttled | 41 °C · `0x0` | < 75 °C · `0x0` |
| Dung lượng đĩa Pi | 57 GB, dùng 25 GB | > 15 GB trống |
| Docker rác | 51 image, 12 GB, 98 % reclaimable | đã prune |

---

## 4. Blocker (theo thứ tự phải gỡ)

1. 🔴 **Camera không ra frame** — `/dev/video0` (Jieli UVC) liệt kê format nhưng
   `ffmpeg` treo ở open, cả MJPG và YUYV. Nghi **nguồn hub USB** (4 thiết bị / 1.2 A).
2. 🔴 **LiDAR không publish `/scan_full`** — `sllidar_node` báo health OK rồi im lặng.
3. 🔴 **DDS Pi↔laptop chết** — laptop không nhận `/robot/hardware/status`, Pi không nhận
   topic từ laptop. Chưa rõ nguyên nhân gốc.
4. 🟠 **Đồng hồ Pi lệch 6 ngày** — không RTC, hotspot không có internet.
5. 🟠 **Route `192.168.137.67/32 via tun0`** nhốt mọi traffic vào tunnel TCP.
6. 🟡 **`mecanum-web-teleop.service` lỗi** — trỏ script không tồn tại, restart loop 5 s.
7. 🟡 **Docker không rotate log** + 12 GB image rác.

---

## 5. Việc tiếp theo (ưu tiên từ trên xuống)

1. Test camera bằng `ffmpeg` MJPG/YUYV, thử cổng USB trực tiếp + hub có nguồn.
2. Test LiDAR raw (dừng container tạm) để tách lỗi phần cứng vs driver.
3. Kiểm tra DDS: dùng `ros2 topic echo` / probe rclpy 2 chiều.
4. Cấu hình chrony (Pi → `10.200.0.1`).
5. Bỏ route `/32`, hạ MTU `tun0` 1400, bật hotspot 5 GHz.
6. Cài `ustreamer` + systemd unit `mecanum-media`.
7. Đo lại toàn bộ bảng mục 3 và cập nhật file này.

---

## 6. Ghi chú vận hành

- Pi chạy container `mecanum_hardware_gateway` (up 13 phút tại thời điểm audit, nhưng
  log ghi 2026-11-04 → xác nhận lại giờ hệ thống trước khi đọc log).
- Không sửa file trên Pi; sửa trên laptop rồi `scripts/deploy_to_pi.sh`.
- Chỉ chạy **một** `app.py` và **một** chủ sở hữu `map→odom` tại một thời điểm.
