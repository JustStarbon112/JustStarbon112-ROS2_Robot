# KẾ HOẠCH: Camera + LiDAR + AI tiếng Việt cho robot Mecanum
### Không nghẽn băng thông Pi → laptop, không đơ khi chạy dài

> Trạng thái: **kế hoạch + triển khai phần mềm từng phần**; chưa deploy hay nghiệm thu vật lý.
> Ngày lập: 2026-11-10 · Nguồn: audit trực tiếp qua SSH vào `quan@192.168.137.67`
> Nguyên tắc: **Pi vẫn là gateway thuần** (ESP32/STM32/IMU/LiDAR/camera), **toàn bộ AI chạy trên laptop**.

---

## 0. TL;DR

1. Camera hiện **không ra frame**, LiDAR **không publish scan**, DDS Pi↔laptop **đang chết**, đồng hồ Pi **lệch 6 ngày**.
2. Nguyên nhân "tắt nghẽn băng thông" **không phải Wi-Fi yếu**, mà do **JPEG đi qua DDS RELIABLE, và DDS đi qua SSH-TUN (TCP-trong-TCP)**.
3. Cách sửa: **tách 2 mặt phẳng** — điều khiển nhỏ đi DDS/tunnel, **video đi HTTP thẳng** (không DDS, không tunnel).
4. Camera trên Pi chỉ cần **1 service `ustreamer`** (MJPEG passthrough, ~1.5–2.5 Mbps, CPU < 10 %). **Không build lại container, không sửa code ROS.**
5. Sau khi tách: tổng tải Pi→laptop ~ **1.5–2.5 Mbps / 72 Mbps** (≈ 3 %), telemetry không còn bị chậm → hết "đơ".

---

## 1. Kết quả audit (số đo thật)

| Hạng mục | Kết quả |
|---|---|
| Wi-Fi | 2.4 GHz, ch1, PHY 130 Mbit/s, signal −43 dBm (rất tốt); hotspot Windows: adapter 72.2 Mbps |
| RTT laptop→Pi **qua tun0** | 25 ms trung bình, **mdev 14 ms** (jitter cao), max 40 ms |
| RTT laptop→hotspot (không tunnel) | 1.3 ms, mdev 0.15 ms |
| Burst UDP Pi→laptop qua tun0 | gửi 258.700 gói/3 s, **nhận 15.699 gói (6 %)**, ≈ 50 Mbit/s → nghẽn và mất gói nặng |
| Route | `192.168.137.67/32 via 10.200.0.2 dev tun0` → mọi thứ (SSH, video) bị nhốt trong tunnel |
| DDS Pi↔laptop | **Chết**: laptop subscribe `/robot/hardware/status` 12 s → 0 message; Pi không nhận topic từ laptop |
| LiDAR | `sllidar_node` health OK nhưng **không publish `/scan_full`**; `scan_throttle` cảnh báo nhiều giờ |
| Camera | `/dev/video0` (Jieli UVC 4c4a:4a55) liệt kê được format nhưng **ffmpeg treo ở open**, cả YUYV và MJPG |
| Đồng hồ Pi | Pi = **2026-11-04**, laptop = **2026-11-10** → lệch **6 ngày**, `System clock synchronized: no` |
| Docker | 51 image / 12 GB, **98 % reclaimable**; `LogConfig=json-file` **không rotate** |
| systemd lỗi | `mecanum-web-teleop.service` trỏ script **không tồn tại** → restart loop mỗi 5 s, vô hạn |
| Nhiệt / nguồn | 41 °C idle, `get_throttled=0x0` (nguồn ổn lúc đo) |
| USB | 2×CP2102 + ST-Link + camera **dùng chung 1 hub VIA USB2 480 Mbps** trên 1 cổng Pi |
| Phần cứng AI | Laptop: i7-13650HX 20 threads, **RTX 4050 6 GB**, RAM host 15.6 GB (WSL cấp 7.6 GB) |

**Kết luận:** nền tảng an toàn (PID/watchdog/arbiter) đang tốt. Vấn đề nằm ở **transport và phần cứng USB**, không ở thuật toán.

---

## 2. Vì sao mở camera là nghẽn — 3 nguyên nhân cộng hưởng

### (a) TCP-trong-TCP
Luồng thực tế: `DDS UDP → tun0 → SSH → TCP → Wi-Fi`.
Một gói mất ở Wi-Fi ⇒ TCP của tunnel retransmit ⇒ **head-of-line blocking** cho *tất cả* luồng chung tunnel (kể cả lệnh điều khiển).
Jitter 14 ms × retransmit = trễ hàng trăm ms.

### (b) QoS sai cho video
`CAMERA_QOS` trong `qos.py` là **RELIABLE, depth 1**. Một frame JPEG 30–40 KB mất 1 fragment ⇒ DDS xin gửi lại ⇒ encoder telemetry (cũng RELIABLE) bị xếp sau ⇒ `laptop_controller` thấy encoder cũ ⇒ **cơ chế an toàn cho STOP robot**. Đây chính là cảm giác "đơ", không phải crash.

### (c) Băng thông thực
JPEG q45 640×480 @15 fps ≈ 3.5–5 Mbps danh nghĩa.
Với 6 % mất gói + retransmit: chiếm thực tế **10–15 Mbps** trên link thật chỉ ~25–35 Mbps, lại half-duplex chung với chiều điều khiển.
→ Bão hoà, và **không có QoS ưu tiên** nên lệnh điều khiển bị chậm theo.

### Hệ quả thiết kế
> **Ảnh không được đi qua DDS. DDS không được đi qua một tunnel TCP duy nhất cho mọi thứ.**

---

## 3. Kiến trúc đích

```
┌──────────────── MẶT PHẲNG ĐIỀU KHIỂN (DDS qua tun0, ~200 kbps) ────────────────┐
│ ESP32 20 Hz · STM32 2 Hz · IMU 25 Hz · /scan 5 Hz · status · /cmd_vel         │
│ QoS BEST_EFFORT depth 1 ở phía subscriber; chỉ lệnh an toàn mới RELIABLE       │
└───────────────────────────────────────────────────────────────────────────────┘

┌──────────────── MẶT PHẲNG MEDIA (HTTP thẳng, KHÔNG DDS, KHÔNG tunnel) ────────┐
│ Pi :8080/stream   MJPEG 640×480@10  (ustreamer, passthrough, ~1.5-2.5 Mbps)    │
│ Pi :8080/snapshot JPEG 1 frame (cho VLM khi cần)                               │
└───────────────────────────────────────────────────────────────────────────────┘

┌──────────────── MẶT PHẲNG AI (100 % trên laptop, RTX 4050) ───────────────────┐
│ video_client → frame mới nhất (RAM)                                            │
│ perception   → YOLO11s (GPU) + chiếu /scan vào ảnh → /scene JSON               │
│ nl_node      → VAD → ASR → LLM (JSON schema) → /cmd_vel_nl | Nav2 goal | TTS   │
│ whereami     → /amcl_pose + /scene + semantic_map → "bạn đang ở đâu"           │
└───────────────────────────────────────────────────────────────────────────────┘
```

**Nguyên tắc bất di bất dịch**
1. Ảnh **không** vào DDS, **không** vào tunnel.
2. AI **không** gửi lệnh thẳng xuống serial — phải qua `laptop_controller` (arbiter mode).
3. Mọi thứ thêm vào đều **mặc định tắt**; bỏ ra là robot về nguyên trạng.
4. Không tiến trình camera/AI nào được phép làm sập gateway.

---

## 4. GIAI ĐOẠN 0 — Làm camera chạy được (ưu tiên số 1)

### 4.1 Chẩn đoán trên Pi

```bash
# 1. Ai đang giữ thiết bị?
sudo fuser -v /dev/video0

# 2. Lấy 20 frame, format gốc của camera (MJPG)
timeout 20 ffmpeg -hide_banner -loglevel info \
  -f v4l2 -input_format mjpeg -video_size 640x480 -framerate 10 \
  -i /dev/video0 -frames:v 20 -f null -

# 3. Thử YUYV
timeout 20 ffmpeg -hide_banner -loglevel info \
  -f v4l2 -input_format yuyv422 -video_size 640x480 -framerate 10 \
  -i /dev/video0 -frames:v 20 -f null -

# 4. Nguồn / USB
vcgencmd get_throttled            # phải là 0x0
dmesg | grep -iE "over-current|uvcvideo|1-1\.4" | tail -20
lsusb -t
```

Nếu cả 2 lệnh trên **treo không ra frame** (đúng như hiện tại) → nguyên nhân gần như chắc chắn là **nguồn USB / băng thông UVC**, không phải driver.

### 4.2 Thử theo thứ tự (dừng khi camera ra frame)

| # | Việc làm | Vì sao |
|---|---|---|
| 1 | Rút camera, cắm **thẳng vào cổng USB2 của Pi** (bỏ hub VIA) | loại trừ hub thiếu nguồn |
| 2 | Dùng **hub có nguồn ngoài 5V 2A**, cắm camera + LiDAR vào hub đó | 4 thiết bị đang chia 1.2 A |
| 3 | Đổi cáp USB (cáp dài/không ferrite hay gây lỗi UVC ở 640×480) | lỗi "no frames" rất hay do cáp |
| 4 | `echo 'options uvcvideo quirks=0x80' \| sudo tee /etc/modprobe.d/uvcvideo.conf` rồi `sudo modprobe -r uvcvideo && sudo modprobe uvcvideo` | fix bandwidth cho UVC firmware lỗi |
| 5 | Thêm `usbcore.autosuspend=-1` vào `/boot/firmware/cmdline.txt` (backup trước) | chống USB autosuspend |
| 6 | Thử camera ở 320×240@10 | nếu chạy được ⇒ chắc chắn do băng thông/nguồn |
| 7 | Đo 5V rail bằng đồng hồ khi camera mở | `< 4.75 V` ⇒ đổi nguồn Pi 5.1V/3A chính hãng |

### 4.3 LiDAR cũng "im lặng" — kiểm tra cùng lúc

```bash
sudo systemctl stop docker          # tạm dừng để nhả cổng (nhớ bật lại!)
timeout 3 head -c 200 /dev/robot_lidar | od -An -tx1 | head -5
# Có byte ⇒ LiDAR sống, lỗi ở driver/remap
# Không byte ⇒ mất nguồn LiDAR hoặc cáp
sudo systemctl start docker
```
> Hiện cổng bị driver giữ nên không đọc trực tiếp được. Nếu sau Phase 0 driver vẫn không publish: xem lại `scan_mode`, `serial_baudrate` (C1 dùng 460800) và remap `scan` → `/scan_full`.

### 4.4 Đồng bộ đồng hồ Pi (bắt buộc, 5 phút)

Không có bước này thì mọi fusion camera–LiDAR và TF sẽ sai, dù code đúng.

```bash
# Trên laptop (WSL): cài NTP server nghe trên tun0
sudo apt install -y chrony
sudo tee -a /etc/chrony/chrony.conf <<'EOF2'
allow 10.200.0.0/30
local stratum 10
EOF2
sudo systemctl restart chrony

# Trên Pi: trỏ về laptop
sudo apt install -y chrony
sudo sed -i 's/^pool /#pool /' /etc/chrony/chrony.conf
echo 'server 10.200.0.1 iburst prefer' | sudo tee -a /etc/chrony/chrony.conf
sudo systemctl restart chrony
chronyc tracking        # "System time" phải ~0.0000 giây
```

**Fallback nhanh**: cho `app.py` chạy `ssh quan@pi 'sudo date -s "@$(date +%s)"'` mỗi lần khởi động.

### 4.5 Nghiệm thu Phase 0
- [ ] `ffmpeg` lấy được 100 frame liên tiếp ở 640×480@10, không rơi frame.
- [ ] `ustreamer` (Phase 1) trả `/snapshot` ra ảnh JPEG mở được.
- [ ] `/scan_full` có dữ liệu, `ros2 topic hz /scan` ≈ 5–7 Hz.
- [ ] `chronyc tracking` offset < 10 ms.
- [ ] `vcgencmd get_throttled` = `0x0` khi camera chạy 10 phút.

---

## 5. GIAI ĐOẠN 1 — Tách media plane (hết nghẽn)

### 5.1 Giữ SSH quản trị qua tun0; chuyển camera qua Windows portproxy

WSL2 NAT không route ổn định trực tiếp tới subnet Mobile Hotspot của Windows.
Vì vậy không xóa route `192.168.137.67/32 via 10.200.0.2`: `app.py` dùng SSH tới
Pi để quản lý gateway. Video vẫn không vào SSH tunnel: Windows portproxy nghe tại
WSL gateway `:8080` và chuyển HTTP qua Wi‑Fi tới Pi `:8080`. Chi tiết cài đặt và
route tại `tools/TUNNEL.md` và ADR-009 trong `docs/DECISIONS.md`.

Installer `scripts/install_camera_media.sh` dựng portproxy/firewall, cài tunnel
script có route SSH Pi, rồi xác nhận đường SSH, DDS và `/snapshot`. Đừng chạy khi
`app.py` đang hoạt động vì tunnel sẽ được restart.

### 5.2 Bật 5 GHz cho hotspot
Windows → Settings → Network & Internet → Mobile hotspot → Properties → **Band: 5 GHz**.
Pi 4 hỗ trợ 5 GHz. Đây là nâng cấp **miễn phí, hiệu quả nhất**: throughput gấp đôi, jitter giảm mạnh (tránh ch1 đông đúc).

### 5.3 Chạy ustreamer trên Pi (KHÔNG sửa code ROS, KHÔNG build lại container)

`ustreamer` có sẵn trong Debian 13 (`apt-cache policy ustreamer` → 5.4), chuyên cho việc này: MJPEG passthrough, CPU rất thấp, có sẵn endpoint snapshot.

```bash
sudo apt install -y ustreamer

# Chạy thử trước khi làm service
ustreamer --device=/dev/video0 --format=JPEG --resolution=640x480 \
          --desired-fps=10 --encoder=NOOP --persistent \
          --host=0.0.0.0 --port=8080 --allow-origin='*'
```

Kiểm tra từ laptop:
```bash
curl -s -o /tmp/snap.jpg http://192.168.137.67:8080/snapshot && file /tmp/snap.jpg
ffplay -fflags nobuffer -flags low_delay -framedrop http://192.168.137.67:8080/stream
```

Service chính thức `/etc/systemd/system/mecanum-media.service`:
```ini
[Unit]
Description=Mecanum camera MJPEG (media plane, no ROS)
After=multi-user.target

[Service]
ExecStart=/usr/bin/ustreamer \
  --device=/dev/video0 --format=JPEG --resolution=640x480 \
  --desired-fps=10 --encoder=NOOP --persistent \
  --host=0.0.0.0 --port=8080 --allow-origin=*
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
```
```bash
sudo systemctl daemon-reload
sudo systemctl enable --now mecanum-media.service
systemctl status mecanum-media.service
```

**Vì sao chọn ustreamer thay vì `camera_node.py`:**
- Không đi qua DDS ⇒ không thể làm nghẽn telemetry.
- Không nằm trong container ROS ⇒ camera crash **không** kéo sập gateway.
- Passthrough JPEG gốc của camera ⇒ **không decode/encode**, CPU ~3–8 % so với ~30 % nếu dùng OpenCV.
- Có `/snapshot` sẵn cho VLM, có `/state` để lấy fps/bytes phục vụ giám sát.

### 5.4 Phía laptop — nhận video trong dashboard

Dashboard nhận luồng MJPEG tại `http://192.168.137.67:8080/stream` bằng worker
HTTP riêng, không tạo ROS subscription cho ảnh. Worker tự reconnect và dùng
mailbox chỉ giữ **frame mới nhất** để giao diện chậm cũng không tích hàng đợi.
URL có thể đổi bằng ô camera trong giao diện hoặc biến `MECANUM_CAMERA_URL`.
Luồng hoạt động tối đa 640×480@10 fps; nếu cần chẩn đoán độc lập, vẫn có thể
mở endpoint bằng `ffplay`.

### 5.5 Đo lại băng thông (bắt buộc)

```bash
# Trên Pi, lấy mẫu 2 lần cách 10 s
grep wlan0 /proc/net/dev
# Trên laptop, đo riêng DDS
ros2 topic bw /scan
ros2 topic bw /robot/bridge/esp32/rx
```

### 5.6 Nghiệm thu Phase 1
| Chỉ số | Ngưỡng đạt |
|---|---|
| Tổng TX `wlan0` của Pi khi bật video + LiDAR + telemetry | **< 3 Mbps** |
| Tổng băng thông DDS | **< 100 KB/s** |
| Video | ≥ 8 fps ổn định trong **30 phút**, không stall > 1 s |
| Telemetry ESP32 age (p99) | **< 300 ms**, không lần nào > 1 s |
| RTT tun0 p95 khi video đang chạy | **< 60 ms** |
| Lệnh tay cầm phản hồi | **< 150 ms** |

> Đạt bảng này là bài toán "tắt nghẽn băng thông" đã xong, **trước khi** động tới AI.

---

## 6. GIAI ĐOẠN 2 — Khoá chặt control plane (chống đơ dài hạn)

| Việc | File | Thay đổi |
|---|---|---|
| Giảm tải scan | `config/robot.yaml` | `rate_hz: 5.0`, `decimate: 3` (~170 điểm, vẫn đủ SLAM 0.05 m) |
| Subscriber không xếp hàng | `qos.py` | `ENCODER_QOS`/`HARDWARE_LINK_QOS` dùng BEST_EFFORT phía laptop |
| Docker log rotate | `pi/run_gateway.sh` | thêm `--log-opt max-size=10m --log-opt max-file=3 --memory=3g` |
| Dọn image rác | Pi | `docker image prune -a -f` (giải phóng ~11.8 GB) |
| Bỏ service lỗi | Pi | `sudo systemctl disable --now mecanum-web-teleop.service` |
| Giới hạn journal | Pi | `SystemMaxUse=200M` trong `/etc/systemd/journald.conf` |
| Log ROS ra RAM | Pi | mount tmpfs cho `/root/.ros/log` hoặc `log2ram` |
| Watchdog tầng ứng dụng | laptop | đã có stale-check; chỉ cần **không** để video đăng ký cùng executor |

---

## 7. GIAI ĐOẠN 3 — Camera + LiDAR geometric overlay (trên laptop)

Mục tiêu trước mắt là hiển thị chính các phép đo 2D LiDAR lên ảnh RGB; chưa chạy detector
hay tạo nhãn vật thể. Phần nền đã được triển khai trong dashboard, nhưng trạng thái phase vẫn
CHƯA NGHIỆM THU tới khi intrinsic/extrinsic đo thật và static test chạy trên robot.

1. Camera tiếp tục dùng `HttpMjpegCamera` hiện có. Dashboard giữ việc lấy frame gốc; fusion đọc
   snapshot không tiêu thụ frame, kèm sequence và giờ laptop nhận frame. Ảnh không qua ROS/DDS.
2. `DashboardRosNode` giữ buffer 5 mẫu `/scan/local`; callback chỉ sao chép scan. Fusion chọn
   scan theo midpoint xấp xỉ và ngưỡng timestamp cấu hình. Camera HTTP không có capture timestamp,
   nên delta thể hiện thời điểm nhận frame so với scan, không chứng minh đồng bộ phần cứng.
3. Checkbox dashboard mặc định tắt. Module `camera_lidar_fusion.py` lọc range, dùng góc và
   frame từ `/scan/local` nguyên trạng, chuyển sang Cartesian, biến đổi `laser →
   camera_optical_frame` bằng pose camera trong YAML extrinsic ∘ TF `base_link←laser`
   (`camera_lidar_autocal.optical_from_laser`, ADR-013), áp dụng distortion + K bằng OpenCV,
   rồi vẽ điểm lên bản sao của ảnh gốc.
4. **Hiệu chuẩn không checkerboard, không thao tác trong app (ADR-013/014):** đã đo 2026-11-14 —
   `tx` từ LiDAR + khoảng cách ống kính→tấm xốp 28 cm, `ty = 0` (camera thẳng hàng LiDAR), `f`/`yaw`
   từ mẫu vật phẳng thật có 2 mép trong ảnh. Kết quả ở `~/.config/mecanum_robot/` và
   `config/camera_*.yaml`. Hiệu chuẩn lại khi camera bị chỉnh (robot đứng yên, vật phẳng 0.6–1.5 m,
   cả hai mép vật nằm trong ảnh):

```bash
python3 scripts/calibrate_camera_lidar.py --snapshot http://<WSL Windows gateway>:8080/snapshot \
  --tx 0.0738 --ty 0 --write          # thêm --poses 3 nếu đặt vật ở 3 khoảng cách để tự kiểm RMS
```

5. `z`/`pitch` không quan sát được bằng LiDAR 2D; đang giả định camera ngang mặt quét, pitch 0.
   Nếu overlay lệch dọc, sửa `xyz_m[2]`/`rpy_rad[1]` trong YAML extrinsic. `MECANUM_CAMERA_TF=1`
   chỉ còn cần để hiện `camera_link` trong RViz (đọc file người dùng trước).
6. Sau calibration, kiểm tra robot đứng yên với bìa phẳng ở giữa/trái/phải và 0.5/1/2 m; sau đó
   mới thử chuyển động. Do HTTP frame không có thời điểm phơi sáng và LaserScan quét theo thời gian,
   overlay khi di chuyển còn sai số chuyển động và không phải hardware-synchronized.
7. Không bật ROS camera publisher: `camera_node.py` vẫn có CameraInfo K=0 và không dùng cho fusion.
   Không sửa orientation hay `/scan/local`, không đổi điều khiển/SLAM/Nav2.

Khi đo được khoảng cách/góc, tầng detector có thể lấy tập điểm đã chiếu làm đầu vào rồi mới
gộp median distance theo object box và publish `/scene` theo quyết định phase sau. Phần này chưa có.

```json
{"stamp":1794300000.12,"objects":[
 {"label":"chair","conf":0.71,"bearing_deg":-18,"dist_m":1.24},
 {"label":"door","conf":0.88,"bearing_deg":3,"dist_m":2.31}]}
```

4. **Nghiệm thu**: sai số khoảng cách < 15 % trong dải 0.5–3 m (đo bằng thước), `/scene` ≥ 3 Hz.

> Vì Pi không chạy YOLO, CPU Pi vẫn ~25 % — đúng yêu cầu "Pi chỉ gateway".

---

## 8. GIAI ĐOẠN 4 — AI ngôn ngữ tự nhiên (laptop)

### Luồng xử lý
```
mic laptop → VAD (Silero) → ASR (faster-whisper/PhoWhisper)
          → LLM (JSON schema, grammar) → kiểm tra hợp lệ
          → /cmd_vel_nl (mode NL)  hoặc  Nav2 goal  hoặc  câu trả lời → TTS
```

### Schema lệnh (LLM chỉ được sinh trong tập này)
```json
{"intent":"goto","target":"bàn ăn","speed":"slow"}
{"intent":"move","vx":0.15,"vy":0.0,"wz":0.0,"duration_s":1.0}
{"intent":"query","question":"trước mặt có gì?"}
{"intent":"stop"}
```

### An toàn (không thể bỏ qua)
- `"dừng/stop"` có **fast-path nhận từ khoá < 100 ms**, không qua LLM.
- Thêm **mode `NL`** vào arbiter `laptop_controller` (giống cơ chế MIT đã có): chỉ chạy khi dashboard cấp quyền, rời mode = STOP. **ĐÃ LÀM 2026-11-18 (ADR-030)**: model bonsai-2:9b (Ollama Windows), nút AI + tab "Trợ lý AI", `MECANUM_AI=1`; giọng nói (ASR/TTS) chưa làm.
- Clamp tốc độ theo `nav_max_xy_speed_mps` / `nav_max_rotation_radps`; `duration_s ≤ 3`.
- Không hiểu / confidence thấp ⇒ **hỏi lại**, không đoán.

### Nghiệm thu
Bộ 30 câu tiếng Việt cố định (tiến/lùi/ngang/xoay/dừng/tới bàn ăn/mô tả cảnh):
- ≥ 90 % đúng intent
- **100 %** câu "dừng" → robot dừng < 1 s
- Mọi lệnh đều đi qua `laptop_controller`, không có đường tắt xuống serial.

---

## 8b. Nhận diện vật phía trước — `/scene` (ADR-027, làm 2026-11-17)

**Bật:** `MECANUM_CAMERA_3D=1 MECANUM_PERCEPTION=1 python3 app.py` (lần đầu: `src/mecanum_ai/scripts/export_yolo_onnx.sh`
tạo `~/.local/share/mecanum_ai/models/yolo/yolo11n.onnx`). YOLO11n (thay YOLO11s ở sơ đồ §3 — đủ cho 640×480, ~0.3 GB VRAM).
Vị trí lấy từ `/camera/points_3d` hoặc chấm LiDAR; xem `/scene` (JSON), `ros2 topic echo /scene/status`, hộp + nhãn trong RViz 3D.
Chỉ quan sát. Nghiệm thu §7.4 (sai số < 15 % ở 0.5–3 m, ≥ 3 Hz) **chưa đo** với model thật.
Tiền xử lý / lọc (2026-11-17, ADR-027 bổ sung): `frame_quality.py` (cổng chất lượng + gamma nhẹ khi tối), lọc lớp/ngưỡng/kích thước/xác nhận
nhiều khung trong `scene_geometry.py`; cấu hình mục `preprocess:` / `filter:`; đo bằng `scripts/eval_preprocess.py <thư mục ảnh> [--dashboard-crop]`.

## 9. GIAI ĐOẠN 5 — Ngữ nghĩa & VLM (tuỳ chọn)

- `semantic_map.yaml`: polygon/point → tên địa điểm ("phòng khách", "cửa", "bàn ăn").
- `whereami` node: `/amcl_pose` + `/map` + `/scene` → 1 Hz JSON: vị trí, địa điểm gần nhất, vật đang thấy, khoảng cách vật cản gần nhất.
- VLM chỉ nạp khi user hỏi "thấy gì / trước mặt có gì", dùng `/snapshot` 1 ảnh.
- (Tuỳ chọn) place recognition bằng embedding MobileNetV3 để phát hiện AMCL bị "kidnap".

---

## 9b. Camera + LiDAR 2D → 3D cho SLAM/Nav2 (ADR-017, làm 2026-11-15; B+ ADR-033 2026-11-18)

> ADR-033: cách này = "LiDAR-guided monocular depth" (phương án Gemini đề xuất). Tuỳ chọn mới: `model.kind: metric` (DA V2 Metric-Indoor-Small,
> export bằng `src/mecanum_ai/scripts/export_depth_metric.sh`), `cloud.edge_rel_thresh`, `cloud.rgb`.

**Bật:** `MECANUM_CAMERA_3D=1 python3 app.py` (thêm `MECANUM_CAMERA_3D_MAPPING=1` khi tạo map để chạy
octomap; `MECANUM_CAMERA_3D_MAP=<yaml>` để Nav2 dùng map vật cản 3D đã lưu). Không bật ⇒ hệ y hệt cũ.
**Cài một lần:** `scripts/install_mecanum_ai_env.sh` (venv + onnxruntime-gpu + model, không sudo);
tuỳ chọn `sudo apt install -y ros-humble-octomap-server`.

```
Pi ustreamer ─1 luồng─► camera_hub (127.0.0.1:8090) ─► dashboard
                                   └─ /snapshot ─► depth_3d (Depth Anything V2-S, GPU 6 ms)
/scan/local ─────────────────────────────────────► quy ra mét (RANSAC + sàn) ─► /camera/points_3d
   ─► Nav2 local costmap VoxelLayer (0.03–0.60 m) · octomap_server khi tạo map ─► /map_3d_obstacles
```
**Số đo 2026-11-15 (robot đứng yên, `tools/measure_resources.py` S5 so với S1):** Pi TX 1.65 vs 1.56 Mbps,
tun0 88.6 vs 88.7 KB/s, Pi vẫn 1 client video; laptop CPU 10.7 % vs 9.0 % (depth 6 % một lõi);
depth_3d RSS ~1.3 GB (thư viện CUDA; chế độ CPU ~200 MB nhưng ~200 ms/khung).
**Hiệu chuẩn bắt buộc trước khi tin số 3D:** pitch camera (`scripts/calibrate_camera_pitch.py`, robot đặt
xuống sàn + thùng biết chiều cao, hoặc số đo tay). Đã kiểm tra 2026-11-15: +0.2° ± 1° ⇒ pitch 0 của ADR-014 đúng.
Lưu ý cảnh thử: KHÔNG dùng kệ lưới/vật thưa — LiDAR lọt qua khe đo vật phía sau, camera thấy vật phía trước ⇒ fit hỏng.
**Đã đo 2026-11-15:** 31 cm sai +5–8 %, 65 cm < 4 % (thùng đặc, robot trên giá). Sau ADR-018: thùng ROG 75.5 cm (thước) ⇒ 3D 72.5–75.0 cm (< 4 %), LiDAR 74.6 cm.
Cách đo đúng: median theo dải chiều cao của cloud; KHÔNG dùng "nhóm điểm gần nhất" (bị điểm lẻ kéo gần, đã gây số sai 47 cm). Camera thấp hơn LiDAR 4 cm (z 0.1401).
**Nghiệm thu còn lại:** sai số 3D ở 1.5–2 m (robot trên sàn, thùng trước tường đặc); mặt bàn hiện trong local costmap; tạo map 1 phòng
và lưu `map3d.bt` (`ros2 run octomap_server octomap_saver_node --ros-args -p octomap_path:=map3d.bt`)
+ `ros2 run nav2_map_server map_saver_cli -t /map_3d_obstacles -f <tên>_3d`.

---

## 10. BẢNG CHỌN MODEL AI LOCAL (để bạn xem xét, chưa cần quyết bây giờ)

### 10.0 Cập nhật 2026-11-14 — dựa trên số đo thật (`docs/RESOURCE_AUDIT_2026-11-14.md`)

Lúc nặng nhất (app + overlay + Nav2): laptop CPU 24 %/20 luồng, WSL còn ~4.8 GB RAM, **VRAM còn ~4.6 GB**;
Pi chỉ dùng 0.5/7.8 GB. AI chạy trên laptop nên **không thêm tải Wi-Fi/tunnel**: lệnh NL là JSON vài trăm byte,
câu hỏi "thấy gì" chỉ lấy 1 ảnh `/snapshot` (~40 KB) qua HTTP, không qua DDS.

Từ 03/2026 đã có **Qwen3.5 small** (0.8B/2B/4B/9B, đa phương thức sẵn, gọi tool tốt) — thay Qwen2.5 ở bảng dưới:

| Vai trò | Khuyến nghị mới | Bộ nhớ ~ | Chạy ở |
|---|---|---|---|
| LLM hiểu lệnh **và** trả lời "trước mặt có gì" | **Qwen3.5-4B** Q4_K_M, `num_ctx` 4096 (một model thay cả LLM + VLM) | ~3.4 GB VRAM | GPU |
| Dự phòng nhẹ | Qwen3.5-2B Q4 | ~2 GB VRAM | GPU |
| ASR tiếng Việt | PhoWhisper-small hoặc faster-whisper small, int8, 4 luồng | ~0.5 GB RAM | **CPU** (để dành VRAM) |
| VAD + từ khoá "dừng" | Silero VAD + fast-path từ khoá (ADR-005) | nhỏ | CPU |
| TTS | Piper `vi_VN` | nhỏ | CPU |

Tổng VRAM thường trực ~3.5–3.8 GB < 4.6 GB còn trống (chừa ~0.8 GB cho RViz/Windows). Không chọn 9B
(~6.6 GB, vượt VRAM ⇒ tràn sang CPU/RAM ⇒ đơ).

Chống đơ: (1) toàn bộ layer trên GPU (`ollama ps` phải báo 100 % GPU); (2) `OLLAMA_NUM_PARALLEL=1`,
`OLLAMA_MAX_LOADED_MODELS=1`; (3) node AI là process riêng, gọi Ollama bất đồng bộ, không chung executor với
dashboard/controller; (4) `.wslconfig` `memory=12GB`; (5) chạy `tools/measure_resources.py` kịch bản S5 = S4 + AI
để xác nhận. Lưu ý: hỗ trợ ảnh (vision) của Qwen3.5 trên Ollama cần kiểm tra lại khi cài; nếu chưa chạy được
thì dùng llama.cpp server, hoặc tạm trả lời "thấy gì" bằng `/scene` (YOLO + LiDAR) của Phase 3.
Chốt model bằng benchmark 30 câu tiếng Việt (§10.4): so Qwen3.5-4B, Qwen3.5-2B và một model nhỏ của Gemma.
Bảng 10.1–10.3 bên dưới giữ để tham khảo lịch sử (lập 2026-11-10).

VRAM thực tế: 6 GB, Windows đang chiếm ~1 GB ⇒ còn **~5 GB**. WSL RAM 7.6 GB (có thể nâng lên 12 GB trong `.wslconfig`).

### 10.1 Ba bộ cấu hình

| Vai trò | **A. Siêu nhẹ** (ưu tiên tốc độ) | **B. Cân bằng ⭐ khuyến nghị** | **C. Chất lượng cao** (sát trần VRAM) |
|---|---|---|---|
| VAD | Silero VAD | Silero VAD | Silero VAD |
| ASR tiếng Việt | faster-whisper `base` int8 | faster-whisper `small` int8 **hoặc PhoWhisper-small** | faster-whisper `medium` int8 hoặc PhoWhisper-medium |
| LLM hiểu lệnh | Qwen2.5-**1.5B**-Instruct Q4 | Qwen2.5-**3B**-Instruct Q4_K_M | Qwen2.5-**7B**-Instruct Q4 (rất sát 5 GB) |
| Detector | YOLO11**n** 416 | YOLO11**s** 640 | YOLO11**m** 640 |
| VLM (chỉ khi hỏi) | không dùng | SmolVLM2-2.2B (4-bit) hoặc Qwen2.5-VL-3B nạp theo nhu cầu | Qwen2.5-VL-3B nạp thường trực |
| TTS | Piper `vi_VN` | Piper `vi_VN` | Piper `vi_VN` (hoặc model giọng tốt hơn) |
| **VRAM thường trực** | ~1.5 GB | **~3.3 GB** | ~5.0 GB (dễ xung đột Windows) |
| **Độ trễ 1 câu lệnh** | 0.4–0.7 s | **0.9–1.5 s** | 1.5–2.5 s |
| **Hiểu câu phức tạp** | kém | tốt | rất tốt |
| **Rủi ro** | hiểu sai câu dài | thấp | cao (VRAM) |

### 10.2 Vì sao bộ B là điểm cân bằng
- **Qwen2.5-3B-Instruct Q4**: tiếng Việt khá, hiểu lệnh không gian ("đi ngang sang trái 1 mét", "tới bàn ăn rồi quay lại"), 25–40 tok/s trên 4050 ⇒ phản hồi ~1 s. Hỗ trợ JSON schema/grammar tốt.
- **faster-whisper small**: 0.2–0.4 s cho 3 s audio; tiếng Việt đủ tốt cho câu lệnh ngắn. **PhoWhisper-small** (VinAI) là lựa chọn thay thế nếu WER tiếng Việt chưa đạt — cùng kiến trúc Whisper nên thay được ngay.
- **SmolVLM2-2.2B** chỉ nạp khi hỏi cảnh vật ⇒ không chiếm VRAM thường trực.
- **Piper vi_VN**: chạy CPU, nhanh hơn realtime, không cần GPU.

### 10.3 Nếu muốn "AI nhẹ" đúng nghĩa (chạy được cả trên CPU)
- LLM: Qwen2.5-**1.5B** Q4 với llama.cpp, 20 threads ⇒ ~10–15 tok/s (vẫn dùng được cho lệnh ngắn).
- ASR: whisper.cpp `small` int8 ⇒ ~1 s.
- Không dùng VLM, thay bằng mô tả cảnh từ fusion LiDAR + YOLO (Phase 3) ⇒ vẫn trả lời được "trước mặt có gì, cách bao xa".
> Đây là **phương án dự phòng khi không có laptop**: mọi thứ vẫn chạy trên CPU, chỉ chậm hơn.

### 10.4 Cách chọn cuối cùng (đề xuất làm sau)
1. Viết bộ **30 câu lệnh tiếng Việt thật** của bạn (cách bạn sẽ nói với robot).
2. Script benchmark: mỗi model → đo (a) % intent đúng, (b) độ trễ trung bình, (c) VRAM đỉnh.
3. Chọn theo bảng điểm: ưu tiên (a) rồi (b).
> Tôi có thể viết sẵn script benchmark này khi bạn muốn.

### 10.5 Lưu ý giấy phép
- Qwen2.5: Apache-2.0 · Whisper/PhoWhisper: MIT · Piper: MIT · SmolVLM2: Apache-2.0.
- **Ultralytics YOLO: AGPL-3.0** — với đồ án học tập thì ổn, nhưng nếu sau này thương mại hoá phải thay (RT-DETR, NanoDet, hoặc mua license).

### 10.6 Runtime đề xuất
- **Ollama** cho LLM/VLM: dễ quản lý model, hỗ trợ JSON schema, cài trong WSL dùng GPU qua `/dev/dxg` (đã có sẵn).
- **faster-whisper** (Python) + **piper** (CLI/Python) chạy trong node ROS.
- `.wslconfig`: `memory=12GB`, `swap=4GB` để có chỗ cho LLM + Nav2 + RViz cùng lúc.

---

## 11. Mức can thiệp code — 3 lựa chọn

### A. Sidecar (khuyến nghị) — *thêm, không sửa*
Code mới nằm trong package riêng `src/mecanum_ai/`. Repo cũ chỉ chạm 4 chỗ, **mặc định tắt**:

| Chỗ chạm | Nội dung | Nếu không bật |
|---|---|---|
| `config/robot.yaml` | thêm section `ai:` / `perception:` | không ảnh hưởng |
| `laptop_controller.py` | thêm mode `NL` + nhận `/cmd_vel_nl` (~30 dòng, mô phỏng cơ chế MIT) | robot chạy y hệt hiện tại |
| `qos.py` | thêm 1 QoS profile | không ảnh hưởng |
| `setup.py` | thêm entry point | không ảnh hưởng |

Pi: **0 file sửa** (chỉ thêm 1 systemd unit ustreamer).
✅ AI/camera crash không làm robot đơ · bỏ package là về nguyên trạng · an toàn cho buổi demo.

### B. Sửa trực tiếp
Viết lại `camera_node.py`, đổi `qos.py`, gộp AI vào dashboard.
✅ gọn lâu dài · ❌ đụng vào phần an toàn đã hiệu chuẩn, rủi ro làm robot dừng giữa lúc chạy.

### C. Chỉ hướng dẫn
Tôi đưa checklist + code mẫu, bạn tự paste.
✅ bạn kiểm soát 100 % · ❌ chậm.

> **Khuyến nghị: A.** Với dự án đã tinh chỉnh PID/trim/motion-guard/watchdog, giữ nguyên trạng robot là ưu tiên.

---

## 12. Nghiệm thu tổng thể & soak test

| Bài test | Thời lượng | Điều kiện đạt |
|---|---|---|
| Camera stream | 30 phút | ≥ 8 fps, 0 stall > 1 s, Pi CPU < 15 % |
| Telemetry khi có video | 30 phút | age p99 < 300 ms, 0 lần > 1 s |
| Băng thông | 10 phút | Pi TX < 3 Mbps, DDS < 100 KB/s |
| Điều khiển tay khi có video | 10 phút | phản hồi < 150 ms, không mất lệnh |
| **Soak tổng** (video + LiDAR + AI + Nav2) | **8 giờ** | RSS gateway tăng < 5 %, không restart container, `get_throttled=0x0`, nhiệt < 75 °C, 0 kẹt tf |
| NL | 30 câu | ≥ 90 % đúng intent, "dừng" < 1 s (100 %) |

---

## 13. Rủi ro & giảm thiểu

### Ghi nhận timestamp/TF mới nhất (2026-11-10)

- `imu_timestamp_sync` đóng dấu bản sao IMU theo giờ nhận laptop. Hiệu `laptop_now - source_stamp`
  gồm độ lệch clock giữa hai host **và** trễ truyền/lịch callback; không dùng riêng nó để kết luận
  đồng hồ Pi lệch. Dùng trạng thái NTP để kiểm tra clock, còn delta lớn lúc callback là chỉ báo
  độ tuổi mẫu end-to-end.
- Log gần nhất: Pi NTP offset khoảng +0,838 ms, IMU đầu tiên −1 ms; một delta +104 ms xuất hiện
  sau đó. Cần quan sát tính lặp lại trước khi sửa NTP hoặc DDS.
- RViz ghi một lần TF extrapolation 49,9 ms, xấp xỉ chu kỳ EKF 20 Hz **lúc đó** (từ 2026-11-25
  01:15 EKF đã hạ 10 Hz sau log `Failed to meet update rate` 50–78 ms; `/scan/visual` vẫn giữ nguyên). Bản `/scan/visual` được
  backdate 200 ms để tăng dư địa TF; `/scan/local` dùng cho SLAM/Nav2 giữ timestamp kiểm tra chính xác.

| Rủi ro | Xác suất | Giảm thiểu |
|---|---|---|
| Nguồn USB hub không đủ cho camera + LiDAR | **cao** (nghi phạm số 1 hiện tại) | hub có nguồn ngoài, cắm thẳng cổng Pi, đo 5V rail |
| 2.4 GHz dùng chung, jitter cao | cao | bật hotspot **5 GHz** |
| Camera Jieli lỗi firmware ở 640×480 | trung bình | `uvcvideo quirks=0x80`, hạ 320×240, đổi camera UVC khác |
| Lệch giờ làm hỏng fusion/TF | **cao nếu bỏ qua** | chrony (Phase 0) |
| Thẻ 64 GB bị mòn/đầy do log | trung bình | log rotate, tmpfs, prune Docker |
| VRAM 6 GB bị Windows chiếm | trung bình | bộ model B, VLM nạp theo nhu cầu |
| AI hiểu sai lệnh | trung bình | JSON schema + fast-path "dừng" + mode NL chỉ khi cấp quyền |

---

## 14. Checklist hành động ngay (ngày 1)

**Trên Pi**
1. `ffmpeg` test camera MJPG + YUYV → xác định có ra frame không.
2. Nếu không: đổi cổng/hub có nguồn/cáp → test lại.
3. `vcgencmd get_throttled`, `dmesg | grep -i over-current`.
4. `sudo apt install -y ustreamer` và chạy thử.
5. `chronyc tracking` sau khi cấu hình NTP.
6. `docker image prune -a -f`, `systemctl disable --now mecanum-web-teleop`.

**Trên laptop**
7. Kiểm tra Pi SSH vẫn đi `tun0`, còn camera snapshot đi qua Windows portproxy
   (`eth0` phía WSL); MJPEG không được đi `tun0`.
8. Bật hotspot **5 GHz**, kiểm tra lại `iwconfig`/`nmcli` trên Pi.
9. `ffplay http://192.168.137.67:8080/stream` → xem 30 phút.

**Đo**
10. `grep wlan0 /proc/net/dev` trên Pi, `ros2 topic bw` trên laptop → ghi lại số.
11. Xác nhận telemetry ESP32 vẫn < 300 ms khi video đang chạy.

> Khi 11 bước trên đạt, ta mới bắt đầu Phase 3 (fusion) và Phase 4 (AI). **Không cần chọn model AI ngay.**

---

## 15. Bổ sung 2026-11-22 — costmap sát Ảnh 1 mà vẫn giữ NAT

- Giữ nguyên NAT baseline, tạm bỏ Mirror: ảnh vẫn đi HTTP thẳng qua `:8080`, DDS/telemetry qua `tun0`.
- LUT byte 0..255 thống nhất cho preview: `0` xám sáng, `1..252` dải `1 + 97*(c-1)/251` xanh→đỏ,
  `253` cyan, `254` magenta, `255` nền tối. Hàm cloud/mesh cũ nhận level 0..100 nên giữ riêng
  `costmap_cost_rgb()` để không phá RViz; hàm mới `costmap_byte_rgb()` là nguồn duy nhất của preview.
- Inflation Nav2 dùng EDT Euclid: `d ≤ inscribed ⇒ 253`, else `252·exp(−k(d−inscribed))` tới `inflation_radius`.
  Bộ chốt sau 3/12 vòng: `inscribed 0.140 m` (giữ footprint vật lý 0.36×0.28 m), `inflation 0.350 m`,
  `scaling 23.03` (gần `ln(252/2)/(0.35−0.14) = 23.03`). Ghi vào global/local/MPPI, có `.bak`.
- Làm sạch: lỗ/khe mảnh trong vật đặc lấp theo component (không lấp phòng/hành lang), mảnh vụn cách
  `< 2×inscribed` được nối, tường biên nắn Douglas–Peucker ε 1.5–3 px + snap 0/45/90° + Bresenham 2–3 ô.
  Guardrail hành lang không cho hẹp thêm > 0.05 m; preview và Nav2 cùng dùng grid đã làm sạch.
- Script headless `tools/nav2_costmap_iterate.py` đo a–f bằng OpenCV/run-length trên palette lấy mẫu từ
  `reference/costmap_target_2026-11-16.png`, xuất `debug_out/iter_N_{map,costmap,compare}.png` + metrics.
  Không dùng nhận diện ảnh trực tiếp; sai lệch được báo bằng số thay vì “nhìn bằng mắt”.

---

## 16. Bổ sung 2026-11-23 — IMU-aided perception fusion (ADR-058)

- **Không hiệu chuẩn lại camera–LiDAR.** Dùng nguyên `camera_intrinsics.yaml`, `camera_lidar_extrinsics.yaml`
  và TF `imu_link` trong URDF; chỉ thêm bước bù chuyển động ở tầng perception.
- **Deskew LiDAR** (`laptop_controller`, `scan_deskew_enabled=true` (ADR-059)): gyro Z từ `/imu/data` +
  body twist `/odom`, đưa từng tia về thời điểm tia đầu rồi re-bin về đúng lưới góc cũ. Nếu IMU cũ,
  scan thiếu tia, hoặc yaw/translation vượt ngưỡng ⇒ dùng scan gốc. Safety sector/watchdog vẫn dùng range thô.
- **Level cloud camera** (`depth_3d`, `leveling.enabled=true` (ADR-059)): bỏ roll/pitch bằng orientation
  `/imu/data` (Madgwick), giữ yaw; TF tĩnh `base_link←imu_link`. Thiếu IMU/TF, quaternion xấu, hoặc
  nghiêng quá ngưỡng ⇒ trả cloud gốc.
- **Weight camera/YOLO** (`map_change`, `imu_weighting_enabled=true` (ADR-059)): `motion_quality` từ gyro,
  tốc độ `/odom`, tuổi IMU; chỉ giảm trọng số camera/YOLO (`min_camera_scale=0.25`), **không** giảm LiDAR.
- **Madgwick:** orientation level là output `/imu/data`; gyro deskew là `angular_velocity` filter
  chuyển tiếp từ IMU thô. `use_mag=False` ⇒ yaw không tuyệt đối; không dùng yaw làm heading toàn cục.
- **Thứ tự nghiệm thu:** bật từng lớp, đo tường thẳng khi quay tại chỗ → mặt sàn/vật thấp → 2 vật cản
  trước mặt với camera+YOLO. S5 (AI pose smoother) và S6 (dashboard chi tiết) chỉ làm sau khi có số đo
  chứng minh `/amcl_pose` jitter hoặc cần hiển thị.

### 16.1 Nhận diện fusion đang hoạt động (script kiểm tra nhanh)

Fusion **không tạo topic/TF mới**; nó chỉ đổi nội dung `/scan/local`, `/camera/points_3d` và trọng số
bên trong `map_change`. Có thể chạy script chỉ-đọc sau khi đã mở stack (không đổi config, không restart node):

```bash
~/imu_fusion_check.sh
```

Script đúng env ROS (`ROS_DOMAIN_ID=17`, Discovery Server `10.200.0.1:11812`, `ROS_SUPER_CLIENT=TRUE`),
đọc 3 status với QoS phù hợp (`BEST_EFFORT` cho gateway/depth, `RELIABLE` cho `/perception/path_status`),
rồi in bảng: `scan_deskew_applied/reason/yaw_span/valid_ratio`, `leveled/level_reason/roll/pitch`,
`imu_weighting/motion_quality/camera_scale/localized`. Dấu hiệu fusion **đang có tác dụng**:

| Lớp | Dấu hiệu |
|---|---|
| LiDAR | `scan_deskew_applied=true`, `reason=ok`, `yaw_span>0`, `valid_ratio>=0.85` |
| Camera | `leveled=true`, `reason=ok`, roll/pitch đổi theo nghiêng |
| Weighting | `imu_weighting=true`, `motion_quality<1`, `camera_scale→0.25` (cần `localized=true`) |

Khi leveling đã bật nhưng `depth_3d` chưa xử lý cloud đầu tiên, status là `leveled=false`,
`level_reason=waiting`; `disabled` chỉ xuất hiện khi `leveling.enabled=false`. Nhãn này được chỉnh
2026-11-23 00:50 để tránh nhầm cờ tắt lúc mới khởi động.

Lưu ý quan trọng đã đo 2026-11-23: gyro ICM-20948 vẫn tốt, nhưng driver tự hiệu chuẩn bias
(`bias_adapt_rate=0.002`, `stationary_gyro_dps=0.35 deg/s`) hấp thụ chuyển động xoay chậm. Vì vậy muốn
thấy dấu hiệu ở bảng trên khi xoay tay cần tốc độ `>0.08 rad/s` (~4.6 deg/s), hoặc tạm đặt
`ros2 param set /icm20948 bias_adapt_rate 0.0` rồi trả lại sau khi đo. Script cũng phân biệt 3 trường hợp:
chưa bật flag, đã bật nhưng chưa có tín hiệu hoạt động, và stack chưa chạy.

---

*Hết kế hoạch. File này chỉ để đọc — phần mục 15–16 là bổ sung đã áp dụng 2026-11-22/23.*
