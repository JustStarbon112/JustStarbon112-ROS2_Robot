# CHẨN ĐOÁN CAMERA — `/dev/video0` (Jieli 4c4a:4a55)

> Kết quả đo trực tiếp trên Pi, 2026-11-10 15:20–16:05 (+07).
> Kết luận ngắn: **camera trả frame rỗng ở tầng thiết bị**, không phải nghẽn USB,
> không phải driver, không phải DDS. Cần thao tác vật lý để xác nhận.

---

## 1. Kết luận

| Giả thuyết | Kết quả | Bằng chứng |
|---|---|---|
| Nghẽn băng thông DDS/tunnel | ❌ loại | Lỗi còn nguyên khi stream trực tiếp bằng `v4l2-ctl`, không qua ROS |
| Driver/format sai | ❌ loại | Mở được, `v4l2-ctl --all` OK, 6 độ phân giải × 2 pixel format đều thử |
| Autosuspend USB | ❌ loại | Đặt `power/control=on` cho cả hub và camera → vẫn 0 byte |
| Giao diện audio lỗi gây nhiễu | ❌ loại | Unbind `snd-usb-audio` khỏi `1-1.4:1.2/.3` → vẫn 0 byte |
| Trạng thái USB kẹt | ❌ loại | Ép enumerate lại (`authorized 0→1`) → vẫn 0 byte |
| **Camera không xuất dữ liệu** | ✅ còn lại | Trên dây USB chỉ có header UVC 12 byte, payload = 0 |

## 2. Bằng chứng chính (usbmon)

Bắt lưu lượng thật của endpoint video (isoc-IN `ep 0x84`) trong lúc stream 640×480 MJPG:

```
S Zi:1:007:4 -115:1:0 32 -18:0:3069 -18:3069:3069 ... 98208 <
C Zi:1:007:4 0:1:12640:0 32 0:0:12 0:3069:12 0:6138:0 0:9207:0 0:12276:0 98208 =
  0c820000 00000000 00002806 00000000 ...
```

- URB yêu cầu 5 gói × 3069 byte (~15 KB/URB, ~250 URB/s ≈ 24 Mbit/s).
- Hoàn thành: gói đầu trả **12 byte** = `0c` (bUVCHeaderLength) + `82` (EOH|EOF),
  các gói sau **0 byte**. Đây là header UVC "hết frame" nhưng **không có ảnh**.
- Tổng trên dây trong 8 s: **0 byte payload**, không có lỗi `xhci`, không mất gói.

Nếu là nghẽn băng thông, ta sẽ thấy gói bị **hủy/ngắn** hoặc `VIDIOC_STREAMON` lỗi
`ENOSPC`. Ở đây thiết bị nhận URB rồi trả header rỗng → phía thiết bị.

## 3. Dữ kiện phụ

- `bMaxPower = 400 mA`; camera nằm trên **hub 4 cổng không nguồn** (VIA 2109:3431)
  chung với 2× CP210x (ESP32 + LiDAR) và 1× ST-Link.
- `vcgencmd get_throttled = 0x0`, nhiệt 41 °C → SoC không thiếu điện.
- `dmesg`: `usb 1-1.4: 3:1: cannot get freq at ep 0x82` (audio descriptor hỏng)
  và **một lần USB disconnect** đúng lúc kill tiến trình ffmpeg đang treo.
- YUYV treo vô hạn khi stream (không có frame nào về), MJPG trả frame rỗng.
- Chỉ có **một** alternate setting cho video: `mps=0x13ff` (high-bandwidth isoc),
  không có alt dự phòng để hạ băng thông.

## 4. Việc cần làm (vật lý — user)

Thứ tự ưu tiên, mỗi bước thử ~2 phút:

1. **Cắm camera trực tiếp vào cổng USB xanh (USB3) của Pi**, bỏ hub.
   Rồi chạy trên laptop:
   ```bash
   python3 /tmp/opencode/pi.py "v4l2-ctl -d /dev/video0 --set-fmt-video=width=640,height=480,pixelformat=MJPG; rm -f /tmp/a.raw; timeout -k 3 10 v4l2-ctl -d /dev/video0 --stream-mmap --stream-count=10 --stream-to=/tmp/a.raw; ls -l /tmp/a.raw"
   ```
2. Nếu vẫn 0 byte: **cắm camera vào laptop Windows**, mở app Camera.
   - Có hình → lỗi ở Pi/hub (quay lại bước 1 + hub có nguồn).
   - Không có hình → **camera hỏng**, thay camera khác.
3. Thử **hub có nguồn ngoài 5V/2A** cho camera + LiDAR + ESP32.

## 5. Sau khi camera ra frame

Chỉ khi đó mới làm Phase 1 (media plane):
`ustreamer --device=/dev/video0 --format=JPEG --resolution=640x480 --desired-fps=10 --encoder=NOOP --port=8080`
chạy bằng systemd `mecanum-media.service`, xem `docs/PLAN_CAMERA_LIDAR_AI.md` mục Phase 1.

**Không** bật lại `camera_node` của ROS — nó publish ảnh qua DDS (RELIABLE) và sẽ
làm nghẽn telemetry như cũ.

---

## 6. Loi portproxy 2026-11-22 (khong phai camera vat ly)

Chay PowerShell admin van bao `Unexpected token 'á»‹nh'` tai dong 24 cua
`tools/windows/install_camera_portproxy.ps1`. Nguyen nhan: file UTF-8 khong BOM,
PowerShell 5.1 doc nhu ANSI, byte `0x91` cua `đ` tro thanh dau nhay `‘` va ket thuc
chuoi `throw 'Khong xac dinh...'` som. Parser dung truoc khi goi netsh.

Da sua: toan bo script ve ASCII, co test `test_windows_installer_is_ascii_only`.
Sau khi chay lai installer voi quyen admin, verify:

```
netsh interface portproxy show v4tov4
curl http://172.30.64.1:8080/snapshot
curl http://127.0.0.1:8090/state
```

Ky vong: rule listen `172.30.64.1:8080 -> 192.168.137.67:8080`, snapshot HTTP 200,
`/state` co `upstream_connected: true` va `frame_age_s < 2`.
