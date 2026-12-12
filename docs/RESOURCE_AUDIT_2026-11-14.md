# Đo tài nguyên toàn hệ — 2026-11-14 (Claude)

Công cụ: `tools/measure_resources.py` (chỉ đọc; mỗi kịch bản 180 s, mẫu mỗi 2 s, ping tun0 mỗi 0.2 s).
Dữ liệu thô: `logs/resources/20261114_*/` (không commit). Robot kê trên giá suốt lúc đo.

Phần cứng lúc đo: Pi 4 Model B 8 GB (7820 MB khả dụng cho OS), Wi-Fi 5 GHz 433 Mbit/s, -54 dBm.
Laptop: WSL 7.6 GB RAM, 20 luồng CPU, RTX 4050 6 GB.

## 1. Kết quả theo kịch bản

| Chỉ số (TB / đỉnh) | S0 gateway | S1 app.py | S2 + overlay | S3 + SLAM | S4 Nav2 + goal |
|---|---|---|---|---|---|
| **Pi RAM đã dùng** | 447 / 461 MB | 466 / 476 | 461 / 470 | 461 / 473 | **471 / 503 MB** |
| Pi RAM còn trống | 7374 MB | 7355 | 7360 | 7359 | 7317 (min) |
| Pi container gateway (RSS) | 294 MB | 305 | 305 | 305 | 309 |
| Pi CPU (4 nhân) | 6.9 % | 13.8 % | 13.9 % | 13.9 % | **18.9 % (đỉnh 36 %)** |
| Pi nhiệt độ max | 43.8 °C | 45.7 | 45.2 | 45.7 | 46.2 |
| Pi Wi-Fi TX (video + DDS) | 0.08 Mbps | 1.56 | 1.71 | 1.75 | **1.87 Mbps** |
| DDS qua tun0 (RX+TX) | 8.5 KB/s | 88.7 | 88.7 | 88.6 | **113.9 KB/s** |
| Camera fps | 8.5 | 8.5 | 8.6 | 8.6 | 8.5 |
| RTT tun0 TB / p95 / max | 23.5 / 45.7 / 242 ms | 27.5 / 60.2 / 100 | 28.5 / 64.7 / 97 | 24.3 / 57.9 / 114 | 13.7 / 36.0 / 64 |
| WSL RAM đã dùng* | 1479 MB | 2547 | 2451 | 2498 | **2847 MB** |
| WSL CPU (20 luồng) | 0.6 % | 9.0 % | 15.5 % | 11.3 % | **24.2 %** |
| GPU VRAM (Windows + WSL) | 1584 MB | 1719 | 1480 | 1501 | 1519 |

\* WSL RAM gồm ~0.8–1.1 GB của Claude Code đang chạy đo; khi dùng bình thường thấp hơn chừng đó.

Process nặng nhất (S4): Pi — `hardware_bridge` 30 % một nhân, 56 MB; laptop — `rviz2` 2.3 nhân, 518 MB;
Nav2 (cộng các server) 0.74 nhân, 445 MB; dashboard 0.43 nhân, 187–283 MB; `laptop_controller` 0.26 nhân.

## 2. Băng thông DDS theo topic (đo khi S4 đang chạy, `ros2 topic bw` 15 s)

| Topic | Chiều | KB/s |
|---|---|---|
| `/scan` | Pi → laptop | 20.8 |
| `/robot/bridge/esp32/rx` | Pi → laptop (2 subscriber: controller + dashboard ⇒ gửi 2 bản) | 10.9 × 2 |
| `/imu/data_raw` | Pi → laptop | 8.2 |
| `/robot/hardware/status` | Pi → laptop | 3.0 |
| `/robot/bridge/stm32/tx` / `esp32/tx` | laptop → Pi | 2.6 / 1.4 |
| `/robot/bridge/stm32/rx` | Pi → laptop | 1.2 |
| `/scan_full` | **chỉ trong Pi** (subscriber duy nhất là `scan_throttle`) | 0 qua tunnel |

Phần còn lại tới ~90–114 KB/s là header UDP/RTPS, heartbeat/ACKNACK của topic RELIABLE và discovery.

## 3. Kết luận

1. **RAM Pi không phải vấn đề**: đỉnh 503 MB / 7820 MB (6 %). Còn > 7 GB trống.
2. **Wi-Fi không nghẽn**: Pi phát tối đa 1.9 Mbps trên link 433 Mbit/s (< 1 %).
3. **DDS qua tunnel vượt nhẹ mục tiêu 100 KB/s khi chạy Nav2 (114 KB/s)**. Con số này vẫn rất nhỏ so với
   link; nó chỉ cho thấy cần giữ không thêm topic nặng qua tunnel (ảnh, point cloud, map lớn).
4. **Điểm yếu thật là độ trễ dao động của tunnel**: RTT TB ~25 ms, p95 36–65 ms, đỉnh tới 242 ms ngay cả
   khi tải thấp (S0) ⇒ nguyên nhân không phải băng thông. Pi đang bật **Wi-Fi power save** (`Power save: on`),
   cộng với TCP-in-TCP của SSH TUN — hai nguồn jitter chính.
5. **Nguồn điện Pi**: kernel ghi `Undervoltage detected!` lúc 02:41 và 14:31 (lúc `app.py` khởi động và
   controller tự bật PID bánh). `get_throttled=0x50000` = đã từng sụt áp + hạ xung. Đây là rủi ro "đơ"
   lớn hơn băng thông: sụt áp có thể làm reset USB (ESP32/LiDAR/camera).
6. **Laptop còn dư nhiều**: lúc nặng nhất (S4) CPU 24 % (≈ 15 luồng rảnh), WSL còn ~4.8 GB RAM
   (~5.8 GB nếu không có Claude Code), VRAM còn ~4.6 GB. RViz là tiến trình tốn CPU nhất.

## 4. Đề xuất (CHƯA áp dụng — cần người dùng đồng ý)

| Việc | Lệnh / file | Lợi ích |
|---|---|---|
| Tắt Wi-Fi power save trên Pi | `sudo nmcli con mod <profile> 802-11-wireless.powersave 2` + `sudo iw dev wlan0 set power_save off` | Giảm đỉnh RTT tunnel |
| Kiểm tra nguồn Pi | Nguồn 5.1 V 3 A chính hãng, cáp ngắn; **không chung nguồn motor**; hoặc buck 5 V ≥ 5 A riêng | Hết sụt áp/hạ xung |
| Giới hạn log container | `--log-opt max-size=10m --log-opt max-file=3` trong `pi/run_gateway.sh` | Không đầy thẻ nhớ khi chạy lâu |
| (tuỳ) Dashboard dùng chung dữ liệu ESP32 của controller | gộp subscriber | −11 KB/s DDS |

`--memory=3g` cho container **không cần thiết** (container chỉ ~310 MB) và Pi đang boot với
`cgroup_disable=memory` nên giới hạn này cũng không có tác dụng.

## 5. Chạy lại phép đo

```bash
python3 tools/measure_resources.py --scenario S0_gateway --duration 180
# bật app.py / overlay / SLAM / Nav2 rồi chạy tiếp với --scenario S1_app, S2_overlay, ...
```

## 6. Sau khi tắt Wi-Fi power save (2026-11-14 15:25)

Người dùng đã tắt power save (`Power save: off`, NM `preconfigured` powersave = `disable`, bền qua reboot).

| Đo (app.py tắt) | RTT TB | p95 | max |
|---|---|---|---|
| S0 trước (power save bật), ping tun0 0.2 s × 180 s | 23.5 ms | 45.7 | 242 |
| S0 sau (power save tắt), ping tun0 0.2 s × 180 s | 22.5 ms | 56.7 | 114 |
| Windows → Pi **thẳng qua Wi-Fi** (không qua tunnel), 30 ping × 1 s | 5 ms | — | 54 |

Kết luận: tắt power save chỉ giảm đỉnh (242 → 114 ms), không đổi mức trung bình. Phần lớn độ trễ
(~20 ms trung bình, trung vị tun0 ~25 ms so với Wi-Fi thẳng ~3 ms) đến từ **lớp tunnel** (SSH TUN
TCP-in-TCP qua NAT của WSL2), không phải sóng Wi-Fi. Muốn giảm tiếp phải đổi kiến trúc tunnel
(vd. WSL mirrored networking hoặc tunnel UDP như WireGuard) — cần ADR mới, chưa làm.
Mức hiện tại vẫn đủ cho điều khiển (watchdog/stale-check đã có) và không ảnh hưởng tới AI chạy trên laptop.
Lưu ý: từ WSL, route tới `192.168.137.67` cũng đi qua `tun0`; muốn đo Wi-Fi thẳng phải ping từ Windows.
