# CHECKPOINT — Chẩn đoán & Kế hoạch Fix ESP32 Offline

## Cập nhật đã triển khai 2026-10-31

- So sánh thực tế cho thấy source `hardware_bridge.py` trong workspace Pi khác
  workspace laptop; Pi đang dùng bản cũ, gửi lệnh cấu hình ngay sau khi mở UART.
- `/dev/robot_esp32` trên Pi ánh xạ tới CP2102 serial `0001` (`/dev/ttyUSB1`),
  và thiết bị đã được gắn đúng vào container. Firmware trên Pi trùng hash với
  `ESP32_IO_BRIDGE_V4.ino` hiện tại, baud gateway/firmware là 921600.
- Đã đồng bộ `hardware_bridge.py` và `qos.py` lên Pi, build image và tạo lại
  gateway một lần. Không flash firmware.
- Xác minh ROS ngay sau khởi động: `esp32_connected=true`, `esp32_port_open=true`,
  `esp32_age_s=0.001`, `esp32_uart_age_s=0.001`, `esp32_fw=IO_BRIDGE_V4_RT`;
  `stm32_connected=true`, `stm32_age_s≈0.221`. Không còn cảnh báo telemetry ESP32
  trong log mới sau triển khai.
- Đây là trạng thái đo tại thời điểm triển khai; gateway đã được sửa để đợi boot
  nhưng không thể bảo đảm bo mạch/cáp không gặp lỗi vật lý hoặc mất nguồn về sau.
  Nếu tái diễn, đọc status và log trước khi reset gateway.

### Tái diễn cùng ngày — ESP32 lại OFFLINE

- Kiểm tra sau đó cho thấy gateway/container vẫn chạy, `/dev/robot_esp32` vẫn
  trỏ CP2102 serial `0001` (`ttyUSB1`), baud cấu hình trong container 921600;
  chỉ `hardware_bridge` sở hữu luồng UART theo danh sách tiến trình.
- `/robot/hardware/status` hiện trả `esp32_connected=false`,
  `esp32_port_open=true`, `esp32_age_s=null`, `esp32_fw=null`, nhưng
  `esp32_uart_age_s` dao động khoảng 0.02–0.08 s. STM32 vẫn online.
- Log không có lỗi mở cổng; bridge đã khởi tạo và gửi GETCFG nhưng không nhận
  JSON frame có `src=esp32`. Điều này khác lỗi DDS/UI: Pi có dữ liệu UART nhưng
  parser không nhận được telemetry ESP32 hợp lệ.
- Vì vậy chờ boot đã sửa race lúc mở cổng nhưng **chưa xử lý hết lỗi tái diễn**.
  Cần lấy mẫu byte/dòng UART thô trong lần chẩn đoán tiếp theo để phân biệt baud
  firmware thực tế không khớp (source nói 921600 nhưng binary đang nạp chưa được
  xác nhận) với ESP32 reset/hỏng nội dung phát. Không khẳng định đã fix dứt điểm.
- Chưa reset gateway/MCU trong lượt kiểm tra này.

### Tự dò baud và tự phục hồi — đã triển khai, xác minh 2026-10-31

- Bridge thử các baud `921600`, `115200`, `460800`, `230400` khi không nhận
  telemetry hợp lệ; chỉ khóa baud sau khi nhận frame JSON `src=esp32`.
- Nếu telemetry mất liên tục trên 8 giây sau boot, bridge gửi `STOP` cho STM32,
  rồi mở lại riêng UART ESP32; giới hạn hồi phục 30 giây/lần. Khi chưa nhận frame
  nào, timeout tính từ lúc mở cổng, tránh coi `age=inf` là lỗi ngay lúc boot.
- Pi đã build/restart gateway bằng bản đã sửa. ESP32 xác nhận ở `921600` baud,
  firmware `IO_BRIDGE_V4_RT`, connected=true, age ~20 ms; STM32 connected=true.
  Hai lần đọc cách nhau 20 giây đều online; `esp32_uart_recovery_count=0`, không
  có cảnh báo dò baud hoặc watchdog trong thời gian xác minh.
- Watchdog tự phục hồi phần mềm nếu UART/ESP32 im lặng; không thể khắc phục mất
  nguồn, cáp rời, hỏng board hay firmware khác giao thức.

> **Ảnh chụp lịch sử ngày 2026-10-19.** Không dùng baud, thiết bị `/dev`, firmware,
> trạng thái Pi/container hay hướng fix bên dưới làm cấu hình hiện tại. Source hiện
> đặt `esp32_baud: 921600`, `stm32_baud: 115200`; trạng thái firmware đang nạp phải
> xác minh qua telemetry. Đối chiếu [`PROJECT_STATE_AND_RECOVERY.md`](../PROJECT_STATE_AND_RECOVERY.md)
> và `src/mecanum_robot/config/robot.yaml` trước khi thao tác.

> Cập nhật: 2026-10-19 — Phiên làm việc tạm dừng tại đây để tiếp tục sau.

## TÓM TẮT TRIỆU CHỨNG
- ESP32 (CP2102, serial "0001", ttyUSB0/188:0) hay "mất tín hiệu / offline".
- Đã từng rớt hẳn khỏi bus USB (EIO → biến mất) → replug cáp lại sống.
- Sau khi Pi reboot: cổng mở (`esp32_connected=True`) nhưng **không stream** (age tăng vô hạn).
- Sau khi **restart container** → ESP32 **stream lại bình thường** (age=0.006–0.054s).

## BẰNG CHỨNG QUYẾT ĐỊNH
1. **ESP32硬件 KHỎE** — dò trực tiếp `/dev/robot_esp32` @115200 nhận 25088 byte telemetry, fw `IO_BRIDGE_V4_RT`.
2. **Mở cổng → ESP32 POWER-ON RESET** — test đọc ngay thấy `rst:0x1 (POWERON_RESET), boot:0x13 (SPI_FAST_FLASH_BOOT)`.
3. **ESP32 cần ~0.6s boot** — firmware `setup()` dòng 195: `delay(600); Serial.println("...READY...")`.
4. **A/B test**: ghi lệnh NGAY khi open → mất telemetry (rơi vào bootloader); chờ 0.2–0.5s → OK.
5. **Hệ thống chạy @115200 = "hụt hơi"** — `robot.yaml baud:115200` + firmware flash thật = 115200.
   - `hardware_bridge.py:141-146` tự thừa nhận: *"at 115200 a 520-byte frame blocked the port ~45ms (90% of 50ms period), starving command RX"*.
6. **Nguồn firmware đổi 921600 nhưng CHƯA reflash** — `ESP32_IO_BRIDGE_V4.ino:190 Serial.begin(921600)` nhưng build `.bin`(10-07)=115200.
7. **USB EPIPE (-32)** clusters trên ttyUSB0 (riêng ESP32), lidar sạch 0 lỗi.
8. **Container code Oct-14** (baked, không mount source) — chỉ hỗ trợ single `baud`, CÓ DTR/RTS handling.

## NGUYÊN NHÂN GỐC (tổng hợp)
Hệ thống kẹt ở baud **115200 mong manh** (telemetry ~87% dung lượng) + **race reset khi mở cổng**
(bridge ghi init ngay khi ESP32 còn đang boot) → ESP32 thỉnh thoảng im lặng, bridge **không tự hồi**
→ phải restart container mới sống.

## HƯỚNG FIX (chưa chốt)
- **A. Reflash ESP32 → 921600** (rebuild source + esptool) — rủi ro flash xa.
- **B. Rebuild image Pi** với hardware_bridge mới (hỗ trợ `esp32_baud` riêng).
- **C. robot.yaml** → `esp32_baud:921600`, bỏ `baud:115200`.
- **D. (An toàn nhất, không reflash)** Sửa bridge: **chờ ESP32 boot xong (~0.7s) mới init** + **telemetry watchdog** (nếu im >3s → tự close/reconnect để reset ESP32 & re-init). Giữ 115200.

> A+B+C phải làm cùng lúc否则 lệch baud. D an toàn, không đổi baud, tự hồi — được chọn làm fix chính.

## TRẠNG THÁI HIỆN TẠI — ✅ FIX D ĐÃ ÁP DỤNG & VERIFY THÀNH CÔNC (2026-10-19)
- **Fix D đã cài**: sửa `hardware_bridge.py` (bản Pi) với 2 thay đổi:
  1. `boot_settled(0.7s)` — **chờ ESP32 boot xong** (POWER-ON RESET + setup delay 600ms) mới gửi init → lệnh không bị nuốt trong bootloader.
  2. `check_esp_watchdog()` — nếu ESP32 im lặng >3s sau khi settled+init → **tự close/reconnect** (reset board qua DTR/RTS + re-init) → self-heal, hết "offline vĩnh viễn".
- **Đã rebuild image** `mecanum-robot-humble:local` (chứa code fix) + recreate container.
- **Verify 20s: `STABLE_STREAM_OK`** — age min=0.001 max=0.049s avg=0.025s, **0 lần im**, 0 EPIPE mới, 0 watchdog warning.
- Backup file cũ: `hardware_bridge.py.bak_pre_fixD`.
- Container: **Up**, ESP32 & STM32 connected, streaming ổn định.
- `safety_stop=True` là **bình thường** (mode=0 STOP/idle) — tự tắt khi chuyển MANUAL (bấm mũi tên/tay cầm).

## VIỆC CÒN LẠI (không chặn — optional)
- Test thật trên app.py (Reset pose, SLAM, lái 8 hướng).
- **Căn chỉnh baud 921600** (tùy chọn, dứt điểm): refash ESP32 (esptool CÓ sẵn) + robot.yaml `esp32_baud:921600` + rebuild — để thoát baud 115200 "hụt hơi". Fix D đã làm hệ thống ổn định ở 115200 nên không còn khẩn cấp.

## FILE LIÊN QUAN
- `src/mecanum_robot/mecanum_robot/hardware_bridge.py` (bridge — cần sửa cho fix D)
- `src/mecanum_robot/config/robot.yaml` (baud:115200)
- `firmware/ESP32_IO_BRIDGE_V4/` (source 921600, flash 115200)
- `pi/run_gateway.sh`, `pi/compose.yaml` (container, không mount source)
- `pi/fix_esp32.sh` (script hồi phục đã tạo)
