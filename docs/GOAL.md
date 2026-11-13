# MỤC TIÊU CUỐI CÙNG

> "Hiến pháp" của dự án. Chỉ user được sửa. Mọi agent đọc trước khi code.
> Cập nhật lần cuối: 2026-11-10

---

## 1. Sản phẩm

Robot di động **4 bánh mecanum**, tự hành trong nhà, **điều khiển được bằng tiếng Việt
tự nhiên**, **nhìn và hiểu môi trường** bằng camera + LiDAR, trên nền **ROS 2 Humble**.

## 2. Kiến trúc chốt

| Thành phần | Nơi chạy | Trách nhiệm |
|---|---|---|
| ESP32 | robot | 4 ultrasonic + servo + 4 encoder, an toàn cứng |
| STM32 | robot | điều khiển 4 động cơ, PID, watchdog |
| Raspberry Pi 4 8GB | robot | **gateway thuần**: cầu ROS↔serial, đọc IMU/LiDAR/camera, phát video. **Không AI.** |
| Laptop (i7-13650HX, RTX 4050 6GB) | trạm điều khiển | **bộ não**: odometry, Madgwick+EKF, SLAM Toolbox/AMCL, Nav2 (MPPI), RViz, dashboard, **toàn bộ AI** |

### Ba mặt phẳng truyền thông (bất biến)

1. **Điều khiển** — DDS qua tunnel `tun0`, mục tiêu **< 300 kbps**.
2. **Media** — video HTTP thẳng `http://192.168.137.67:8080/stream`, **không DDS, không tunnel**.
3. **AI** — chạy local trên laptop; chỉ trao đổi JSON nhỏ qua DDS.

## 3. Định nghĩa HOÀN THÀNH (demo cuối)

| # | Kịch bản | Tiêu chí đạt |
|---|---|---|
| 1 | "Robot ơi, tới bàn ăn" | tự lập kế hoạch, tới nơi, tránh vật cản, sai số < 0.3 m |
| 2 | "Dừng lại" | dừng < 1 giây, **100 %** số lần |
| 3 | "Trước mặt có gì?" | đúng nhãn vật + khoảng cách sai số < 15 % (0.5–3 m) |
| 4 | "Mày đang ở đâu?" | đúng khu vực theo semantic map |
| 5 | Chạy liên tục camera + AI + Nav2 | 8 giờ không treo, không mất telemetry, Pi < 75 °C |
| 6 | Bật camera | **không** làm nghẽn băng thông, điều khiển tay vẫn < 150 ms |

## 4. Ràng buộc phần cứng

- Pi 4 8GB, thẻ nhớ 64GB, Wi-Fi 2.4/5 GHz (khuyến nghị **5 GHz**).
- ~1.2 A tổng cho 4 cổng USB → **cần hub có nguồn** cho camera + LiDAR.
- Camera USB UVC (Jieli `4c4a:4a55`), LiDAR SLAMTEC C1 (460800 baud).
- Không có NPU trên Pi → mọi model nặng chạy trên laptop GPU.

## 5. Ngoài phạm vi (không làm)

- Không chạy LLM/VLM/YOLO trên Pi.
- Không dùng API cloud — AI phải **local hoàn toàn**.
- Không port sang ROS 1, không đổi framework.
- Không thay cơ chế an toàn của STM32/ESP32 nếu không có ADR.

## 6. Nguyên tắc kỹ thuật

1. **Đo trước, sửa sau** — mọi tối ưu phải có số liệu trước/sau.
2. **Thay đổi nhỏ, mặc định tắt, dễ rollback.**
3. **Một nguồn sự thật** cho mỗi thứ: config ở `robot.yaml`, quyết định ở `DECISIONS.md`,
   trạng thái ở `STATUS.md`.
4. **Không đánh đổi an toàn lấy tính năng.**

## 7. Lộ trình

| Phase | Nội dung | Trạng thái |
|---|---|---|
| 0 | Camera ra frame, LiDAR, đồng bộ giờ, dọn hệ thống | ⬜ chưa làm |
| 1 | Tách media plane (video HTTP, bỏ route tunnel, 5 GHz) | 🟡 code viewer/server và route đã chuẩn bị; cần cài service Pi + tunnel mới |
| 2 | Khoá control plane (scan 5 Hz, QoS, log rotate) | ⬜ |
| 3 | Camera + LiDAR fusion → `/scene` | ⬜ |
| 4 | AI ngôn ngữ tự nhiên (ASR + LLM + TTS) | ⬜ |
| 5 | Ngữ nghĩa, `whereami`, VLM hỏi–đáp | ⬜ |

Chi tiết từng phase: `docs/PLAN_CAMERA_LIDAR_AI.md`.
