# Firmware trong repository

**Kiểm tra lại:** nội dung này mô tả source firmware trong repo. Nó không chứng
minh chip hiện đang nạp đúng binary đó. Mã nguồn ROS hiện đặt ESP32 ở 921600 baud
và STM32 ở 115200 baud trong `src/mecanum_robot/config/robot.yaml`.

| Đường serial | Firmware/thiết bị | Baud đang cấu hình |
| --- | --- | ---: |
| `/dev/robot_esp32` | ESP32 `ESP32_IO_BRIDGE_V4` (`Serial.begin`) | 921600 |
| `/dev/serial0` | STM32 `STM32_Mecanum_GATEWAY_V3` (`Serial1.begin`) | 115200 |
| `/dev/robot_lidar` | LiDAR SLLidar (`serial_baudrate`, không phải baud MCU) | 460800 |

`robot.yaml` là cấu hình runtime được `robot.launch.py` ưu tiên đọc từ mount
`/robot_config/robot.yaml`. Nếu đổi baud trong Arduino IDE, phải sửa cùng lúc
baud tương ứng trong `robot.yaml`; các mặc định của `hardware_bridge.py` và
`tools/measure_serial_latency.py` cũng được giữ khớp với giá trị trên. Tham số
`baud: 0` là chế độ không ghi đè hai baud riêng; không đổi nó thành số khác nếu
không chủ ý ép cùng một baud cho cả ESP32 và STM32.

- **ESP32:** nạp `ESP32_IO_BRIDGE_V4/ESP32_IO_BRIDGE_V4.ino`. Đây là bản đúng cho
  kiến trúc Raspberry Pi chỉ làm gateway; thuật toán tự hành nằm trên laptop.
- **STM32:** nạp `STM32_Mecanum_GATEWAY_V3/STM32_Mecanum_GATEWAY_V3.ino`. PID tốc
  độ và watchdog ở STM32 là vòng điều khiển thời gian thực/an toàn, không phải bộ
  hoạch định đường. Bản hiện tại nhận `WHEELRPM,<MANUAL|AUTO>,FL,FR,RL,RR` từ
  động học nghịch trên laptop và giới hạn động cơ JGA25-370 ở 60 rpm. Nav2 gửi
  thêm PWM ceiling ở trường cuối `WHEELRPM,MANUAL,FL,FR,RL,RR,cap`; bản sketch
  `GATEWAY_V3_NAVPWM120_20K_ARMED` xác nhận cap qua telemetry, phát PWM 20 kHz và bù các bánh đang chạy lên
  tối thiểu 120 PWM (bánh target 0 vẫn giữ 0). Cần nạp sketch mới qua ST-Link;
  build ROS không cập nhật firmware. Với lệnh
  PWM4 chéo, các bánh được lệnh 0 được phanh động để giảm hiện tượng con lăn
  Mecanum kéo bánh không lệnh quay giật. PWM4 toàn 0 cũng giữ phanh trong direct
  mode; lệnh STOP/safety stop đưa ngõ ra về thả trôi.
- ESP32 lọc RPM encoder theo median 3 mẫu rồi low-pass bậc một cutoff 3 Hz;
  count tích lũy không bị lọc để tránh sai lệch góc/quãng đường. STM32 có CCC
  gain mặc định 0.20, chỉ phối hợp sai số chuẩn hóa giữa các bánh đang chạy khi
  PID bật và feedback encoder mới hơn 250 ms. App cho chỉnh gain/enable trong
  tab PID; CCC không ép bốn bánh cùng tốc độ đặt.
- Thông số cơ khí danh định: encoder 11 PPR trục motor, hộp số 103:1, giới hạn
  trục ra 60 RPM. CPR đang cấu hình theo thứ tự FL/FR/RL/RR là
  `1048.4/1076.1/1096/1048` count/vòng trục ra, lấy từ `robot.yaml` và/hoặc
  cấu hình CPR lưu trên máy điều khiển; firmware ESP32 V4 nhận các giá trị
  này qua `CPR4`, không suy CPR từ PPR × tỷ số truyền.
- STM32 hỗ trợ lệnh `MOTORPOL4,FL,FR,RL,RR` dưới dạng bốn dấu `+1/-1`; dấu này
  đảo chiều điện của motor riêng từng bánh, không đổi dấu encoder. Dashboard lưu
  cấu hình tại `~/.config/mecanum_robot/motor_polarity.json` và controller gửi
  lại định kỳ. Mặc định vẫn là `+1,+1,+1,+1`; chưa tự ý đoán dấu phần cứng.
  Chỉ hiệu chỉnh khi xe được kê chắc chắn, bánh không chạm sàn, rồi xác nhận
  chuyển động ngang trên mặt phẳng ở PWM thấp trước khi bật PID.
- Hiệu chuẩn siêu âm một điểm hiện tại (đơn vị cm, thứ tự FRONT/LEFT/RIGHT/REAR):
  offset `{+1.2, +1.6, -0.4, 0.0}`. `sensor_cm` là khoảng cách đã hiệu chỉnh;
  `sensor_raw_cm` giữ số đo thô. Các offset lấy từ một điểm đo mỗi cảm biến nên
  chỉ được xác nhận quanh các khoảng cách thử 12.7–15.4 cm; REAR đang lỗi và
  chưa được hiệu chuẩn. Đo thêm nhiều khoảng cách trước khi coi đây là hiệu chỉnh
  tuyến tính trên toàn dải.
- `ESP32_Mecanum_GATEWAY_V3` được giữ lại để đối chiếu lịch sử, **không dùng cho
  cấu hình hiện tại** vì nó còn chứa bộ quyết định tránh vật cản trên ESP32.

Sau khi nạp bản giảm trễ, telemetry ESP32 phải có `"fw":"IO_BRIDGE_V4_RT"`;
STM32 cần dùng `"fw":"GATEWAY_V3_NAVPWM120_20K_ARMED"` để app cho phép Nav2 chạy. Bản STM32 này báo
`nav_pwm_active`, `nav_pwm_limit`, `pwm_hz`; watchdog mặc định 300 ms. Mỗi bánh
đang được yêu cầu chạy trong chế độ Nav2 có duty tối thiểu 120, còn bánh target
zero vẫn dừng; PWM carrier đặt 20 kHz. Nạp qua ST-Link đã được OpenOCD xác minh
`Verified OK` ngày 2026-11-01. Cần đọc telemetry sau khi gateway/DDS chạy lại
để xác nhận giao tiếp và thử khi bốn bánh được kê khỏi mặt đất trước khi chạy
robot trên sàn.
