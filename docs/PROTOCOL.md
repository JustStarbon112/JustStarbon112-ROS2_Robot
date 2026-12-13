# Gateway I/O V4 protocol

Serial framing is 8-N-1 with newline-terminated ASCII commands. The configured
links do **not** all use the same baud: ESP32 is 921600 baud, STM32 UART is
115200 baud (`config/robot.yaml`). The Raspberry Pi `hardware_bridge` owns both
ports; verify baud against the firmware actually flashed before changing it.

## Physical ownership

- Raspberry Pi USB ↔ ESP32 USB serial.
- Raspberry Pi GPIO14/TX (pin 8) → STM32 PA10/RX.
- Raspberry Pi GPIO15/RX (pin 10) ← STM32 PA9/TX.
- Raspberry Pi GND (pin 6) ↔ STM32 GND.
- ESP32 GPIO5 is not connected to STM32 in V3.

Never connect Raspberry Pi TX and ESP32 TX to the same STM32 PA10 pin.

## Raspberry Pi ROS bridge (I/O only)

- ESP32 RX/TX: `/robot/bridge/esp32/rx` and `/robot/bridge/esp32/tx`.
- STM32 RX/TX: `/robot/bridge/stm32/rx` and `/robot/bridge/stm32/tx`.
- Raw connection state: `/robot/hardware/status`.

The Pi never derives odometry or motion commands. `robot_controller` on the Ubuntu
laptop consumes these topics and publishes the commands back to the bridge.

## ESP32 V4 commands

`STOP`, `MODE,STOP|MANUAL|AUTO`, `MOTION_HINT,angle,pwm,omega`,
`SENSOR,FRONT|LEFT|RIGHT|REAR,brake_cm,stop_cm`,
`ENCDIR,FL,FR,RL,RR`, `SERVO,left,center,right`,
`SERVO_POS,angle`,
`VEH,wheel_d_mm,wheelbase_mm,track_mm,ppr,gear,max_rpm`, `RESETENC`,
`TEL,period_ms`, `GETCFG`.

Controller gửi `CPR4,...` cùng các cấu hình bảo vệ/servo tới ESP32 khi khởi tạo.
`ENCPOL4,...` đi trên topic Pi bridge để `hardware_bridge` cập nhật chiều đếm
encoder trong bridge; lệnh này không thuộc giao thức nối tiếp ESP32. Danh sách
ESP32 đầy đủ nằm trong parser của
`firmware/ESP32_IO_BRIDGE_V4/ESP32_IO_BRIDGE_V4.ino`.

The ESP32 returns one NDJSON object per line with ultrasonic distances, encoder counts,
wheel angle/distance/RPM, servo angle and `safety_stop`. It does not make an autonomous
navigation decision. `MOTION_HINT` exists only so its independent emergency interlock
knows the current movement direction.

## STM32 commands

`HB`, `STOP`, `MODE,STOP|MANUAL|AUTO`, `SAFETY,0|1`, `MOVE,angle,pwm`,
`AUTO,angle,pwm`, `TWIST,vx,vy,wz`, `RPM4,FL,FR,RL,RR`,
`PWM4,FL,FR,RL,RR`, `WHEELRPM,<MANUAL|AUTO>,FL,FR,RL,RR[,nav_pwm_cap]`, `PIDEN,0|1`, `PID,kp,ki,kd`,
`PIDW,FL|FR|RL|RR,kp,ki,kd`, `TRIM,FL,FR,RL,RR`,
`VEH,wheel_d_mm,wheelbase_mm,track_mm,ppr,gear,max_rpm`,
`WATCHDOG,0|1,timeout_ms`, `TEL,period_ms`, `GETCFG`.

> ADR-153: `hardware_bridge` (Pi) tự gửi `SAFETY,1` khi > `laptop_link_timeout_s` (0.45 s) không nhận dòng nào trên
> `/robot/bridge/stm32/tx` (laptop gửi `HB` 10 Hz), kể cả mode MANUAL; gỡ (`SAFETY,0`) ngay khi lệnh laptop về.

For Nav2 only, laptop appends `nav_pwm_cap` (120–200) as the optional seventh
CSV field. Firmware `GATEWAY_V3_NAVPWM120_20K_ARMED` reports `fw`, `nav_pwm_active`,
`nav_pwm_limit`, and `pwm_hz` in STM32 telemetry; the laptop uses these fields to verify the
cap actually reached the board. Active wheels receive at least 120 PWM, while
zero-target wheels remain at zero. This firmware must be flashed to STM32; a
ROS package build alone does not update the board.

The STM32 watchdog is enabled by default. If no valid laptop command/heartbeat arrives
within 700 ms, all four motor PWM outputs are set to zero.

## High-level (ROS) notes for the wire protocol

The serial vocabulary above is unchanged by the new autonomy features; only how the
laptop drives it changed:

- **Gamepad/keyboard.** Teleop publishes `/cmd_vel_teleop`; `robot_controller`
  accepts it only in MANUAL and converts it to wheel commands. Nav2's final
  velocity uses `/cmd_vel`, keeping the two publishers separate.
- **Nav2.** Automatic navigation also publishes `/cmd_vel`. The dashboard exposes a
  distinct **NAV** mode but sends `MODE,MANUAL` on the wire, because STM32 maps an
unknown `MODE` token to STOP and treats any non-`AUTO` `WHEELRPM` as MANUAL. Only the
  STM32's own `MODE,AUTO` path is reserved for on-board autonomy.
- **SLAM/AMCL** publish `map → odom` at the ROS level and never appear on the serial link.
